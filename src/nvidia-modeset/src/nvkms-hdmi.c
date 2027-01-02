/*
 * SPDX-FileCopyrightText: Copyright (c) 2007-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
 * SPDX-License-Identifier: MIT
 *
 * Permission is hereby granted, free of charge, to any person obtaining a
 * copy of this software and associated documentation files (the "Software"),
 * to deal in the Software without restriction, including without limitation
 * the rights to use, copy, modify, merge, publish, distribute, sublicense,
 * and/or sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER
 * DEALINGS IN THE SOFTWARE.
 */

/*
 * This source file contains codes for enabling HDMI audio.
 */


#include "nvkms-api.h"
#include "nvkms-dpy.h"
#include "nvkms-hdmi.h"
#include "nvkms-evo.h"
#include "nvkms-modepool.h"
#include "nvkms-private.h"
#include "nvkms-rmapi.h"
#include "nvkms-types.h"
#include "nvkms-utils.h"
#include "nvkms-vrr.h"
#include "dp/nvdp-connector.h"
#include "nv_vasprintf.h"

#include "nv_mode_timings_utils.h"
#include "nvidia-modeset-os-interface.h"

#include "hdmi_spec.h"
#include "nvmisc.h"
#include "nvos.h"
#include "nvtypes.h"
#include "timing/nvtiming.h"

#include <class/cl402c.h> // NV40_I2C
#include <ctrl/ctrl0073/ctrl0073dfp.h> // NV0073_CTRL_CMD_DFP_SET_ELD_AUDIO_CAPS
#include <ctrl/ctrl0073/ctrl0073dp.h> // NV0073_CTRL_CMD_DP_SET_AUDIO_MUTESTREAM
#include <ctrl/ctrl0073/ctrl0073specific.h> // NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_SINK_CAPS
#include <ctrl/ctrl2080/ctrl2080unix.h> // NV2080_CTRL_OS_UNIX_AUDIO_DYNAMIC_POWER
#include <ctrl/ctrl402c.h> // NV402C_CTRL_CMD_I2C_TRANSACTION

#include <hdmipacket/nvhdmipkt.h>

#define CAP_HDMI_SUPPORT_GPU             0x00000001
#define CAP_HDMI_SUPPORT_MONITOR         0x00000002
#define CAP_HDMI_SUPPORT_MONITOR_48_BPP  0x00000004
#define CAP_HDMI_SUPPORT_MONITOR_36_BPP  0x00000008
#define CAP_HDMI_SUPPORT_MONITOR_30_BPP  0x00000010

#define SRC_TEST_CONFIG_DSC_FRL_MAX_OFFSET 6
#define SRC_TEST_CONFIG_FRL_MAX_OFFSET     7

static enum NvKmsFrlRateForce GetForceMaxFrlRateType(
    const NVDpyEvoRec *pDpyEvo);

static inline const NVT_EDID_CEA861_INFO *GetExt861(const NVParsedEdidEvoRec *pParsedEdid,
                                                    int extIndex)
{
    if (!pParsedEdid->valid || extIndex > 1) {
        return NULL;
    }

    return (extIndex == 0) ? &pParsedEdid->info.ext861 :
                             &pParsedEdid->info.ext861_2;
}

/*
 * CalculateVideoInfoFrameColorFormat() - calculate color format,
 * colorimetry and colorrange for video infoframe.
 */
static void CalculateVideoInfoFrameColorFormat(
    const NVDpyAttributeColor *pDpyColor,
    const NvU32 hdTimings,
    const NVT_EDID_INFO *pEdidInfo,
    NVT_VIDEO_INFOFRAME_CTRL *pCtrl)
{
    NvBool    sinkSupportsRGBQuantizationOverride = FALSE;

    // sets video infoframe colorspace (RGB/YUV).
    switch (pDpyColor->format) {
    case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_RGB:
        pCtrl->color_space = NVT_VIDEO_INFOFRAME_BYTE1_Y1Y0_RGB;
        break;
    case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr422:
        pCtrl->color_space = NVT_VIDEO_INFOFRAME_BYTE1_Y1Y0_YCbCr422;
        break;
    case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr444:
        pCtrl->color_space = NVT_VIDEO_INFOFRAME_BYTE1_Y1Y0_YCbCr444;
        break;
    case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr420:
        pCtrl->color_space = NVT_VIDEO_INFOFRAME_BYTE1_Y1Y0_YCbCr420;
        break;
    default:
        nvAssert(!"Invalid colorFormat value");
        break;
    }

    // sets video infoframe colorimetry.
    switch (pDpyColor->format) {
    case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_RGB:
        switch (pDpyColor->colorimetry) {
        case NVKMS_OUTPUT_COLORIMETRY_BT2100:
            pCtrl->colorimetry = NVT_VIDEO_INFOFRAME_BYTE2_C1C0_EXT_COLORIMETRY;
            pCtrl->extended_colorimetry =
                NVT_VIDEO_INFOFRAME_BYTE3_EC_BT2020RGBYCC;
            break;
        case NVKMS_OUTPUT_COLORIMETRY_BT601:
        case NVKMS_OUTPUT_COLORIMETRY_BT709:
        case NVKMS_OUTPUT_COLORIMETRY_DEFAULT:
            pCtrl->colorimetry = NVT_VIDEO_INFOFRAME_BYTE2_C1C0_NO_DATA;
            break;
        }
        break;
    case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr422:
    case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr444:
        switch (pDpyColor->colorimetry) {
        case NVKMS_OUTPUT_COLORIMETRY_BT2100:
            pCtrl->colorimetry = NVT_VIDEO_INFOFRAME_BYTE2_C1C0_EXT_COLORIMETRY;
            pCtrl->extended_colorimetry =
                NVT_VIDEO_INFOFRAME_BYTE3_EC_BT2020RGBYCC;
            break;
        case NVKMS_OUTPUT_COLORIMETRY_BT601:
            pCtrl->colorimetry = NVT_VIDEO_INFOFRAME_BYTE2_C1C0_SMPTE170M_ITU601;
            break;
        case NVKMS_OUTPUT_COLORIMETRY_BT709:
            pCtrl->colorimetry = NVT_VIDEO_INFOFRAME_BYTE2_C1C0_ITU709;
            break;
        case NVKMS_OUTPUT_COLORIMETRY_DEFAULT:
            pCtrl->colorimetry =
                (hdTimings ? NVT_VIDEO_INFOFRAME_BYTE2_C1C0_ITU709 :
                             NVT_VIDEO_INFOFRAME_BYTE2_C1C0_SMPTE170M_ITU601);
            break;
        }
        break;
    case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr420:
        // XXX HDR TODO: Support YUV420 + HDR
        nvAssert(pDpyColor->colorimetry != NVKMS_OUTPUT_COLORIMETRY_BT2100);
        pCtrl->colorimetry = NVT_VIDEO_INFOFRAME_BYTE2_C1C0_ITU709;
        break;
    default:
        nvAssert(!"Invalid colorFormat value");
        break;
    }

    // sets video infoframe colorrange.
    switch (pDpyColor->range) {
    case NV_KMS_DPY_ATTRIBUTE_COLOR_RANGE_FULL:
        pCtrl->rgb_quantization_range =
            NVT_VIDEO_INFOFRAME_BYTE3_Q1Q0_FULL_RANGE;
        break;
    case NV_KMS_DPY_ATTRIBUTE_COLOR_RANGE_LIMITED:
        pCtrl->rgb_quantization_range =
            NVT_VIDEO_INFOFRAME_BYTE3_Q1Q0_LIMITED_RANGE;
        break;
    default:
        nvAssert(!"Invalid colorRange value");
        break;
    }

    if (pEdidInfo != NULL) {
        sinkSupportsRGBQuantizationOverride = (pEdidInfo->ext861.valid.VCDB &&
            ((pEdidInfo->ext861.video_capability & NVT_CEA861_VCDB_QS_MASK) >>
             NVT_CEA861_VCDB_QS_SHIFT) != 0);
    }

    if ((pDpyColor->format == NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_RGB) &&
            !sinkSupportsRGBQuantizationOverride) {
        pCtrl->rgb_quantization_range = NVT_VIDEO_INFOFRAME_BYTE3_Q1Q0_DEFAULT;
    }

    /*
     * Only limited color range is allowed with YUV444 and YUV422 color formats.
     */
    nvAssert(!(((pCtrl->color_space == NVT_VIDEO_INFOFRAME_BYTE1_Y1Y0_YCbCr422) ||
                (pCtrl->color_space == NVT_VIDEO_INFOFRAME_BYTE1_Y1Y0_YCbCr444)) &&
               (pCtrl->rgb_quantization_range !=
                    NVT_VIDEO_INFOFRAME_BYTE3_Q1Q0_LIMITED_RANGE)));
}

/*
 * GetHDMISupportCap() - find the HDMI capabilities of 
 * the gpu and the display device.
 */

static NvU32 GetHDMISupportCap(const NVDpyEvoRec *pDpyEvo)
{
    NvU32 hdmiCap = 0;
    int extIndex;

    if (pDpyEvo->hdmiCapable) {
        hdmiCap |= CAP_HDMI_SUPPORT_GPU;
    }

    for (extIndex = 0; TRUE; extIndex++) {

        int vsdbIndex;
        const NVT_EDID_CEA861_INFO *pExt861 =
            GetExt861(&pDpyEvo->parsedEdid, extIndex);

        if (pExt861 == NULL) {
            break;
        }

        if (pExt861->revision <= NVT_CEA861_REV_ORIGINAL) {
            continue;
        }

        for (vsdbIndex = 0; vsdbIndex < pExt861->total_vsdb; vsdbIndex++) {
            if (pExt861->vsdb[vsdbIndex].ieee_id == NVT_CEA861_HDMI_IEEE_ID) {
                const NVT_HDMI_LLC_VSDB_PAYLOAD *payload =
                    (const NVT_HDMI_LLC_VSDB_PAYLOAD *)
                        &pExt861->vsdb[vsdbIndex].vendor_data;

                hdmiCap |= CAP_HDMI_SUPPORT_MONITOR;

                if (payload->DC_48bit) {
                    hdmiCap |= CAP_HDMI_SUPPORT_MONITOR_48_BPP;
                }

                if (payload->DC_36bit) {
                    hdmiCap |= CAP_HDMI_SUPPORT_MONITOR_36_BPP;
                }

                if (payload->DC_30bit) {
                    hdmiCap |= CAP_HDMI_SUPPORT_MONITOR_30_BPP;
                }

                return hdmiCap;
            }
        }
    }

    return hdmiCap;
}

/*!
 * Return whether the GPU supports HDMI and the display is connected
 * via HDMI.
 */
NvBool nvDpyIsHdmiEvo(const NVDpyEvoRec *pDpyEvo)
{
    NvU32 hdmiCap;

    hdmiCap = GetHDMISupportCap(pDpyEvo);

    return ((hdmiCap & CAP_HDMI_SUPPORT_GPU) &&
            (hdmiCap & CAP_HDMI_SUPPORT_MONITOR));
}

void nvHdmiReportExtconAudioState(NVConnectorEvoPtr pConnectorEvo, NvBool enable)
{
    if (pConnectorEvo &&
        pConnectorEvo->signalFormat == NVKMS_CONNECTOR_SIGNAL_FORMAT_TMDS) {
        nvkms_extcon_report_hdmi_audio(enable);
    }
}

void nvHdmiReportExtconVideoState(NVConnectorEvoPtr pConnectorEvo,
                                  NvBool connected)
{
    if (pConnectorEvo &&
        pConnectorEvo->signalFormat == NVKMS_CONNECTOR_SIGNAL_FORMAT_TMDS) {
        nvkms_extcon_report_hdmi(connected);
    }
}

/*!
 * Returns whether the GPU and the display both support HDMI depth 30.
 */
NvBool nvDpyIsHdmiDepth30Evo(const NVDpyEvoRec *pDpyEvo)
{
    const NVDevEvoRec *pDevEvo = pDpyEvo->pDispEvo->pDevEvo;
    NvU32 hdmiCap = GetHDMISupportCap(pDpyEvo);

    return nvkms_hdmi_deepcolor() &&
           (nvkms_max_output_color_bpc() >= 10) &&
           nvDpyIsHdmiEvo(pDpyEvo) &&
           pDevEvo->hal->caps.supportsHDMI10BPC &&
           (hdmiCap & CAP_HDMI_SUPPORT_MONITOR_30_BPP);
}

/*!
 * Returns whether the GPU and the display both support HDMI depth 36 (12 BPC).
 */
NvBool nvDpyIsHdmiDepth36Evo(const NVDpyEvoRec *pDpyEvo)
{
    NvU32 hdmiCap = GetHDMISupportCap(pDpyEvo);

    return nvkms_hdmi_deepcolor() &&
           (nvkms_max_output_color_bpc() >= 12) &&
           nvDpyIsHdmiEvo(pDpyEvo) &&
           (hdmiCap & CAP_HDMI_SUPPORT_MONITOR_36_BPP);
}

/*!
 * Updates the display's HDMI 2.0 capabilities to the RM.
 */
void nvSendHdmiCapsToRm(NVDpyEvoPtr pDpyEvo)
{
    NV0073_CTRL_SPECIFIC_SET_HDMI_SINK_CAPS_PARAMS params = { 0 };
    NVParsedEdidEvoPtr pParsedEdid = &pDpyEvo->parsedEdid;
    NVDispEvoPtr pDispEvo = pDpyEvo->pDispEvo;
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvU32 ret;

    if (nvConnectorUsesDPLib(pDpyEvo->pConnectorEvo)) {
        return;
    }

    params.displayId            = nvDpyEvoGetConnectorId(pDpyEvo);
    params.caps = 0;

    /*
     * nvSendHdmiCapsToRm() gets called on dpy's connect/disconnect events
     * to set/clear capabilities, clear capabilities if parsed edid
     * is not valid.
     */
    if (pParsedEdid->valid) {
        const NVT_HDMI_FORUM_INFO *pHdmiInfo = &pParsedEdid->info.hdmiForumInfo;
        if (pHdmiInfo->scdc_present) {
            params.caps |= DRF_DEF(0073, _CTRL_CMD_SPECIFIC_SET_HDMI_SINK_CAPS,
                                   _SCDC_SUPPORTED, _TRUE);
        }

        if (pHdmiInfo->max_TMDS_char_rate > 0)  {
            params.caps |= DRF_DEF(0073, _CTRL_CMD_SPECIFIC_SET_HDMI_SINK_CAPS,
                                   _GT_340MHZ_CLOCK_SUPPORTED, _TRUE);
        }

        if (pHdmiInfo->lte_340Mcsc_scramble) {
            if (!pHdmiInfo->scdc_present) {
                nvEvoLogDisp(pDispEvo,
                             EVO_LOG_WARN,
                             "EDID inconsistency: SCDC is not present in EDID, but EDID requests 340Mcsc scrambling.");
            }

            params.caps |= DRF_DEF(0073, _CTRL_CMD_SPECIFIC_SET_HDMI_SINK_CAPS,
                                   _LTE_340MHZ_SCRAMBLING_SUPPORTED, _TRUE);
        }

        /* HDMI Fixed-rate link information */
        if (pDevEvo->hal->caps.supportsHDMIFRL) {
            nvAssert((pHdmiInfo->max_FRL_Rate &
                      ~DRF_MASK(NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_SINK_CAPS_MAX_FRL_RATE_SUPPORTED)) == 0);
            params.caps |= DRF_NUM(0073_CTRL_CMD_SPECIFIC, _SET_HDMI_SINK_CAPS, _MAX_FRL_RATE_SUPPORTED,
                                   pHdmiInfo->max_FRL_Rate);

            if (pHdmiInfo->dsc_1p2) {
                nvAssert((pHdmiInfo->dsc_1p2 &
                          ~DRF_MASK(NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_SINK_CAPS_DSC_MAX_FRL_RATE_SUPPORTED)) == 0);
                params.caps |= DRF_NUM(0073_CTRL_CMD_SPECIFIC, _SET_HDMI_SINK_CAPS, _DSC_MAX_FRL_RATE_SUPPORTED,
                                       pHdmiInfo->dsc_1p2);
                params.caps |= DRF_DEF(0073_CTRL_CMD_SPECIFIC, _SET_HDMI_SINK_CAPS, _DSC_12_SUPPORTED, _TRUE);
            }
        }
    }

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_SINK_CAPS,
                         &params,
                         sizeof(params));

    if (ret != NVOS_STATUS_SUCCESS) {
        nvAssert(!"NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_SINK_CAPS failed");
    }
}

/*
 * HdmiSendEnable() - Used to signal RM to enable various hdmi components
 * such as audio engine.
 */

static void HdmiSendEnable(NVDpyEvoPtr pDpyEvo, NvBool hdmiEnable)
{
    NV0073_CTRL_SPECIFIC_SET_HDMI_ENABLE_PARAMS params = { 0 };
    NVDispEvoPtr pDispEvo = pDpyEvo->pDispEvo;
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvU32 ret;

    params.displayId            = nvDpyEvoGetConnectorId(pDpyEvo);
    params.enable               = hdmiEnable;

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_ENABLE,
                         &params,
                         sizeof(params));

    if (ret != NVOS_STATUS_SUCCESS) {
        nvAssert(!"NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_ENABLE failed");
    }
}

/*!
 * Sends General Control Packet to the HDMI sink.
 */
static void SendHdmiGcp(const NVDispEvoRec *pDispEvo,
                        const NvU32 head, NvBool avmute)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NVHDMIPKT_RESULT ret;

    NvU8 sb0 = avmute ? HDMI_GENCTRL_PACKET_MUTE_ENABLE :
        HDMI_GENCTRL_PACKET_MUTE_DISABLE;

    NvU8 colorDepth = NVT_HDMI_COLOR_DEPTH_DEFAULT;
    NvU8 packingPhase = NVT_HDMI_PIXELPACKING_PHASE4;

    if (pHeadState->procAmp.colorFormat != NVT_COLOR_FORMAT_YCbCr422) {
        if (pHeadState->pixelDepth == NVKMS_PIXEL_DEPTH_36_444) {
            colorDepth = NVT_HDMI_COLOR_DEPTH_36;
            {
                NvU32 hActive = nvEvoVisibleWidth(&pHeadState->timings);
                NvU32 hBackPorch = pHeadState->timings.rasterBlankEnd.x -
                                   pHeadState->timings.rasterSyncEnd.x;
                if ((hBackPorch + hActive) % 2 == 0) {
                    packingPhase = NVT_HDMI_PIXELPACKING_PHASE2;
                } else {
                    packingPhase = NVT_HDMI_PIXELPACKING_PHASE1;
                }
            }
        }
    }

    if (colorDepth == NVT_HDMI_COLOR_DEPTH_DEFAULT) {
        packingPhase = 0;
    }

    if ((pHeadState->dscInfo.type == NV_DSC_INFO_EVO_TYPE_HDMI) &&
        (pHeadState->hdmiFrlConfig.frlRate != HDMI_FRL_DATA_RATE_NONE)) {
        colorDepth = 0;
        packingPhase = 0;
    }


    NvU8 sb1 = (colorDepth << NVT_HDMI_GCP_SB1_CD_SHIFT) |
               (packingPhase << NVT_HDMI_GCP_SB1_PP_SHIFT);
    NvU8 sb2 = NVT_HDMI_RESET_DEFAULT_PIXELPACKING_PHASE;
    NvU8 gcp[] = {
        pktType_GeneralControl, 0, 0, sb0, sb1, sb2, 0, 0, 0, 0
    };

    ret = NvHdmiPkt_PacketWrite(pDevEvo->hdmiLib.handle,
                                pDispEvo->displayOwner,
                                pHeadState->activeRmId,
                                head,
                                NVHDMIPKT_TYPE_GENERAL_CONTROL,
                                NVHDMIPKT_TRANSMIT_CONTROL_ENABLE_EVERY_FRAME,
                                sizeof(gcp),
                                gcp);

    if (ret != NVHDMIPKT_SUCCESS) {
        nvAssert(ret == NVHDMIPKT_SUCCESS);
    }
}

static void UpdateInfoFrameFlipStatePre(NvEvoInfoFrameTransmitControl *currentTransmitCtrl,
                               NvEvoInfoFrameTransmitControl *newTransmitCtrl,
                               const NvEvoInfoFrameTransmitFrequency frequency,
                               NvBool enabled)
{
    if (!currentTransmitCtrl || !newTransmitCtrl) {
        return;
    }

    currentTransmitCtrl->newEnabled = enabled;
    currentTransmitCtrl->newFid = newTransmitCtrl->newFid;
    currentTransmitCtrl->newFlipSynchronized = newTransmitCtrl->newFlipSynchronized;
    currentTransmitCtrl->frequency = frequency;
}

static void UpdateInfoFrameFlipStatePost(NvEvoInfoFrameTransmitControl *currentTransmitCtrl)
{
    if(!currentTransmitCtrl) {
        return;
    }

    // no need to update the activeslot for duplicate updates
    // as it would have been done during the original update.
    if(currentTransmitCtrl->curFid != currentTransmitCtrl->newFid) {
        currentTransmitCtrl->curFid = currentTransmitCtrl->newFid;
        currentTransmitCtrl->activeSlot = (currentTransmitCtrl->activeSlot + 1) % NVKMS_MAX_FID_SLOTS;
    }
    currentTransmitCtrl->curEnabled = currentTransmitCtrl->newEnabled;
    currentTransmitCtrl->curFlipSynchronized = currentTransmitCtrl->newFlipSynchronized;
}

/*
 * Apply the content type a client requested (NV_KMS_DPY_ATTRIBUTE_CONTENT_TYPE)
 * to the IT content and content type fields of the AVI InfoFrame.
 */
static void ApplyVideoInfoFrameContentType(
    enum NvKmsDpyAttributeContentTypeValue contentType,
    NVT_VIDEO_INFOFRAME_CTRL *pCtrl)
{
    switch (contentType) {
        case NV_KMS_DPY_ATTRIBUTE_CONTENT_TYPE_DEFAULT:
            return;
        case NV_KMS_DPY_ATTRIBUTE_CONTENT_TYPE_NO_DATA:
            pCtrl->it_content = NVT_VIDEO_INFOFRAME_BYTE3_ITC_NO_DATA;
            pCtrl->it_content_type = NVT_VIDEO_INFOFRAME_BYTE5_CN1CN0_NODATA;
            return;
        case NV_KMS_DPY_ATTRIBUTE_CONTENT_TYPE_GRAPHICS:
            pCtrl->it_content_type = NVT_VIDEO_INFOFRAME_BYTE5_CN1CN0_GRAPHICS;
            break;
        case NV_KMS_DPY_ATTRIBUTE_CONTENT_TYPE_PHOTO:
            pCtrl->it_content_type = NVT_VIDEO_INFOFRAME_BYTE5_CN1CN0_PHOTO;
            break;
        case NV_KMS_DPY_ATTRIBUTE_CONTENT_TYPE_CINEMA:
            pCtrl->it_content_type = NVT_VIDEO_INFOFRAME_BYTE5_CN1CN0_CINEMA;
            break;
        case NV_KMS_DPY_ATTRIBUTE_CONTENT_TYPE_GAME:
            pCtrl->it_content_type = NVT_VIDEO_INFOFRAME_BYTE5_CN1CN0_GAME;
            break;
    }

    pCtrl->it_content = NVT_VIDEO_INFOFRAME_BYTE3_ITC_IT_CONTENT;
}

/*
 * SendVideoInfoFrame() - Construct video infoframe using provided EDID and call
 * ->SendHdmiInfoFrame() to send it to RM.
 */
static void SendVideoInfoFrame(const NVDispEvoRec *pDispEvo,
                               const NvU32 head,
                               const NVDpyAttributeColor *pDpyColor,
                               const NVDispHeadInfoFrameStateEvoRec *pInfoFrameState,
                               NvEvoInfoFrameTransmitControl *currentTransmitCtrl,
                               NvEvoInfoFrameTransmitControl *newTransmitCtrl,
                               enum NvKmsDpyAttributeContentTypeValue contentType,
                               NVT_EDID_INFO *pEdidInfo)
{
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    NvBool hdTimings = pInfoFrameState->hdTimings;
    NVT_VIDEO_INFOFRAME_CTRL videoCtrl = pInfoFrameState->ctrl;
    NVT_VIDEO_INFOFRAME VideoInfoFrame;
    NVT_STATUS status;

    CalculateVideoInfoFrameColorFormat(pDpyColor, hdTimings, pEdidInfo, &videoCtrl);
    ApplyVideoInfoFrameContentType(contentType, &videoCtrl);

    status = NvTiming_ConstructVideoInfoframe(pEdidInfo,
                                              &videoCtrl,
                                              NULL, &VideoInfoFrame);
    if (status != NVT_STATUS_SUCCESS) {
        nvEvoLogDispDebug(pDispEvo, EVO_LOG_ERROR,
                          "Error in constructing Video InfoFrame");
        return;
    }

    UpdateInfoFrameFlipStatePre(currentTransmitCtrl, newTransmitCtrl, NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_EVERY_FRAME, NV_TRUE);
    pDevEvo->hal->SendHdmiInfoFrame(
        pDispEvo,
        head,
        currentTransmitCtrl,
        (NVT_INFOFRAME_HEADER *) &VideoInfoFrame,
        (/* header length */ sizeof(NVT_INFOFRAME_HEADER) +
         /* payload length */ VideoInfoFrame.length),
        TRUE /* needChecksum */);
    UpdateInfoFrameFlipStatePost(currentTransmitCtrl);
}

static NvBool GetAllmActive(const NVDispEvoRec *pDispEvo,
                            const NVDpyEvoRec *pDpyEvo,
                            NvU32 apiHead)
{
    const NVDispApiHeadStateEvoRec *pApiHeadState;

    if ((pDpyEvo == NULL) ||
        !pDpyEvo->allmCapable ||
        (apiHead == NV_INVALID_HEAD)) {
        return NV_FALSE;
    }

    pApiHeadState = &pDispEvo->apiHeadState[apiHead];

    if (pApiHeadState->allmMode == NVKMS_ALLM_MODE_ENABLED_FORCED) {
        return NV_TRUE;
    }

    if (pApiHeadState->allmMode == NVKMS_ALLM_MODE_ENABLED_DYNAMIC) {
        return pApiHeadState->vrr.active;
    }

    return NV_FALSE;
}

static NvBool IsHdmi3DVendorSpecificInfoFrameEnabled(
    const NVT_VENDOR_SPECIFIC_INFOFRAME_CTRL *pVendorCtrl,
    const NVT_EDID_INFO *pEdidInfo)
{
    return (pVendorCtrl->HDMIFormat == NVT_HDMI_VS_BYTE4_HDMI_VID_FMT_3D) &&
           pEdidInfo->HDMI3DSupported;
}

static void
UpdateVendorSpecificInfoFrame(
    const NVDispEvoRec *pDispEvo,
    const NvU32 head,
    NvEvoInfoFrameTransmitControl *currentTransmitCtrl,
    NvEvoInfoFrameTransmitControl *newTransmitCtrl,
    NVT_EDID_INFO *pEdidInfo,
    NVT_VENDOR_SPECIFIC_INFOFRAME_CTRL *pVendorCtrl,
    const NVT_INFOFRAME_HEADER *pHeader,
    NvU32 size,
    NvBool enable)
{
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    NVT_VENDOR_SPECIFIC_INFOFRAME vendorInfoFrame;
    NVT_STATUS status;

    if (enable) {
        /*
         * User-defined VSIF callers pass a prebuilt header. Otherwise,
         * construct the VSIF from the requested vendor control state.
         */
        if (pHeader == NULL) {
            nvAssert(pEdidInfo != NULL);
            nvAssert(pVendorCtrl != NULL);

            status = NvTiming_ConstructVendorSpecificInfoframe(pEdidInfo,
                                                               pVendorCtrl,
                                                               &vendorInfoFrame);
            if (status != NVT_STATUS_SUCCESS) {
                nvEvoLogDispDebug(pDispEvo, EVO_LOG_ERROR,
                    "Error in constructing Vendor Specific InfoFrame");
                return;
            }

            pHeader = &vendorInfoFrame.Header;
            size = (/* header length */ sizeof(vendorInfoFrame.Header) +
                    /* payload length */ vendorInfoFrame.Header.length);
        }

        nvAssert(size != 0);
    }

    UpdateInfoFrameFlipStatePre(currentTransmitCtrl, newTransmitCtrl,
        NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_EVERY_FRAME, enable);

    if (enable) {
        pDevEvo->hal->SendHdmiInfoFrame(
            pDispEvo,
            head,
            currentTransmitCtrl,
            pHeader,
            size,
            TRUE /* needChecksum */);
    } else {
        pDevEvo->hal->DisableHdmiInfoFrame(
            pDispEvo,
            head,
            currentTransmitCtrl,
            NVT_INFOFRAME_TYPE_VENDOR_SPECIFIC);
    }

    UpdateInfoFrameFlipStatePost(currentTransmitCtrl);
}

static void
SendUserDefinedVSIF(const NVDispEvoRec *pDispEvo,
                    const NvU32 head,
                    NvEvoInfoFrameTransmitControl *currentTransmitCtrl,
                    NvEvoInfoFrameTransmitControl *newTransmitCtrl)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    NVT_VENDOR_SPECIFIC_INFOFRAME vendorInfoFrame;

    vendorInfoFrame.Header.type = NVT_INFOFRAME_TYPE_VENDOR_SPECIFIC;
    vendorInfoFrame.Header.version = NVT_VIDEO_INFOFRAME_VERSION_1;
    vendorInfoFrame.Header.length = pHeadState->hdmiVsifMetadata.payloadSize;

    ct_assert(sizeof(vendorInfoFrame.Data) >=
              sizeof(pHeadState->hdmiVsifMetadata.payload));

    nvkms_memcpy(&vendorInfoFrame.Data,
                 pHeadState->hdmiVsifMetadata.payload,
                 pHeadState->hdmiVsifMetadata.payloadSize);

    UpdateVendorSpecificInfoFrame(
        pDispEvo,
        head,
        currentTransmitCtrl,
        newTransmitCtrl,
        NULL,
        NULL,
        &vendorInfoFrame.Header,
        (/* header length */ sizeof(vendorInfoFrame.Header) +
         /* payload length */ vendorInfoFrame.Header.length),
        NV_TRUE);
}

/*
 * SendVendorSpecificInfoFrame() - Construct vendor specific infoframe using
 * provided EDID and call ->SendHdmiInfoFrame() to send it to RM.
 */

static void
SendVendorSpecificInfoFrame(const NVDispEvoRec *pDispEvo,
                            const NvU32 head,
                            const NVDispHeadInfoFrameStateEvoRec *pInfoFrameState,
                            NvEvoInfoFrameTransmitControl *currentTransmitCtrl,
                            NvEvoInfoFrameTransmitControl *newTransmitCtrl,
                            NVT_EDID_INFO *pEdidInfo,
                            NvBool allmActive,
                            NvBool hdrReplacesVsif)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    NVT_VENDOR_SPECIFIC_INFOFRAME_CTRL vendorCtrl = pInfoFrameState->vendorSpecificCtrl;

    if (pHeadState->hdmiVsifMetadata.payloadSize != 0) {
        SendUserDefinedVSIF(pDispEvo,
                            head,
                            currentTransmitCtrl,
                            newTransmitCtrl);
        return;
    }

    if (vendorCtrl.Enable &&
        IsHdmi3DVendorSpecificInfoFrameEnabled(&vendorCtrl, pEdidInfo)) {
        goto send_vsif;
    }

    /*
     * If ALLM is capable and requested, override vendorCtrl
     * to send an HF-VSIF (HDMI 2.1 Forum Vendor-Specific InfoFrame) with
     * the ALLM bit set.
     */
    if (allmActive) {
        vendorCtrl.Enable        = 1;
        vendorCtrl.VSIFVersion   = NVT_VSIF_VERSION_HF_VSIF;
        vendorCtrl.ALLMEnable    = 1;
        vendorCtrl.HDMIFormat    = NVT_HDMI_VS_BYTE4_HDMI_VID_FMT_NONE;

        goto send_vsif;
    }

    /*
     * Disable the vendor specific infoframe if not requested to be
     * enabled, or if HDMI 3D is requested but not supported by the monitor.
     */
    if (!vendorCtrl.Enable ||
        ((vendorCtrl.HDMIFormat == NVT_HDMI_VS_BYTE4_HDMI_VID_FMT_3D) &&
         !pEdidInfo->HDMI3DSupported)) {

        /*
         * The HDR InfoFrame is about to overwrite the slot. Disabling it
         * first could leave a frame without HDR metadata.
         */
        if (hdrReplacesVsif) {
            return;
        }

        UpdateVendorSpecificInfoFrame(pDispEvo,
                                      head,
                                      currentTransmitCtrl,
                                      newTransmitCtrl,
                                      NULL,
                                      NULL,
                                      NULL,
                                      0,
                                      NV_FALSE);
        return;
    }

send_vsif:
    UpdateVendorSpecificInfoFrame(pDispEvo,
                                  head,
                                  currentTransmitCtrl,
                                  newTransmitCtrl,
                                  pEdidInfo,
                                  &vendorCtrl,
                                  NULL,
                                  0,
                                  NV_TRUE);
}

static void
SendHDRInfoFrame(const NVDpyEvoRec *pDpyEvo, const NvU32 head,
                 const NVDispHeadInfoFrameStateEvoRec *pInfoFrameState,
                 NvEvoInfoFrameTransmitControl *currentTransmitCtrl,
                 NvEvoInfoFrameTransmitControl *newTransmitCtrl)
{
    const NVDispEvoRec *pDispEvo = pDpyEvo->pDispEvo;
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    const NVDispHeadStateEvoRec *pHeadState =
                                 &pDispEvo->headState[head];
    const NVT_EDID_INFO *pEdidInfo = &pDpyEvo->parsedEdid.info;
    NVT_HDR_INFOFRAME hdrInfoFrame = { 0 };
    NvEvoInfoFrameTransmitFrequency frequency =
        NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_INIT;

    if (!nvDpyIsHDRCapable(pDpyEvo)) {
        return;
    }

    /*
     * When the HAL does not support generic shared infoframes (e.g. on EVO1),
     * HDR and VSIF share a single vendor-specific slot. Skip sending HDR when
     * HDMI 3D is supported or user VSIF override is enabled.
     */
    if (!pDevEvo->caps.supportsGenericSharedInfoFrames &&
        (IsHdmi3DVendorSpecificInfoFrameEnabled(
             &pInfoFrameState->vendorSpecificCtrl, pEdidInfo) ||
         pHeadState->hdmiVsifMetadata.payloadSize != 0)) {
        return;
    }

    /*
     * Without HDR there is only an SDR InfoFrame to send, once. Don't let it
     * replace the vendor-specific InfoFrame that carries the HDMI VIC of a 4K
     * 24/25/30 Hz mode. Leaving HDR still sends it in the TRANSITIONING state.
     */
    if (!pDevEvo->caps.supportsGenericSharedInfoFrames &&
        pInfoFrameState->vendorSpecificCtrl.Enable &&
        pHeadState->hdrInfoFrame.state == NVKMS_HDR_INFOFRAME_STATE_DISABLED) {
        return;
    }

    hdrInfoFrame.header.type = NVT_INFOFRAME_TYPE_DYNAMIC_RANGE_MASTERING;
    hdrInfoFrame.header.version = NVT_VIDEO_INFOFRAME_VERSION_1;
    hdrInfoFrame.header.length = sizeof(NVT_HDR_INFOFRAME) -
                                 sizeof(NVT_INFOFRAME_HEADER);

    if (pHeadState->hdrInfoFrame.state == NVKMS_HDR_INFOFRAME_STATE_ENABLED) {
        hdrInfoFrame.payload.eotf = pHeadState->hdrInfoFrame.eotf;
        hdrInfoFrame.payload.static_metadata_desc_id =
            NVT_CEA861_STATIC_METADATA_SM0;

        // payload->type1 = static metadata
        ct_assert(sizeof(NVT_HDR_INFOFRAME_MASTERING_DATA) ==
                  sizeof(struct NvKmsHDRStaticMetadata));
        nvkms_memcpy(&hdrInfoFrame.payload.type1,
                     (const NvU16 *) &pHeadState->hdrInfoFrame.staticMetadata,
                     sizeof(NVT_HDR_INFOFRAME_MASTERING_DATA));

        frequency = NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_EVERY_FRAME;
    } else if (pHeadState->hdrInfoFrame.state ==
               NVKMS_HDR_INFOFRAME_STATE_TRANSITIONING) {
        nvDpyAssignSDRInfoFramePayload(&hdrInfoFrame.payload);

        frequency = NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_EVERY_FRAME;
    } else {
        nvAssert(pHeadState->hdrInfoFrame.state == NVKMS_HDR_INFOFRAME_STATE_DISABLED);

        nvDpyAssignSDRInfoFramePayload(&hdrInfoFrame.payload);

        frequency = NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_SINGLE_FRAME;
    }

    UpdateInfoFrameFlipStatePre(currentTransmitCtrl, newTransmitCtrl, frequency, NV_TRUE);

    pDevEvo->hal->SendHdmiInfoFrame(
        pDispEvo,
        head,
        currentTransmitCtrl,
        (NVT_INFOFRAME_HEADER *) &hdrInfoFrame.header,
        (/* header length */ sizeof(hdrInfoFrame.header) +
         /* payload length */ hdrInfoFrame.header.length),
        TRUE /* needChecksum */);

    UpdateInfoFrameFlipStatePost(currentTransmitCtrl);
}


/*
 * Build and send an AMD FreeSync SPD InfoFrame (type 0x83, AMD OUI 0x00001A)
 * matching Linux 7.4 drivers/gpu/drm/amd/display/modules/freesync/freesync.c.
 *
 * Uses v1 by default and upgrades to v3 when the sink's AMD VSDB v3+ advertises
 * a max refresh rate above 255 Hz (since v1 saturates at 255 Hz).
 */
static void SendAmdFreeSyncSpdInfoFrame(
    const NVDispEvoRec *pDispEvo,
    const NvU32 head,
    const NVDpyEvoRec *pDpyEvo,
    NvEvoInfoFrameTransmitControl *currentTransmitCtrl,
    NvEvoInfoFrameTransmitControl *newTransmitCtrl,
    NvBool enabled,
    NvBool active)
{
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    const AMD_VSDB_PARSED_INFO *pAmdVsdb = &pDpyEvo->parsedEdid.info.amdVsdbInfo;
    const NvBool useV3 = (pAmdVsdb->version >= 3) &&
                         (pAmdVsdb->maxRefreshRate > 255);
    const NvU32 modeMaxHz = (NvU32)((nvGetRefreshRatex10K(&pHeadState->timings) + 5000) / 10000);
    NvU32 maxHz = pAmdVsdb->maxRefreshRate;
    NvU32 minHz = pHeadState->timings.vrr.minRefreshRate;
    NvU32 minProgrammed;
    NVT_SPD_INFOFRAME spdInfoFrame = { };
    NvU8 *pPayload = (NvU8 *)&spdInfoFrame.Data;
    const NvEvoInfoFrameTransmitFrequency frequency = enabled ?
        NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_EVERY_FRAME :
        NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_SINGLE_FRAME;

    nvAssert(currentTransmitCtrl != NULL);

    if (!pAmdVsdb->valid || !pAmdVsdb->freesyncSupported) {
        return;
    }

    if ((modeMaxHz > 0) && (maxHz > modeMaxHz)) {
        maxHz = modeMaxHz;
    }
    if (minHz == 0) {
        minHz = pAmdVsdb->minRefreshRate;
    }
    if (minHz > maxHz) {
        minHz = maxHz;
    }

    /*
     * Matches Linux freesync.c:
     * - v1: program min_hz only while active; otherwise program max_hz.
     * - v3: program min_hz whenever enabled (active or inactive); max_hz when disabled.
     */
    if (!enabled) {
        minProgrammed = maxHz;
    } else if (active || useV3) {
        minProgrammed = minHz;
    } else {
        minProgrammed = maxHz;
    }

    spdInfoFrame.Header.type = NVT_INFOFRAME_TYPE_SOURCE_PRODUCT_DESCRIPTION;
    spdInfoFrame.Header.version = useV3 ? 0x03 : 0x01;
    spdInfoFrame.Header.length = useV3 ? 0x10 : 0x08;

    /* PB1..PB3: 24-bit AMD IEEE OUI (0x00001A, little-endian). */
    pPayload[0] = 0x1A;
    pPayload[1] = 0x00;
    pPayload[2] = 0x00;

    /* PB6: bit 0 = Supported, bit 1 = Enabled, bit 2 = Active. */
    pPayload[5] = 0x01;
    if (enabled) {
        pPayload[5] |= 0x02;
        if (active || nvkms_hdmi_freesync_desktop_mode()) {
            pPayload[5] |= 0x04;
        }
    }

    if (useV3) {
        /* PB7/PB8: LSB of min/max Hz; PB11/PB12: bits 11:8; PB16: FixedRate=0. */
        pPayload[6]  = (NvU8)(minProgrammed & 0xFF);
        pPayload[7]  = (NvU8)(maxHz & 0xFF);
        pPayload[10] = (NvU8)((minProgrammed >> 8) & 0x0F);
        pPayload[11] = (NvU8)((maxHz >> 8) & 0x0F);
        pPayload[15] = 0x00;
    } else {
        /* v1 holds each refresh rate in a single byte; saturate at 255 Hz. */
        pPayload[6] = (NvU8)NV_MIN(minProgrammed, 255U);
        pPayload[7] = (NvU8)NV_MIN(maxHz, 255U);
    }

    if (newTransmitCtrl != NULL) {
        UpdateInfoFrameFlipStatePre(currentTransmitCtrl,
                                    newTransmitCtrl,
                                    frequency,
                                    NV_TRUE);
    } else {
        currentTransmitCtrl->newEnabled = NV_TRUE;
        currentTransmitCtrl->newFlipSynchronized = NV_FALSE;
        currentTransmitCtrl->frequency = frequency;
    }

    pDevEvo->hal->SendHdmiInfoFrame(
        pDispEvo,
        head,
        currentTransmitCtrl,
        (NVT_INFOFRAME_HEADER *)&spdInfoFrame.Header,
        sizeof(spdInfoFrame),
        TRUE /* needChecksum */);

    UpdateInfoFrameFlipStatePost(currentTransmitCtrl);
}

static void DisableAmdFreeSyncSpdInfoFrame(
    const NVDispEvoRec *pDispEvo,
    const NvU32 head,
    NvEvoInfoFrameTransmitControl *currentTransmitCtrl,
    NvEvoInfoFrameTransmitControl *newTransmitCtrl)
{
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;

    nvAssert(currentTransmitCtrl != NULL);

    if (newTransmitCtrl != NULL) {
        UpdateInfoFrameFlipStatePre(currentTransmitCtrl,
                                    newTransmitCtrl,
                                    NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_SINGLE_FRAME,
                                    NV_FALSE);
    } else {
        currentTransmitCtrl->newEnabled = NV_FALSE;
        currentTransmitCtrl->newFlipSynchronized = NV_FALSE;
        currentTransmitCtrl->frequency =
            NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_SINGLE_FRAME;
    }

    pDevEvo->hal->DisableHdmiInfoFrame(
        pDispEvo,
        head,
        currentTransmitCtrl,
        NVT_INFOFRAME_TYPE_SOURCE_PRODUCT_DESCRIPTION);

    UpdateInfoFrameFlipStatePost(currentTransmitCtrl);
}

/*
 * Send video and 3D InfoFrames for HDMI.
 */
void nvUpdateHdmiInfoFrames(const NVDispEvoRec *pDispEvo,
                            const NvU32 head,
                            const NVDpyAttributeColor *pDpyColor,
                            const NVDispHeadInfoFrameStateEvoRec *pInfoFrameState,
                            NvEvoInfoframeFlipState *flipState,
                            NvEvoInfoFrameTransmitControl *newTransmitCtrl,
                            NVDpyEvoRec *pDpyEvo)
{
    NvBool allmActive;
    NvBool hdrReplacesVsif;

    if (!nvDpyIsHdmiEvo(pDpyEvo)) {
        return;
    }

    if (!newTransmitCtrl) {
        return;
    }

    if (!pDpyEvo->parsedEdid.valid) {
        nvEvoLogDispDebug(
            pDispEvo, EVO_LOG_WARN,
            "No EDID: cannot construct video/vendor-specific info frame");
        return;
    }

    SendVideoInfoFrame(pDispEvo,
                       head,
                       pDpyColor,
                       pInfoFrameState,
                       &flipState->videoInfoframeTransmitCtrl,
                       newTransmitCtrl,
                       pDpyEvo->contentType,
                       &pDpyEvo->parsedEdid.info);

    allmActive = GetAllmActive(pDispEvo, pDpyEvo, pDpyEvo->apiHead);

    /* SendHDRInfoFrame() uses the vendor-specific slot on these GPUs */
    hdrReplacesVsif =
        !pDispEvo->pDevEvo->caps.supportsGenericSharedInfoFrames &&
        nvDpyIsHDRCapable(pDpyEvo);

    SendVendorSpecificInfoFrame(pDispEvo,
                                head,
                                pInfoFrameState,
                                &flipState->vendorSpecificInfoframeTransmitCtrl,
                                newTransmitCtrl,
                                &pDpyEvo->parsedEdid.info,
                                allmActive,
                                hdrReplacesVsif);

    SendHDRInfoFrame(pDpyEvo,
                     head,
                     pInfoFrameState,
                     &flipState->hdrStaticMetadataTransmitCtrl,
                     newTransmitCtrl);

    if (pDpyEvo->hdmi.useAmdFreeSync &&
        (pDpyEvo->apiHead < pDispEvo->pDevEvo->numApiHeads)) {
        const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
        const NVDispApiHeadStateEvoRec *pApiHeadState =
            &pDispEvo->apiHeadState[pDpyEvo->apiHead];
        const NvBool vrrEnabled =
            (pHeadState->timings.vrr.type != NVKMS_VRR_TYPE_NONE);

        SendAmdFreeSyncSpdInfoFrame(pDispEvo,
                                    head,
                                    pDpyEvo,
                                    &flipState->spdInfoframeTransmitCtrl,
                                    newTransmitCtrl,
                                    vrrEnabled,
                                    vrrEnabled && pApiHeadState->vrr.active);
    } else if (flipState->spdInfoframeTransmitCtrl.curEnabled) {
        DisableAmdFreeSyncSpdInfoFrame(pDispEvo,
                                       head,
                                       &flipState->spdInfoframeTransmitCtrl,
                                       newTransmitCtrl);
    }
}

static void SetDpAudioMute(const NVDispEvoRec *pDispEvo,
                           const NvU32 displayId, const NvBool mute)
{
    NV0073_CTRL_DP_SET_AUDIO_MUTESTREAM_PARAMS params = { 0 };
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvU32 ret;

    params.displayId = displayId;
    params.mute = mute;

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_DP_SET_AUDIO_MUTESTREAM,
                         &params,
                         sizeof(params));

    if (ret != NVOS_STATUS_SUCCESS) {
        nvEvoLogDispDebug(pDispEvo, EVO_LOG_ERROR, "NvRmControl"
                          "(NV0073_CTRL_CMD_DP_SET_AUDIO_MUTESTREAM) failed"
                          "return status = %d...", ret);
    }
}

static void SetDpAudioEnable(const NVDispEvoRec *pDispEvo,
                             const NvU32 head, const NvBool enable)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    const NVConnectorEvoRec *pConnectorEvo = pHeadState->pConnectorEvo;
    NV0073_CTRL_DFP_SET_AUDIO_ENABLE_PARAMS params = { 0 };
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvU32 ret;

    /* Mute audio stream before disabling it */
    if (!enable) {
        SetDpAudioMute(pDispEvo, pHeadState->activeRmId, TRUE);
    }

    params.displayId = pHeadState->activeRmId;
    params.enable = enable;

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_DFP_SET_AUDIO_ENABLE,
                         &params,
                         sizeof(params));

    if (ret != NVOS_STATUS_SUCCESS) {
        nvEvoLogDisp(pDispEvo, EVO_LOG_ERROR,
                     "%s: Failed to %s DisplayPort audio stream-%u",
                     pConnectorEvo->name,
                     enable ? "enable" : "disable",
                     head);
    }

    /* Unmute audio stream after enabling it */
    if (enable) {
        SetDpAudioMute(pDispEvo, pHeadState->activeRmId, FALSE);
    }
}

/*
 * Uses RM control to mute HDMI audio stream at source side.
 */
static void SetHdmiAudioMute(const NVDispEvoRec *pDispEvo,
                             const NvU32 head, const NvBool mute)
{
    NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_AUDIO_MUTESTREAM_PARAMS params = { };
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvU32 ret;

    params.displayId = pHeadState->activeRmId;
    params.mute = (mute ? NV0073_CTRL_SPECIFIC_SET_HDMI_AUDIO_MUTESTREAM_TRUE :
        NV0073_CTRL_SPECIFIC_SET_HDMI_AUDIO_MUTESTREAM_FALSE);

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_AUDIO_MUTESTREAM,
                         &params,
                         sizeof(params));

    if (ret != NVOS_STATUS_SUCCESS) {
        nvAssert(!"NV0073_CTRL_CMD_SPECIFIC_SET_HDMI_AUDIO_MUTESTREAM failed");
    }
}

static void EnableHdmiAudio(const NVDispEvoRec *pDispEvo,
                            const NvU32 head, const NvBool enable)
{
    /*
     * XXX Is it correct to use pktType_GeneralControl to mute/unmute
     * the audio? pktType_GeneralControl controls both the audio and video data.
     */
    static const NvU8 InfoframeMutePacket[] = {
        pktType_GeneralControl, 0, 0, HDMI_GENCTRL_PACKET_MUTE_ENABLE, 0, 0, 0, 0,
        0, 0
    };
    static const NvU8 InfoframeUnMutePacket[] = {
        pktType_GeneralControl, 0, 0, HDMI_GENCTRL_PACKET_MUTE_DISABLE, 0, 0, 0, 0,
        0, 0
    };
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    NV0073_CTRL_SPECIFIC_SET_OD_PACKET_PARAMS params = { 0 };
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvU32 ret;

    params.displayId = pHeadState->activeRmId;
    params.transmitControl =
        DRF_DEF(0073_CTRL_SPECIFIC, _SET_OD_PACKET_TRANSMIT_CONTROL, _ENABLE, _YES) |
        DRF_DEF(0073_CTRL_SPECIFIC, _SET_OD_PACKET_TRANSMIT_CONTROL, _OTHER_FRAME, _DISABLE) |
        DRF_DEF(0073_CTRL_SPECIFIC, _SET_OD_PACKET_TRANSMIT_CONTROL, _SINGLE_FRAME, _DISABLE) |
        DRF_DEF(0073_CTRL_SPECIFIC, _SET_OD_PACKET_TRANSMIT_CONTROL, _ON_HBLANK, _DISABLE) |
        DRF_DEF(0073_CTRL_SPECIFIC, _SET_OD_PACKET_TRANSMIT_CONTROL, _VIDEO_FMT, _SW_CONTROLLED) |
        DRF_DEF(0073_CTRL_SPECIFIC, _SET_OD_PACKET_TRANSMIT_CONTROL, _RESERVED_LEGACY_MODE, _NO);

    params.packetSize = sizeof(InfoframeMutePacket);

    nvAssert(sizeof(InfoframeMutePacket) == sizeof(InfoframeUnMutePacket));

    nvkms_memcpy(params.aPacket,
                 enable ? InfoframeUnMutePacket : InfoframeMutePacket,
                 params.packetSize);

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_SPECIFIC_SET_OD_PACKET,
                         &params,
                         sizeof(params));

    if (ret != NVOS_STATUS_SUCCESS) {
        nvAssert(!"NV0073_CTRL_CMD_SPECIFIC_SET_OD_PACKET failed");
    }
}

/*
 * Return TRUE if the Short Audio Descriptor has a non-reserved audio format
 * code. Unused entries in NVT_EDID_CEA861_INFO::audio[] are zero, so they
 * are reported as reserved as well.
 */
static NvBool IsValidSad(const NVT_3BYTES *pSad)
{
    return (pSad->byte1 & NVT_CEA861_AUDIO_FORMAT_MASK) !=
           (NVT_CEA861_AUDIO_FORMAT_RSVD << NVT_CEA861_AUDIO_FORMAT_SHIFT);
}

static const NVT_EDID_CEA861_INFO *GetMaxSampleRateExtBlock(
    const NVDpyEvoRec *pDpyEvo,
    const NVParsedEdidEvoRec *pParsedEdid,
    NvU32 *pMaxFreqSupported)
{
    const NVDevEvoRec *pDevEvo = pDpyEvo->pDispEvo->pDevEvo;
    const NVT_EDID_CEA861_INFO *pExt861 = NULL;
    int extIndex;
    int i;

   *pMaxFreqSupported = 0;

    for (extIndex = 0; TRUE; extIndex++) {

        NvU8 sampleRateMask = 0;
        const NVT_EDID_CEA861_INFO *pTmpExt861 =
                                    GetExt861(pParsedEdid, extIndex);
        NvU32 maxFreqSupported = 0;

        if (pTmpExt861 == NULL) {
            break;
        }

        /* loop through all SAD to find out the max supported rate */
        for (i = 0; i < NVT_CEA861_AUDIO_MAX_DESCRIPTOR; i++) {

            const NvU8 byte2 = pTmpExt861->audio[i].byte2;

            if (!IsValidSad(&pTmpExt861->audio[i])) {
                continue;
            }

            if ((byte2 & NVT_CEA861_AUDIO_SAMPLE_RATE_MASK) > sampleRateMask) {
                sampleRateMask = byte2 & NVT_CEA861_AUDIO_SAMPLE_RATE_MASK;
            }
        }

        if (sampleRateMask != 0) {
            /* get the highest bit index */
            for (i = 7; i >= 1; i--) {
                if ((1<<(i-1)) & sampleRateMask) {
                    maxFreqSupported = i;
                    break;
                }
            }
        } else if (pTmpExt861->basic_caps & NVT_CEA861_CAP_BASIC_AUDIO) {
            /*
             * no short audio descriptor found, try the basic cap
             * Uncompressed, two channel, digital audio. Exact parameters are
             * determined by the interface specification used with CEA-861-D
             * (e.g., 2 channel IEC 60958 LPCM, 32, 44.1, and 48 kHz
             * sampling rates, 16 bits/sample).
             */
            maxFreqSupported =
                NV0073_CTRL_DFP_ELD_AUDIO_CAPS_MAX_FREQ_SUPPORTED_0480KHZ;
        }

        /* Cap DP audio to 48 KHz unless device supports 192 KHz */
        if (nvConnectorUsesDPLib(pDpyEvo->pConnectorEvo) &&
            !pDevEvo->hal->caps.supportsDPAudio192KHz &&
            (maxFreqSupported >
             NV0073_CTRL_DFP_ELD_AUDIO_CAPS_MAX_FREQ_SUPPORTED_0480KHZ)) {
            maxFreqSupported =
                NV0073_CTRL_DFP_ELD_AUDIO_CAPS_MAX_FREQ_SUPPORTED_0480KHZ;
        }

        if (maxFreqSupported > *pMaxFreqSupported) {
            *pMaxFreqSupported = maxFreqSupported;
            pExt861 = pTmpExt861;
        }
    }

    return pExt861;
}

/*
 * Search a CEA-861 block for a Vendor Specific Data Block
 * with an IEEE "HDMI Licensing, LLC" OUI.
 *
 * If  found, returns VSDB_DATA * to Vendor Specific Data Block
 * If !found, returns NULL
 */
static const VSDB_DATA *GetVsdb(const NVT_EDID_CEA861_INFO *pExt861)
{
    const VSDB_DATA *pVsdb = NULL;

    for (int i = 0; i < pExt861->total_vsdb; i++) {
        if (pExt861->vsdb[i].ieee_id == NVT_CEA861_HDMI_IEEE_ID) {
            pVsdb = &pExt861->vsdb[i];
            break;
        }
    }
    return pVsdb;
}

static NvBool FillELDBuffer(const NVDpyEvoRec *pDpyEvo,
                            const NvU32 displayId,
                            const NVParsedEdidEvoRec *pParsedEdid,
                            NVEldEvoRec *pEld,
                            NvU32 *pMaxFreqSupported)
{
    const NVT_EDID_CEA861_INFO *pExt861;
    NvU32 SADCount, monitorNameLen;
    NvU8 name[NVT_EDID_LDD_PAYLOAD_SIZE + 1];
    NVT_STATUS status;
    NvU32 i;
    NvU8 EldSAI = 0;
    NvU8 EldAudSynchDelay = 0;
    const VSDB_DATA *pVsdb;
    NvBool isDisplayPort = nvConnectorUsesDPLib(pDpyEvo->pConnectorEvo);

    pExt861 = GetMaxSampleRateExtBlock(pDpyEvo, pParsedEdid, pMaxFreqSupported);

    if (pExt861 == NULL) {
        return FALSE;
    }

    /* ELD header block: offset 0: ELD_Ver */
    pEld->buffer[0] = NVT_ELD_VER_2 << 3;

    /* Baseline block: offset 4: CEA_EDID_Ver 
     * If native DisplayID is in use, default to CEA861_REV_B
     * (version 3; first version with SAD support). The native
     * DisplayID CTA-861 data block encapsulation omits the CTA
     * version.
     */
    pEld->buffer[4] =
        (pDpyEvo->edid.isNativeDID ? NVT_CEA861_REV_B : pExt861->revision) << 5;

    /* offset 5: SAD_Count; filled in below, once the SADs are copied */

    /* offset 5: Conn_Type */
    if (isDisplayPort) {
        pEld->buffer[5] = NVT_ELD_CONN_TYPE_DP << 2;
    } else {
        pEld->buffer[5] = NVT_ELD_CONN_TYPE_HDMI << 2;
    }

    /* offset 5 b0: HDCP; always 0 for now */

    pVsdb = GetVsdb(pExt861);
    /* offset 5 b1=1 if Supports_AI; always 0 for DP */
    if ((!isDisplayPort) &&
        (pVsdb != NULL) &&
        (pVsdb->vendor_data_size > 2)) {
        EldSAI = pVsdb->vendor_data[2];
        EldSAI >>= 7;
    }
    pEld->buffer[5] |= EldSAI << 1;

    /* offset 6: Aud_Synch_delay in units of 2 msec */
    if ((pVsdb != NULL) &&
        (pVsdb->vendor_data_size > 6)) {
        EldAudSynchDelay = pVsdb->vendor_data[6];
    }
    pEld->buffer[6] = EldAudSynchDelay;

    /* offset 7: speaker allocation multiple allocation is not supported in ELD */
    pEld->buffer[7] = pExt861->speaker[0].byte1;

    /*
     * offset 8 ~ 15: port ID; nobody knows what port ID is, so far DD/RM/Audio
     * all agree to fill it with display Id.
     */
    pEld->buffer[8]  = displayId & 0xff;
    pEld->buffer[9]  = (displayId >> 8) & 0xff;
    pEld->buffer[10] = (displayId >> 16) & 0xff;
    pEld->buffer[11] = (displayId >> 24) & 0xff;

    /* offset 16 ~ 17: manufacturer name */
    pEld->buffer[16] = pParsedEdid->info.manuf_id & 0xff;
    pEld->buffer[17] = pParsedEdid->info.manuf_id >> 8;
    /* offset 18 ~ 19: product code */
    pEld->buffer[18] = pParsedEdid->info.product_id & 0xff;
    pEld->buffer[19] = (pParsedEdid->info.product_id >> 8) & 0xff;

    /*
     * offset 20 ~ 20 + MNL - 1: monitor name string (MNL - Monitor Name
     * Length)
     */

    monitorNameLen = 0;

    status = NvTiming_GetProductName(&pParsedEdid->info, name, sizeof(name));

    if (status == NVT_STATUS_SUCCESS) {
        /*
         * NvTiming_GetProductName returns a nul-terminated string. Figure out
         * how long it is and copy the bytes up to, but not including, the nul
         * terminator.
         */
        monitorNameLen = nvkms_strlen((char *)name);
        pEld->buffer[4] |= monitorNameLen;
        nvkms_memcpy(&pEld->buffer[20], name, monitorNameLen);
    }

    /*
     * offset 20 + MNL ~ 20 + MNL + (3 * SAD_Count) - 1 : CEA_SADs
     *
     * Skip SADs with a reserved audio format code instead of stopping at the
     * first one: some sinks place reserved (all zero) SADs ahead of valid
     * ones in their audio data block. SAD_Count is a 4-bit field, so at most
     * 15 SADs fit in the ELD.
     */
    SADCount = 0;
    for (i = 0; i < ARRAY_LEN(pExt861->audio); i++) {
        const size_t sadOffset =
            20 + monitorNameLen + SADCount * sizeof(NVT_3BYTES);

        if (!IsValidSad(&pExt861->audio[i])) {
            continue;
        }

        if ((SADCount >= 15) ||
            ((sadOffset + sizeof(NVT_3BYTES)) > sizeof(pEld->buffer))) {
            break;
        }

        nvkms_memcpy(&pEld->buffer[sadOffset], &pExt861->audio[i],
                     sizeof(NVT_3BYTES));
        SADCount++;
    }
    pEld->buffer[5] |= SADCount << 4;

    /*
     * The reserved section is not used yet.
     * offset 20 + MNL + (3 * SAD_Count) ~ 4 + Baseline_ELD_Len * 4 - 1;
     */

    /* Baseline block size in DWORD */
    i = (16 + monitorNameLen + SADCount * sizeof(NVT_3BYTES) +
        sizeof(NvU32) - 1) / sizeof(NvU32);
    pEld->buffer[2] = (NvU8)i;

    /* Update the entire ELD space */
    pEld->size = NV0073_CTRL_DFP_ELD_AUDIO_CAPS_ELD_BUFFER;

    return TRUE;
}

void nvHdmiDpConstructHeadAudioState(const NvU32 displayId,
                                     const NVDpyEvoRec *pDpyEvo,
                                     NVDispHeadAudioStateEvoRec *pAudioState)
{
    nvkms_memset(pAudioState, 0, sizeof(*pAudioState));

    /*
     * CRT and the DSI digital flat panel does not support audio. If (supported
     * == FALSE) the nvHdmiDpEnableDisableAudio does nothing.
     */
    if (pDpyEvo->pConnectorEvo->legacyType !=
            NV0073_CTRL_SPECIFIC_DISPLAY_TYPE_DFP ||
        pDpyEvo->pConnectorEvo->signalFormat ==
            NVKMS_CONNECTOR_SIGNAL_FORMAT_DSI) {
        return;
    }

    /*
     * The DP/TMDS digital flat panels supports audio, but do not enable audio
     * on the eDP and DVI displays. Some eDP panels goes blank when audio is
     * enabled, and DVI monitors do not support audio.
     *
     * If (supported == TRUE) and (enabled == FALSE) then
     * nvHdmiDpEnableDisableAudio() makes sure to keep audio disabled for
     * a given head.
     */
    pAudioState->supported = TRUE;

    if ((nvConnectorUsesDPLib(pDpyEvo->pConnectorEvo) &&
            pDpyEvo->internal) ||
        (!nvDpyIsHdmiEvo(pDpyEvo) &&
            !nvConnectorUsesDPLib(pDpyEvo->pConnectorEvo))) {
        return;
    }

    pAudioState->isAudioOverHdmi = nvDpyIsHdmiEvo(pDpyEvo);

    if (FillELDBuffer(pDpyEvo,
                      displayId,
                      &pDpyEvo->parsedEdid,
                      &pAudioState->eld,
                      &pAudioState->maxFreqSupported)) {
        pAudioState->enabled = TRUE;
    }
}

/*
 * Returns audio device entry of connector, which should
 * be attached to given head. Returns NONE if head is inactive.
 *
 * Each connector(SOR) supports four audio device entries, from 0 to 3,
 * which can drive four independent audio streams. Any head can be attached to
 * any audio device entry.
 *
 * Before audio-over-dp-mst support, by default the 0th device entry was
 * used when a given head was driving a DP-SST/HDMI/DVI display. This
 * function preserves that behavior. In the case of DP-MST, multiple heads
 * are attached to a single connector. In that case this functions returns
 * a device entry equal to the given head index.
 */
static NvU32 GetAudioDeviceEntry(const NVDispEvoRec *pDispEvo, const NvU32 head)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    const NVConnectorEvoRec *pConnectorEvo =
        pHeadState->pConnectorEvo;

    if (pConnectorEvo == NULL) {
        return NV0073_CTRL_DFP_ELD_AUDIO_CAPS_DEVICE_ENTRY_NONE;
    }

    ct_assert(NV_MAX_AUDIO_DEVICE_ENTRIES == NVKMS_MAX_HEADS_PER_DISP);

    if (nvConnectorUsesDPLib(pConnectorEvo) &&
            (nvDPGetActiveLinkMode(pConnectorEvo->pDpLibConnector) ==
             NV_DP_LINK_MODE_MST)) {
        return NV0073_CTRL_DFP_ELD_AUDIO_CAPS_DEVICE_ENTRY_0 + head;
    }

    return NV0073_CTRL_DFP_ELD_AUDIO_CAPS_DEVICE_ENTRY_0;
}

/*!
 * Send EDID-Like-Data (ELD) to RM.
 *
 * ELD should be updated under the following situations:
 *
 * 1. Power on reset
 * 2. Pre modeset
 * 3. HotPlug / Post modeset
 *
 * Apart from ELD, also update the following control flags:
 *
 * isPD       - Present Detect, indicates if the monitor is attached
 * isELDV     - indicates if the ELD is Valid
 *
 * The values of iSPD and isELDV should be:
 *
 * NV_ELD_POWER_ON_RESET : isPD = 0, isELDV = 0
 * NV_ELD_PRE_MODESET    : isPD = 1, isELDV = 0
 * NV_ELD_POST_MODESET   : isPD = 1, isELDV = 1
 *
 * The initial ELD case of each audio device entry in hardware is unknown.
 * Fortunately, NVConnectorEvoRec::audioDevEldCase[] is zero-initialized,
 * which means each audioDevEldCase[] array element will have initial
 * value NV_ELD_PRE_MODESET=0.
 *
 * That ensures that nvRemoveUnusedHdmiDpAudioDevice(), during
 * the first modeset, will reset all unused audio device entries to
 * NV_ELD_POWER_ON_RESET.
 *
 * \param[in]  pDispEvo       The disp of the displayId
 * \param[in]  displayId      The display device whose ELD should be updated.
 *                            This should be NVDispHeadStateEvoRec::activeRmId
 *                            in case of NV_ELD_PRE_MODESET and
 *                            NV_ELD_POST_MODESET, otherwise it should be
 *                            NVConnectorEvoRec::displayId.
 * \param[in]  deviceEntry    The device entry of connector.
 * \param[in[  isDP           The DisplayPort display device.
 * \param[in]  pParsedEdid    The parsed edid from which ELD should be
 *                            extracted.
 * \param[in]  eldCase        The condition that requires updating the ELD.
 */

static void RmSetELDAudioCaps(
    const NVDispEvoRec *pDispEvo,
    NVConnectorEvoRec *pConnectorEvo,
    const NvU32 displayId,
    const NvU32 deviceEntry,
    const NvU32 maxFreqSupported, const NVEldEvoRec *pEld,
    const NvEldCase eldCase)
{
    NV0073_CTRL_DFP_SET_ELD_AUDIO_CAP_PARAMS params = { 0 };
    NV2080_CTRL_OS_UNIX_AUDIO_DYNAMIC_POWER_PARAMS audio_power_params = { 0 };
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    NvBool isPD, isELDV;
    NvU32 ret;

    pConnectorEvo->audioDevEldCase[deviceEntry] = eldCase;

    /* setup the ctrl flag */
    switch(eldCase) {
        case NV_ELD_POWER_ON_RESET :
            isPD = isELDV = FALSE;
            break;
        case NV_ELD_PRE_MODESET :
            isPD = TRUE;
            isELDV = FALSE;
            break;
        case NV_ELD_POST_MODESET :
            isPD = isELDV = TRUE;
            break;
        default :
            return;
    }

    params.deviceEntry = deviceEntry;
    params.displayId = displayId;

    if (isELDV) {
        if (pEld->size == 0) {
            isPD = isELDV = FALSE;
        } else {
            ct_assert(sizeof(params.bufferELD) == sizeof(pEld->buffer));

            nvkms_memcpy(params.bufferELD, pEld->buffer, sizeof(pEld->buffer));
            params.numELDSize = pEld->size;

            params.maxFreqSupported = maxFreqSupported;
        }
    } else {
        params.numELDSize = 0;
    }

    params.ctrl =
        DRF_NUM(0073_CTRL, _DFP_ELD_AUDIO_CAPS, _CTRL_PD, isPD)|
        DRF_NUM(0073_CTRL, _DFP_ELD_AUDIO_CAPS, _CTRL_ELDV, isELDV);

    /*
     * ELD information won't be populated to GPU HDA controller driver if
     * HDA controller is in suspended state.
     * Issue NV2080_CTRL_CMD_OS_UNIX_AUDIO_DYNAMIC_POWER RM control call for
     * bringing the HDA controller in active state before writing ELD. Once ELD
     * data is written, then HDA controller can again go into suspended state.
     */
    audio_power_params.bEnter = FALSE;
    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->pSubDevices[pDispEvo->displayOwner]->handle,
                         NV2080_CTRL_CMD_OS_UNIX_AUDIO_DYNAMIC_POWER,
                         &audio_power_params, sizeof(audio_power_params));

    if (ret != NVOS_STATUS_SUCCESS)
        nvAssert(!"NV2080_CTRL_CMD_OS_UNIX_AUDIO_DYNAMIC_POWER failed");

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_DFP_SET_ELD_AUDIO_CAPS,
                         &params,
                         sizeof(params));

    if (ret != NVOS_STATUS_SUCCESS) {
        nvEvoLogDispDebug(pDispEvo, EVO_LOG_ERROR, "NvRmControl"
            "(NV0073_CTRL_CMD_DFP_SET_ELD_AUDIO_CAPS) failed"
            "return status = %d...", ret);
    }

    audio_power_params.bEnter = TRUE;
    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->pSubDevices[pDispEvo->displayOwner]->handle,
                         NV2080_CTRL_CMD_OS_UNIX_AUDIO_DYNAMIC_POWER,
                         &audio_power_params, sizeof(audio_power_params));

    if (ret != NVOS_STATUS_SUCCESS)
        nvAssert(!"NV2080_CTRL_CMD_OS_UNIX_AUDIO_DYNAMIC_POWER failed");

}

/*
 * If audio device is enabled (pHeadState->audio.enabled == TRUE) then
 * invalidate ELD buffer before disabling audio.
 */
static void InvalidateHeadEld(const NVDispEvoRec *pDispEvo,
                              const NvU32 head, const NvU32 deviceEntry)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    NVConnectorEvoRec *pConnectorEvo = pHeadState->pConnectorEvo;

    if (pHeadState->audio.enabled) {
        RmSetELDAudioCaps(pDispEvo,
                          pConnectorEvo,
                          pHeadState->activeRmId,
                          deviceEntry,
                          0 /* maxFreqSupported */,
                          NULL /* pEld */,
                          NV_ELD_PRE_MODESET);

        if (nvConnectorUsesDPLib(pConnectorEvo)) {
            SetDpAudioEnable(pDispEvo, head, FALSE /* enable */);
        }
    }
    nvHdmiReportExtconAudioState(pConnectorEvo, FALSE);
}

/*
 * If audio device is enabled (pHeadState->audio.enabled == TRUE) then
 * populate ELD buffer after enabling audio, otherwise make sure to remove
 * corresponding audio device.
 */
static void PublishHeadEld(const NVDispEvoRec *pDispEvo,
                           const NvU32 head, const NvU32 deviceEntry)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    NVConnectorEvoRec *pConnectorEvo = pHeadState->pConnectorEvo;

    if (pHeadState->audio.enabled) {
        if (nvConnectorUsesDPLib(pConnectorEvo)) {
            SetDpAudioEnable(pDispEvo, head, TRUE /* enable */);
        }

        RmSetELDAudioCaps(pDispEvo,
                          pConnectorEvo,
                          pHeadState->activeRmId,
                          deviceEntry,
                          pHeadState->audio.maxFreqSupported,
                          &pHeadState->audio.eld,
                          NV_ELD_POST_MODESET);
    } else {
        RmSetELDAudioCaps(pDispEvo,
                          pConnectorEvo,
                          nvDpyIdToNvU32(pConnectorEvo->displayId),
                          deviceEntry,
                          0 /* maxFreqSupported */,
                          NULL /* pEld */,
                          NV_ELD_POWER_ON_RESET);
    }
    nvHdmiReportExtconAudioState(pConnectorEvo, pHeadState->audio.enabled);
}

void nvHdmiDpEnableDisableAudio(const NVDispEvoRec *pDispEvo,
                                const NvU32 head, const NvBool enable)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    const NvU32 deviceEntry = GetAudioDeviceEntry(pDispEvo, head);

    /*
     * We should only reach this function for active heads, and therefore
     * pConnectorEvo and deviceEntry are valid.
     */
    nvAssert((pHeadState->pConnectorEvo != NULL) &&
             (deviceEntry != NV0073_CTRL_DFP_ELD_AUDIO_CAPS_DEVICE_ENTRY_NONE));

    if (!pHeadState->audio.supported) {
        return;
    }

    /* This is pre modeset code path. */
    if (!enable) {
        InvalidateHeadEld(pDispEvo, head, deviceEntry);
    }

    if (pHeadState->audio.isAudioOverHdmi) {
        EnableHdmiAudio(pDispEvo, head, enable);
        SetHdmiAudioMute(pDispEvo, head, !enable /* mute */);
        SendHdmiGcp(pDispEvo, head, !enable /* avmute */);
    }

    /* This is post modeset code path. */
    if (enable) {
        PublishHeadEld(pDispEvo, head, deviceEntry);
    }
}

/*
 * Rebuild the ELD of the head driving pDpyEvo after its EDID changed. Sinks
 * can change their audio capabilities while connected, e.g. when a TV wakes
 * from standby, and the ELD is otherwise only rebuilt on modeset.
 */
void nvHdmiDpRefreshEld(const NVDpyEvoRec *pDpyEvo)
{
    NVDispEvoPtr pDispEvo = pDpyEvo->pDispEvo;
    const NvU32 head = nvGetPrimaryHwHead(pDispEvo, pDpyEvo->apiHead);
    NVDispHeadStateEvoRec *pHeadState;
    NVDispHeadAudioStateEvoRec audio;
    NvU32 deviceEntry;

    if ((head == NV_INVALID_HEAD) || !pDpyEvo->parsedEdid.valid) {
        return;
    }

    pHeadState = &pDispEvo->headState[head];

    if (!pHeadState->audio.supported) {
        return;
    }

    nvHdmiDpConstructHeadAudioState(pHeadState->activeRmId, pDpyEvo, &audio);

    /* Changing between HDMI and DVI signaling needs a modeset. */
    if (audio.isAudioOverHdmi != pHeadState->audio.isAudioOverHdmi) {
        return;
    }

    if ((audio.enabled == pHeadState->audio.enabled) &&
        (audio.maxFreqSupported == pHeadState->audio.maxFreqSupported) &&
        (nvkms_memcmp(&audio.eld, &pHeadState->audio.eld,
                      sizeof(audio.eld)) == 0)) {
        return;
    }

    deviceEntry = GetAudioDeviceEntry(pDispEvo, head);

    InvalidateHeadEld(pDispEvo, head, deviceEntry);
    pHeadState->audio = audio;
    PublishHeadEld(pDispEvo, head, deviceEntry);
}

/*
 * Report HDMI capabilities to RM before modeset.
 */
void nvDpyUpdateHdmiPreModesetEvo(NVDpyEvoPtr pDpyEvo)
{
    if (!nvDpyIsHdmiEvo(pDpyEvo)) {
        pDpyEvo->pConnectorEvo->isHdmiEnabled = FALSE;
        return;
    }

    HdmiSendEnable(pDpyEvo, TRUE);
    pDpyEvo->pConnectorEvo->isHdmiEnabled = TRUE;
}

/*
 * Parse HDMI 2.1 ALLM capability from the EDID HF-VSDB.
 * Report ALLM only when the display advertises ALLM support and the HW has
 * separate generic shared infoframe slots.
 */
void nvDpyUpdateHdmiAllmCaps(NVDpyEvoPtr pDpyEvo)
{
    const NVParsedEdidEvoRec *pParsedEdid = &pDpyEvo->parsedEdid;
    const NVDevEvoRec *pDevEvo = pDpyEvo->pDispEvo->pDevEvo;
    NvBool edidAllmCapable;

    nvAssert(pParsedEdid->valid);

    edidAllmCapable =
        nvDpyIsHdmiEvo(pDpyEvo) &&
        (pParsedEdid->info.hdmiForumInfo.allm != 0);

    /*
     * Some HW shares the HDR and vendor-specific infoframe slot unless
     * generic shared infoframes are supported. Do not advertise ALLM on those
     * platforms so userspace cannot enable ALLM in a configuration that may
     * conflict with HDR signaling.
     */
    pDpyEvo->allmCapable =
        edidAllmCapable &&
        pDevEvo->caps.supportsGenericSharedInfoFrames;

    nvEvoLogDispDebug(pDpyEvo->pDispEvo, EVO_LOG_INFO,
                      "ALLM capability: edid=%d genericSharedInfoFrames=%d "
                      "reported=%d (isHdmi=%d, HF-VSDB allm=0x%x)",
                      edidAllmCapable,
                      pDevEvo->caps.supportsGenericSharedInfoFrames,
                      pDpyEvo->allmCapable,
                      nvDpyIsHdmiEvo(pDpyEvo),
                      pParsedEdid->info.hdmiForumInfo.allm);
}

#define MCCS_DEST_ADDR_8BIT        0x6E
#define MCCS_SRC_ADDR              0x51
#define MCCS_LENGTH_OFFSET         0x80
#define MCCS_OP_CODE_VCP_REQUEST   0x01
#define MCCS_OP_CODE_VCP_REPLY     0x02
#define MCCS_OP_CODE_VCP_SET       0x03
#define MCCS_VCP_FREESYNC_SUPPORT  0x0001
#define MCCS_VCP_FREESYNC_ENABLE   0x0101
/* DDC/CI needs a pause before a reply is read and before a message is resent. */
#define MCCS_INTERVAL_USEC         40000
/* Tries when the EDID is read; these sleep with nvkms_lock held. */
#define MCCS_SYNC_TRIES            2
/* Later tries, from a timer that doesn't sleep. */
#define FREESYNC_RETRY_COUNT       5
#define FREESYNC_RETRY_USEC        3000000

typedef enum {
    MCCS_FREESYNC_NO_REPLY,
    MCCS_FREESYNC_UNSUPPORTED,
    MCCS_FREESYNC_SUPPORTED,
} MccsFreeSyncReply;

typedef struct {
    NVDevEvoPtr pDevEvo;
    NvU32 hSubDevice;
    NvU32 hI2c;
    NvU8 portId;
} MccsI2c;

enum {
    FREESYNC_RETRY_SEND_REQUEST,
    FREESYNC_RETRY_READ_REPLY,
};

static NvBool MccsI2cOpen(const NVDpyEvoRec *pDpyEvo, MccsI2c *pI2c)
{
    const NVDispEvoRec *pDispEvo = pDpyEvo->pDispEvo;
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    const NvU32 sd = pDispEvo->displayOwner;
    NV0073_CTRL_SPECIFIC_GET_I2C_PORTID_PARAMS portParams = { };
    NvU32 ret;

    portParams.subDeviceInstance = sd;
    portParams.displayId = nvDpyIdToNvU32(pDpyEvo->pConnectorEvo->displayId);

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_SPECIFIC_GET_I2C_PORTID,
                         &portParams,
                         sizeof(portParams));
    if ((ret != NVOS_STATUS_SUCCESS) ||
        (portParams.ddcPortId == NV0073_CTRL_SPECIFIC_I2C_PORT_NONE)) {
        nvEvoLogDispDebug(pDispEvo, EVO_LOG_WARN,
                          "HDMI FreeSync: failed to get DDC I2C port (ret=0x%x, port=%u)",
                          ret, portParams.ddcPortId);
        return NV_FALSE;
    }

    pI2c->pDevEvo = pDevEvo;
    pI2c->hSubDevice = pDevEvo->pSubDevices[sd]->handle;
    /* GET_I2C_PORTID returns a 1-indexed port; ctrl402c expects 0-indexed. */
    pI2c->portId = (NvU8)(portParams.ddcPortId - 1);
    pI2c->hI2c = nvGenerateUnixRmHandle(&pDevEvo->handleAllocator);
    if (pI2c->hI2c == 0) {
        return NV_FALSE;
    }

    ret = nvRmApiAlloc(nvEvoGlobal.clientHandle,
                       pI2c->hSubDevice,
                       pI2c->hI2c,
                       NV40_I2C,
                       NULL);
    if (ret != NVOS_STATUS_SUCCESS) {
        nvEvoLogDispDebug(pDispEvo, EVO_LOG_WARN,
                          "HDMI FreeSync: failed to allocate NV40_I2C (ret=0x%x)",
                          ret);
        nvFreeUnixRmHandle(&pDevEvo->handleAllocator, pI2c->hI2c);
        return NV_FALSE;
    }

    return NV_TRUE;
}

static void MccsI2cClose(MccsI2c *pI2c)
{
    nvRmApiFree(nvEvoGlobal.clientHandle, pI2c->hSubDevice, pI2c->hI2c);
    nvFreeUnixRmHandle(&pI2c->pDevEvo->handleAllocator, pI2c->hI2c);
}

static NvBool MccsI2cBlockTransfer(const MccsI2c *pI2c,
                                   NvBool bWrite,
                                   NvU8 *pData,
                                   NvU32 len)
{
    NV402C_CTRL_I2C_TRANSACTION_PARAMS params = { };

    params.portId = pI2c->portId;
    params.deviceAddress = MCCS_DEST_ADDR_8BIT;
    params.transType = NV402C_CTRL_I2C_TRANSACTION_TYPE_I2C_BLOCK_RW;
    params.transData.i2cBlockData.bWrite = bWrite;
    params.transData.i2cBlockData.messageLength = len;
    params.transData.i2cBlockData.pMessage = NV_PTR_TO_NvP64(pData);

    return nvRmApiControl(nvEvoGlobal.clientHandle,
                          pI2c->hI2c,
                          NV402C_CTRL_CMD_I2C_TRANSACTION,
                          &params,
                          sizeof(params)) == NVOS_STATUS_SUCCESS;
}

/* Request the VCP value; read it MCCS_INTERVAL_USEC later. */
static NvBool MccsSendFreeSyncRequest(const MccsI2c *pI2c, const NvU8 vcpCode)
{
    NvU8 req[5];

    req[0] = MCCS_SRC_ADDR;
    req[1] = MCCS_LENGTH_OFFSET + 2;
    req[2] = MCCS_OP_CODE_VCP_REQUEST;
    req[3] = vcpCode;
    req[4] = MCCS_DEST_ADDR_8BIT ^ req[0] ^ req[1] ^ req[2] ^ req[3];

    return MccsI2cBlockTransfer(pI2c, NV_TRUE, req, sizeof(req));
}

static MccsFreeSyncReply MccsReadFreeSyncReply(const MccsI2c *pI2c,
                                               const NvU8 vcpCode)
{
    NvU8 reply[11] = { };

    /* A display that isn't ready answers with a null message. */
    if (!MccsI2cBlockTransfer(pI2c, NV_FALSE, reply, sizeof(reply)) ||
        (reply[1] <= MCCS_LENGTH_OFFSET) ||
        (reply[2] != MCCS_OP_CODE_VCP_REPLY) ||
        (reply[4] != vcpCode)) {
        return MCCS_FREESYNC_NO_REPLY;
    }

    /* reply[3] is the result code, reply[8..9] the present value. */
    if ((reply[3] != 0x00) ||
        ((reply[9] & MCCS_VCP_FREESYNC_SUPPORT) == 0)) {
        return MCCS_FREESYNC_UNSUPPORTED;
    }

    return MCCS_FREESYNC_SUPPORTED;
}

static NvBool MccsSendFreeSyncEnable(const MccsI2c *pI2c, const NvU8 vcpCode)
{
    NvU8 req[7];

    req[0] = MCCS_SRC_ADDR;
    req[1] = MCCS_LENGTH_OFFSET + 4;
    req[2] = MCCS_OP_CODE_VCP_SET;
    req[3] = vcpCode;
    req[4] = (NvU8)(MCCS_VCP_FREESYNC_ENABLE >> 8);
    req[5] = (NvU8)(MCCS_VCP_FREESYNC_ENABLE & 0xFF);
    req[6] = MCCS_DEST_ADDR_8BIT ^ req[0] ^ req[1] ^ req[2] ^ req[3] ^
             req[4] ^ req[5];

    return MccsI2cBlockTransfer(pI2c, NV_TRUE, req, sizeof(req));
}

/*
 * Perform the Linux 7.4 amdgpu MCCS/DDC FreeSync handshake when the AMD VSDB
 * specifies a nonzero freesyncVcpCode: query the VCP code for bit 0
 * (FreeSync supported), then write 0x0101 to enable it.
 *
 * This sleeps with nvkms_lock held, which delays flips on all displays, so
 * only try briefly: 40 ms if the display answers or refuses the request, 120
 * ms if it stays silent, 40 ms more if it refuses the enable command (plus the
 * I2C transfers).  The caller retries later if there is no reply.
 */
static MccsFreeSyncReply AmdFreeSyncMccsHandshake(const NVDpyEvoRec *pDpyEvo,
                                                  const NvU8 vcpCode)
{
    const NVDispEvoRec *pDispEvo = pDpyEvo->pDispEvo;
    MccsFreeSyncReply reply = MCCS_FREESYNC_NO_REPLY;
    MccsI2c i2c = { };
    NvBool enabled = NV_FALSE;
    int i;

    if (!MccsI2cOpen(pDpyEvo, &i2c)) {
        return MCCS_FREESYNC_NO_REPLY;
    }

    for (i = 0; (i < MCCS_SYNC_TRIES) && (reply == MCCS_FREESYNC_NO_REPLY); i++) {
        if (i > 0) {
            nvkms_usleep(MCCS_INTERVAL_USEC);
        }
        if (MccsSendFreeSyncRequest(&i2c, vcpCode)) {
            nvkms_usleep(MCCS_INTERVAL_USEC);
            reply = MccsReadFreeSyncReply(&i2c, vcpCode);
        }
    }

    if (reply == MCCS_FREESYNC_SUPPORTED) {
        for (i = 0; (i < MCCS_SYNC_TRIES) && !enabled; i++) {
            if (i > 0) {
                nvkms_usleep(MCCS_INTERVAL_USEC);
            }
            enabled = MccsSendFreeSyncEnable(&i2c, vcpCode);
        }
        /* Matches Linux 7.4 dm_helpers_mccs_vcp_set(): warn but keep supported. */
        nvEvoLogDispDebug(pDispEvo, enabled ? EVO_LOG_INFO : EVO_LOG_WARN,
                          "HDMI FreeSync: %s via MCCS VCP 0x%02x",
                          enabled ? "enabled" : "failed to enable", vcpCode);
    } else {
        nvEvoLogDispDebug(pDispEvo, EVO_LOG_INFO,
                          "HDMI FreeSync: MCCS VCP 0x%02x query: %s",
                          vcpCode,
                          (reply == MCCS_FREESYNC_NO_REPLY) ?
                              "no reply" : "not supported");
    }

    MccsI2cClose(&i2c);

    return reply;
}

static NvBool HdmiForumVrrAvailable(const NVDpyEvoRec *pDpyEvo)
{
    const NVT_HDMI_FORUM_INFO *pHfInfo =
        &pDpyEvo->parsedEdid.info.hdmiForumInfo;

    const NvU32 edidVrrMin = pHfInfo->vrr_min;
    const NvU32 edidVrrMax = pHfInfo->vrr_max;

    /*
     * HDMI 2.1: VRRmin is 1-48 Hz, VRRmax is 0 (up to the Base Refresh Rate)
     * or >= 100 Hz.  Anything else is an invalid HF-VSDB; don't use VRR.
     */
    const NvBool edidVrrValid =
        (edidVrrMin >= 1) && (edidVrrMin <= 48) &&
        ((edidVrrMax == 0) || (edidVrrMax >= 100));

    return nvkms_hdmi_forum_vrr() && edidVrrValid;
}

/*
 * Whether the EDID and module parameters select AMD FreeSync rather than HDMI
 * Forum VRR, provided that the display confirms it over DDC/CI if it lists a
 * VCP code.
 */
static NvBool HdmiPrefersAmdFreeSync(const NVDpyEvoRec *pDpyEvo)
{
    const AMD_VSDB_PARSED_INFO *pAmdVsdb = &pDpyEvo->parsedEdid.info.amdVsdbInfo;
    const NvU32 hfVrrMax = pDpyEvo->parsedEdid.info.hdmiForumInfo.vrr_max;

    if (!pDpyEvo->parsedEdid.valid ||
        !nvkms_hdmi_freesync() ||
        !nvDispSupportsVrr(pDpyEvo->pDispEvo) ||
        nvkms_conceal_vrr_caps() ||
        !nvDpyIsHdmiEvo(pDpyEvo)) {
        return NV_FALSE;
    }

    /*
     * Matches Linux 7.4 amdgpu_dm_update_freesync_caps(): require
     * freesyncSupported and a range wider than 10 Hz, without requiring
     * freesyncVcpCode != 0 (which breaks several HDMI FreeSync v2/v3 sinks).
     */
    if (!pAmdVsdb->valid ||
        !pAmdVsdb->freesyncSupported ||
        (pAmdVsdb->minRefreshRate < 1) ||
        (pAmdVsdb->maxRefreshRate <= pAmdVsdb->minRefreshRate + 10)) {
        return NV_FALSE;
    }

    return !HdmiForumVrrAvailable(pDpyEvo) ||
           ((hfVrrMax != 0) && (pAmdVsdb->maxRefreshRate > hfVrrMax));
}

static void SetHdmiVrrType(NVDpyEvoPtr pDpyEvo, NvBool useAmdFreeSync)
{
    const NVT_EDID_INFO *pInfo = &pDpyEvo->parsedEdid.info;
    const AMD_VSDB_PARSED_INFO *pAmdVsdb = &pInfo->amdVsdbInfo;

    pDpyEvo->hdmi.useAmdFreeSync = useAmdFreeSync;
    pDpyEvo->vrr.type = nvDpyIsAdaptiveSyncDefaultlisted(pDpyEvo) ?
        NVKMS_DPY_VRR_TYPE_ADAPTIVE_SYNC_DEFAULTLISTED :
        NVKMS_DPY_VRR_TYPE_ADAPTIVE_SYNC_NON_DEFAULTLISTED;

    if (useAmdFreeSync) {
        nvEvoLogDispDebug(pDpyEvo->pDispEvo, EVO_LOG_INFO,
                          "HDMI VRR: selected AMD FreeSync (VSDB v%u, %u-%u Hz, VCP 0x%02x, SPD v%u)",
                          pAmdVsdb->version,
                          pAmdVsdb->minRefreshRate,
                          pAmdVsdb->maxRefreshRate,
                          pAmdVsdb->freesyncVcpCode,
                          ((pAmdVsdb->version >= 3) &&
                           (pAmdVsdb->maxRefreshRate > 255)) ? 3 : 1);
    } else {
        nvEvoLogDispDebug(pDpyEvo->pDispEvo, EVO_LOG_INFO,
                          "HDMI VRR: selected HDMI Forum VRR (%u-%u Hz)",
                          pInfo->hdmiForumInfo.vrr_min,
                          pInfo->hdmiForumInfo.vrr_max);
    }
}

void nvHdmiCancelFreeSyncRetry(NVDpyEvoPtr pDpyEvo)
{
    nvkms_free_timer(pDpyEvo->hdmi.freeSyncRetryTimer);
    pDpyEvo->hdmi.freeSyncRetryTimer = NULL;
    pDpyEvo->hdmi.freeSyncRetriesLeft = 0;
}

static NvBool DpyHeadUsesVrr(const NVDpyEvoRec *pDpyEvo)
{
    const NVDispEvoRec *pDispEvo = pDpyEvo->pDispEvo;
    NvU32 head;

    if (pDpyEvo->apiHead == NV_INVALID_HEAD) {
        return NV_FALSE;
    }

    head = nvGetPrimaryHwHead(pDispEvo, pDpyEvo->apiHead);

    return (head != NV_INVALID_HEAD) &&
           (pDispEvo->headState[head].timings.vrr.type != NVKMS_VRR_TYPE_NONE);
}

/*
 * One step of a FreeSync handshake retry: send the request, or read the reply
 * to it.  The pause between the two is a timer too, so that nvkms_lock isn't
 * held during it.
 */
static void FreeSyncRetryTimerFired(void *dataPtr, NvU32 step)
{
    NVDpyEvoPtr pDpyEvo = dataPtr;
    const NvU8 vcpCode = pDpyEvo->parsedEdid.info.amdVsdbInfo.freesyncVcpCode;
    MccsFreeSyncReply reply = MCCS_FREESYNC_NO_REPLY;
    NvBool requestSent = NV_FALSE;
    MccsI2c i2c = { };

    nvkms_free_timer(pDpyEvo->hdmi.freeSyncRetryTimer);
    pDpyEvo->hdmi.freeSyncRetryTimer = NULL;

    /*
     * Leave a head alone that already does HDMI Forum VRR: its timings and
     * infoframes were set up for that.  The core channel is gone while the
     * GPU is suspended.
     */
    if ((pDpyEvo->pDispEvo->pDevEvo->core != NULL) &&
        !DpyHeadUsesVrr(pDpyEvo) &&
        MccsI2cOpen(pDpyEvo, &i2c)) {

        if (step == FREESYNC_RETRY_SEND_REQUEST) {
            requestSent = MccsSendFreeSyncRequest(&i2c, vcpCode);
        } else {
            reply = MccsReadFreeSyncReply(&i2c, vcpCode);

            if ((reply == MCCS_FREESYNC_SUPPORTED) &&
                !MccsSendFreeSyncEnable(&i2c, vcpCode)) {
                nvEvoLogDispDebug(pDpyEvo->pDispEvo, EVO_LOG_WARN,
                                  "HDMI FreeSync: failed to enable via MCCS VCP 0x%02x",
                                  vcpCode);
            }
        }

        MccsI2cClose(&i2c);
    }

    if (requestSent) {
        pDpyEvo->hdmi.freeSyncRetryTimer =
            nvkms_alloc_timer(FreeSyncRetryTimerFired, pDpyEvo,
                              FREESYNC_RETRY_READ_REPLY, MCCS_INTERVAL_USEC);
        return;
    }

    switch (reply) {
        case MCCS_FREESYNC_SUPPORTED:
            pDpyEvo->hdmi.freeSyncRetriesLeft = 0;
            SetHdmiVrrType(pDpyEvo, NV_TRUE);
            /* Let clients query the new VRR capability. */
            nvSendDpyEventEvo(pDpyEvo, NVKMS_EVENT_TYPE_DPY_CHANGED);
            break;
        case MCCS_FREESYNC_UNSUPPORTED:
            pDpyEvo->hdmi.freeSyncRetriesLeft = 0;
            break;
        case MCCS_FREESYNC_NO_REPLY:
            if (pDpyEvo->hdmi.freeSyncRetriesLeft > 0) {
                pDpyEvo->hdmi.freeSyncRetriesLeft--;
                pDpyEvo->hdmi.freeSyncRetryTimer =
                    nvkms_alloc_timer(FreeSyncRetryTimerFired, pDpyEvo,
                                      FREESYNC_RETRY_SEND_REQUEST,
                                      FREESYNC_RETRY_USEC);
            }
            break;
    }
}

/*
 * Retry the FreeSync handshake in the background, if the display needs one and
 * hasn't confirmed FreeSync yet.  It may not answer DDC/CI while it wakes up.
 */
void nvHdmiScheduleFreeSyncRetry(NVDpyEvoPtr pDpyEvo)
{
    if (nvConnectorUsesDPLib(pDpyEvo->pConnectorEvo) ||
        pDpyEvo->hdmi.useAmdFreeSync ||
        !HdmiPrefersAmdFreeSync(pDpyEvo) ||
        (pDpyEvo->parsedEdid.info.amdVsdbInfo.freesyncVcpCode == 0)) {
        return;
    }

    nvHdmiCancelFreeSyncRetry(pDpyEvo);

    /* The timer below is the first retry. */
    pDpyEvo->hdmi.freeSyncRetriesLeft = FREESYNC_RETRY_COUNT - 1;
    pDpyEvo->hdmi.freeSyncRetryTimer =
        nvkms_alloc_timer(FreeSyncRetryTimerFired, pDpyEvo,
                          FREESYNC_RETRY_SEND_REQUEST, FREESYNC_RETRY_USEC);
}

/*
 * Parse HDMI VRR capabilities from the EDID and GPU.
 *
 * Prefer HDMI Forum VRR (HF-VSDB) when enabled and valid unless AMD FreeSync
 * advertises a strictly higher maximum refresh rate (for example, 500 Hz vs
 * 360 Hz).  When HF-VSDB is missing, disabled via hdmi_forum_vrr=0, or has a
 * lower max, use AMD FreeSync (with MCCS/DDC handshake if the EDID lists a
 * nonzero freesyncVcpCode).
 */
void nvDpyUpdateHdmiVRRCaps(NVDpyEvoPtr pDpyEvo)
{
    const NvU8 vcpCode = pDpyEvo->parsedEdid.info.amdVsdbInfo.freesyncVcpCode;
    MccsFreeSyncReply reply = MCCS_FREESYNC_UNSUPPORTED;

    nvAssert(pDpyEvo->parsedEdid.valid);

    if (!nvDispSupportsVrr(pDpyEvo->pDispEvo) || nvkms_conceal_vrr_caps()) {
        return;
    }

    if (HdmiPrefersAmdFreeSync(pDpyEvo)) {
        reply = (vcpCode == 0) ?
            MCCS_FREESYNC_SUPPORTED : AmdFreeSyncMccsHandshake(pDpyEvo, vcpCode);
    }

    if (reply == MCCS_FREESYNC_SUPPORTED) {
        SetHdmiVrrType(pDpyEvo, NV_TRUE);
    } else if (HdmiForumVrrAvailable(pDpyEvo)) {
        SetHdmiVrrType(pDpyEvo, NV_FALSE);
    }

    if (reply == MCCS_FREESYNC_NO_REPLY) {
        nvHdmiScheduleFreeSyncRetry(pDpyEvo);
    }
}

void nvRemoveUnusedHdmiDpAudioDevice(const NVDispEvoRec *pDispEvo)
{
    NVConnectorEvoRec *pConnectorEvo;
    const NvU32 activeSorMask = nvGetActiveSorMask(pDispEvo);

    FOR_ALL_EVO_CONNECTORS(pConnectorEvo, pDispEvo) {
        NvU32 deviceEntry;

        // Only connectors with assigned SORs can have audio.
        if (pConnectorEvo->or.type != NV0073_CTRL_SPECIFIC_OR_TYPE_SOR ||
            pConnectorEvo->or.primary == NV_INVALID_OR) {
            continue;
        }

        // Check whether an active pConnectorEvo shares an SOR with this one.
        //
        // This is a workaround for the fact that
        // NV0073_CTRL_CMD_DFP_SET_ELD_AUDIO_CAPS takes a displayId rather than
        // an SOR index. See bug 1953489.
        if (nvIsConnectorActiveEvo(pConnectorEvo) &&
            (NVBIT(pConnectorEvo->or.primary) & activeSorMask) != 0x0) {
            continue;
        }

        for (deviceEntry = 0;
             deviceEntry < NV_MAX_AUDIO_DEVICE_ENTRIES;
             deviceEntry++) {

            /*
             * Skip if the audio device is enabled (ELD case is set to
             * NV_ELD_POST_MODESET by nvHdmiDpEnableDisableAudio()), or if the
             * audio device is already disabled (ELD case is set to
             * NV_ELD_POWER_ON_RESET).
             */
            if ((pConnectorEvo->audioDevEldCase[deviceEntry] ==
                        NV_ELD_POST_MODESET) ||
                    (pConnectorEvo->audioDevEldCase[deviceEntry] ==
                     NV_ELD_POWER_ON_RESET)) {
                continue;
            }

            RmSetELDAudioCaps(pDispEvo,
                              pConnectorEvo,
                              nvDpyIdToNvU32(pConnectorEvo->displayId),
                              deviceEntry,
                              0 /* maxFreqSupported */,
                              NULL /* pEld */,
                              NV_ELD_POWER_ON_RESET);
        }
    }
}

/*
 * Find the name of the given audio format, as described in the
 * CEA-861 specification's description of byte 1 in the Audio
 * Descriptor Block.  hasSampleSize and hasMaxBitRate (i.e., how to
 * interpret byte 3 of the Audio Descriptor Block) are a function of
 * audio format, so set them as a side effect of interpreting the
 * audio format.
 *
 * Note the return value is a const char * and should not be freed.
 */
static const char *GetCea861AudioFormatInfo(NvU8 format,
                                            NvBool *hasSampleSize,
                                            NvBool *hasMaxBitRate)
{
    static const struct {
        NvU8 format;
        NvBool hasSampleSize : 1;
        NvBool hasMaxBitRate : 1;
        const char *name;
    } audioFormatTable[] = {
        { NVT_CEA861_AUDIO_FORMAT_LINEAR_PCM, TRUE, FALSE,  "PCM"     },
        { NVT_CEA861_AUDIO_FORMAT_AC3,        FALSE, TRUE,  "AC-3"    },
        { NVT_CEA861_AUDIO_FORMAT_MPEG1,      FALSE, TRUE,  "MPEG-1"  },
        { NVT_CEA861_AUDIO_FORMAT_MP3,        FALSE, TRUE,  "MP3"     },
        { NVT_CEA861_AUDIO_FORMAT_MPEG2,      FALSE, TRUE,  "MPEG-2"  },
        { NVT_CEA861_AUDIO_FORMAT_AAC,        FALSE, TRUE,  "AAC"     },
        { NVT_CEA861_AUDIO_FORMAT_DTS,        FALSE, TRUE,  "DTS"     },
        { NVT_CEA861_AUDIO_FORMAT_ATRAC,      FALSE, TRUE,  "ATRAC"   },
        { NVT_CEA861_AUDIO_FORMAT_ONE_BIT,    FALSE, FALSE, "DSD"     },
        { NVT_CEA861_AUDIO_FORMAT_DDP,        FALSE, FALSE, "E-AC-3"  },
        { NVT_CEA861_AUDIO_FORMAT_DTS_HD,     FALSE, FALSE, "DTS-HD"  },
        { NVT_CEA861_AUDIO_FORMAT_MAT,        FALSE, FALSE, "MLP"     },
        { NVT_CEA861_AUDIO_FORMAT_DST,        FALSE, FALSE, "DSP"     },
        { NVT_CEA861_AUDIO_FORMAT_WMA_PRO,    FALSE, FALSE, "WMA Pro" },
    };

    int i;

    *hasSampleSize = FALSE;
    *hasMaxBitRate = FALSE;

    for (i = 0; i < ARRAY_LEN(audioFormatTable); i++) {
        if (format != audioFormatTable[i].format) {
            continue;
        }

        *hasSampleSize = audioFormatTable[i].hasSampleSize;
        *hasMaxBitRate = audioFormatTable[i].hasMaxBitRate;

        return audioFormatTable[i].name;
    }

    return "";
}


/*
 * Build a string description of the list of sample Rates, as
 * described in the CEA-861 specification's description of byte 2 in
 * the Audio Descriptor Block.
 *
 * Note the return value is a static char * and will be overwritten in
 * subsequent calls to this function.
 */
static const char *GetCea861AudioSampleRateString(NvU8 sampleRates)
{
    static const struct {
        NvU8 rate;
        const char *name;
    } sampleRateTable[] = {
        { NVT_CEA861_AUDIO_SAMPLE_RATE_32KHZ, "32KHz"  },
        { NVT_CEA861_AUDIO_SAMPLE_RATE_44KHZ, "44KHz"  },
        { NVT_CEA861_AUDIO_SAMPLE_RATE_48KHZ, "48KHz"  },
        { NVT_CEA861_AUDIO_SAMPLE_RATE_88KHZ, "88KHz"  },
        { NVT_CEA861_AUDIO_SAMPLE_RATE_96KHZ, "96KHz"  },
        { NVT_CEA861_AUDIO_SAMPLE_RATE_176KHZ,"176KHz" },
        { NVT_CEA861_AUDIO_SAMPLE_RATE_192KHZ,"192KHz" },
    };

    static char sampleRateString[64];

    NvBool first = TRUE;
    int i;
    char *s;
    int ret, bytesLeft = sizeof(sampleRateString);

    sampleRateString[0] = '\0';
    s = sampleRateString;

    for (i = 0; i < ARRAY_LEN(sampleRateTable); i++) {
        if (sampleRates & sampleRateTable[i].rate) {
            if (first) {
                first = FALSE;
            } else {
                ret = nvkms_snprintf(s, bytesLeft, ", ");
                s += ret;
                bytesLeft -= ret;
            }
            ret = nvkms_snprintf(s, bytesLeft, "%s", sampleRateTable[i].name);
            s += ret;
            bytesLeft -= ret;
        }
    }

    nvAssert(bytesLeft >= 0);

    return sampleRateString;
}


/*
 * Build a string description of the list of sample sizes, as
 * described in the CEA-861 specification's description of byte 3 in
 * the Audio Descriptor Block.
 *
 * Note the return value is a static char * and will be overwritten in
 * subsequent calls to this function.
 */
static const char *GetCea861AudioSampleSizeString(NvU8 sampleSizes)
{
    static const struct {
        NvU8 bit;
        const char *name;
    } sampleSizeTable[] = {
        { NVT_CEA861_AUDIO_SAMPLE_SIZE_16BIT, "16-bits" },
        { NVT_CEA861_AUDIO_SAMPLE_SIZE_20BIT, "20-bits" },
        { NVT_CEA861_AUDIO_SAMPLE_SIZE_24BIT, "24-bits" },
    };

    static char sampleSizeString[64];

    NvBool first = TRUE;
    int i;
    char *s;
    int ret, bytesLeft = sizeof(sampleSizeString);

    sampleSizeString[0] = '\0';
    s = sampleSizeString;

    for (i = 0; i < ARRAY_LEN(sampleSizeTable); i++) {
        if (sampleSizes & sampleSizeTable[i].bit) {
            if (first) {
                first = FALSE;
            } else {
                ret = nvkms_snprintf(s, bytesLeft, ", ");
                s += ret;
                bytesLeft -= ret;
            }
            ret = nvkms_snprintf(s, bytesLeft, "%s", sampleSizeTable[i].name);
            s += ret;
            bytesLeft -= ret;
        }
    }

    nvAssert(bytesLeft >= 0);

    return sampleSizeString;
}


/*
 * Log the speaker allocation data block, as described in the CEA-861
 * specification.
 */
static void LogEdidCea861SpeakerAllocationData(NVEvoInfoStringPtr pInfoString,
                                               NvU8 speaker)
{
    if ((speaker & NVT_CEA861_SPEAKER_ALLOC_MASK) == 0) {
        return;
    }

    nvEvoLogInfoString(pInfoString,
                       "  Speaker Allocation Data    :");

    if (speaker & NVT_CEA861_SPEAKER_ALLOC_FL_FR) {
        nvEvoLogInfoString(pInfoString,
                           "   Front Left + Front Right");
    }
    if (speaker & NVT_CEA861_SPEAKER_ALLOC_LFE) {
        nvEvoLogInfoString(pInfoString,
                           "   Low Frequency Effect");
    }
    if (speaker & NVT_CEA861_SPEAKER_ALLOC_FC) {
        nvEvoLogInfoString(pInfoString,
                           "   Front Center");
    }
    if (speaker & NVT_CEA861_SPEAKER_ALLOC_RL_RR) {
        nvEvoLogInfoString(pInfoString,
                           "   Rear Left + Rear Right");
    }
    if (speaker & NVT_CEA861_SPEAKER_ALLOC_RC) {
        nvEvoLogInfoString(pInfoString,
                           "   Rear Center");
    }
    if (speaker & NVT_CEA861_SPEAKER_ALLOC_FLC_FRC) {
        nvEvoLogInfoString(pInfoString,
                           "   Front Left Center + Front Right Center");
    }
    if (speaker & NVT_CEA861_SPEAKER_ALLOC_RLC_RRC) {
        nvEvoLogInfoString(pInfoString,
                           "   Rear Left Center + Rear Right Center");
    }
}


static void LogEdidCea861Info(NVEvoInfoStringPtr pInfoString,
                              const NVT_EDID_CEA861_INFO *pExt861,
                              NvBool logHeader)
{
    int vsdbIndex;
    int audioIndex;

    if (logHeader) {
        nvEvoLogInfoString(pInfoString,
                           " CEA-861 revision            : %d\n",
                           pExt861->revision);

        nvEvoLogInfoString(pInfoString,
                           "  Supports YCbCr 4:4:4       : %s",
                           (pExt861->basic_caps & NVT_CEA861_CAP_YCbCr_444) ?
                           "Yes" : "No");

        nvEvoLogInfoString(pInfoString,
                           "  Supports YCbCr 4:2:2       : %s",
                           (pExt861->basic_caps & NVT_CEA861_CAP_YCbCr_422) ?
                           "Yes" : "No");

        nvEvoLogInfoString(pInfoString,
                           "  Supports Basic Audio       : %s",
                           (pExt861->basic_caps & NVT_CEA861_CAP_BASIC_AUDIO) ?
                           "Yes" : "No");
    } 

    /*
     * IEEE vendor registration IDs are tracked here:
     * https://standards.ieee.org/develop/regauth/oui/oui.txt
     */
    for (vsdbIndex = 0; vsdbIndex < pExt861->total_vsdb; vsdbIndex++) {
        const NvU32 ieeeId = pExt861->vsdb[vsdbIndex].ieee_id;
        nvEvoLogInfoString(pInfoString,
                           "  IEEE Vendor Registration ID: %02x-%02x-%02x",
                           (ieeeId >> 16) & 0xFF,
                           (ieeeId >> 8) & 0xFF,
                           ieeeId & 0xFF);
    }

    for (audioIndex = 0; audioIndex < ARRAY_LEN(pExt861->audio); audioIndex++) {

        NvU32 byte1, byte2, byte3;
        NvU8 format;
        NvU8 maxChannels;
        NvU8 sampleRates;
        const char *formatString;
        NvBool hasSampleSize;
        NvBool hasMaxBitRate;

        byte1 = pExt861->audio[audioIndex].byte1;
        byte2 = pExt861->audio[audioIndex].byte2;
        byte3 = pExt861->audio[audioIndex].byte3;

        if (!IsValidSad(&pExt861->audio[audioIndex])) {
            continue;
        }

        nvEvoLogInfoString(pInfoString,
                           "  Audio Descriptor           : %d", audioIndex);

        /*
         * byte 1 contains the Audio Format and the maximum number
         * of channels
         */

        format = ((byte1 & NVT_CEA861_AUDIO_FORMAT_MASK) >>
                  NVT_CEA861_AUDIO_FORMAT_SHIFT);

        formatString = GetCea861AudioFormatInfo(format,
                                                &hasSampleSize,
                                                &hasMaxBitRate);

        maxChannels = (byte1 & NVT_CEA861_AUDIO_MAX_CHANNEL_MASK) + 1;

        /* byte 2 contains the sample rates */

        sampleRates = (byte2 & NVT_CEA861_AUDIO_SAMPLE_RATE_MASK);

        /*
         * byte 3 varies, depending on Audio Format; interpret
         * using hasSampleSize and hasMaxBitRate
         */

        nvEvoLogInfoString(pInfoString,
                           "   Audio Format              : %s", formatString);
        nvEvoLogInfoString(pInfoString,
                           "   Maximum Channels          : %d", maxChannels);
        nvEvoLogInfoString(pInfoString,
                           "   Sample Rates              : %s",
                           GetCea861AudioSampleRateString(sampleRates));
        if (hasSampleSize) {
            nvEvoLogInfoString(pInfoString,
                               "   Sample Sizes              : %s",
                               GetCea861AudioSampleSizeString(byte3));
        }
        if (hasMaxBitRate) {
            nvEvoLogInfoString(pInfoString,
                               "   Maximum Bit Rate          : %d kHz",
                               byte3 * 8);
        }
    }

    LogEdidCea861SpeakerAllocationData(pInfoString, pExt861->speaker[0].byte1);
}

void nvLogEdidCea861InfoEvo(NVDpyEvoPtr pDpyEvo,
                            NVEvoInfoStringPtr pInfoString)
{
    int extIndex;

    for (extIndex = 0; TRUE; extIndex++) {
        const NVT_EDID_CEA861_INFO *pExt861 =
            GetExt861(&pDpyEvo->parsedEdid, extIndex);

        if (pExt861 == NULL) {
            break;
        }

        nvEvoLogInfoString(pInfoString,
                           "CEA-861 extension block #    : %d\n", extIndex);

        LogEdidCea861Info(pInfoString, pExt861, !pDpyEvo->edid.isNativeDID);
    }
}

/*
 * HDMI 2.0 4K@60hz uncompressed RGB 4:4:4 (6G mode) is allowed if:
 *
 * - The EDID and NVT_TIMING indicate the monitor supports it, or
 *   this check is overridden.
 */
NvBool nvHdmi204k60HzRGB444Allowed(const NVDpyEvoRec *pDpyEvo,
                                   const struct NvKmsModeValidationParams *pParams,
                                   const NVT_TIMING *pTiming)
{
    const NVParsedEdidEvoRec *pParsedEdid = &pDpyEvo->parsedEdid;

    const NvBool overrideMonitorCheck = ((pParams->overrides &
        NVKMS_MODE_VALIDATION_NO_HDMI2_CHECK) != 0);

    const NvBool monitorSupports444 =
        (IS_BPC_SUPPORTED_COLORFORMAT(pTiming->etc.rgb444.bpcs) &&
         (pParsedEdid->info.hdmiForumInfo.max_TMDS_char_rate > 0));

    nvAssert(pParsedEdid->valid);

    return overrideMonitorCheck || monitorSupports444;
}

static void SendVtem(const NVDispEvoRec *pDispEvo,
                     NvU32 head,
                     NVT_EXTENDED_METADATA_PACKET_INFOFRAME_CTRL *empCtrl,
                     NvBool enable,
                     NVEvoUpdateState *updateState)
{
    NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    NVT_EXTENDED_METADATA_PACKET_INFOFRAME empInfoFrame = { 0 };
    NvEvoInfoFrameTransmitControl transmitCtrl = { 0 };

    empCtrl->EnableVRR = enable;

    if (pDevEvo->hal->SendHdmiVrrVtem != NULL) {
        pDevEvo->hal->SendHdmiVrrVtem(pDevEvo, head, empCtrl, updateState);
        return;
    }

    transmitCtrl.frequency = enable ?
        NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_EVERY_FRAME :
        NV_EVO_INFOFRAME_TRANSMIT_FREQUENCY_SINGLE_FRAME;
    transmitCtrl.newEnabled = NV_TRUE;

    NvTiming_ConstructExtendedMetadataPacketInfoframe(empCtrl,
                                                      &empInfoFrame);

    // XXX Extended metadata infoframes do not contain a length header field.
    pDevEvo->hal->SendHdmiInfoFrame(
        pDispEvo,
        head,
        &transmitCtrl,
        (NVT_INFOFRAME_HEADER *) &empInfoFrame,
        sizeof(empInfoFrame),
        FALSE /* needChecksum */);
}

/*
 * Enable/disable HDMI adaptive sync infoframes.
 *
 * When the display uses AMD FreeSync (AMD VSDB), emit the AMD SPD InfoFrame
 * (0x83) and never transmit HDMI Forum VTEM (0x7F).  Otherwise, emit HDMI 2.1
 * VRR VTEM when hdmi_forum_vrr is enabled (default).
 */
void nvHdmiSetVRR(const NVDispEvoPtr pDispEvo,
                  NvU32 head,
                  const NVDpyEvoRec *pDpyEvo,
                  NVDispApiHeadStateEvoRec *pApiHeadState,
                  NvBool enable,
                  NvBool active,
                  NVEvoUpdateState *updateState)
{
    nvAssert(pDpyEvo != NULL);
    nvAssert(pApiHeadState != NULL);

    if (pDpyEvo->hdmi.useAmdFreeSync) {
        SendAmdFreeSyncSpdInfoFrame(
            pDispEvo,
            head,
            pDpyEvo,
            &pApiHeadState->infoFrame.flipState.spdInfoframeTransmitCtrl,
            NULL,
            enable,
            active);
        return;
    }

    if (!nvkms_hdmi_forum_vrr()) {
        return;
    }

    SendVtem(pDispEvo, head, &pApiHeadState->infoFrame.empCtrl, enable,
             updateState);
}

void nvHdmiDisableAmdFreeSync(const NVDispEvoPtr pDispEvo,
                              NvU32 head,
                              NVDispApiHeadStateEvoRec *pApiHeadState)
{
    nvAssert(pApiHeadState != NULL);

    DisableAmdFreeSyncSpdInfoFrame(
        pDispEvo,
        head,
        &pApiHeadState->infoFrame.flipState.spdInfoframeTransmitCtrl,
        NULL);
}

void nvHdmiDisableVtem(const NVDispEvoPtr pDispEvo,
                       NvU32 head,
                       NVDispApiHeadStateEvoRec *pApiHeadState,
                       NVEvoUpdateState *updateState)
{
    nvAssert(pApiHeadState != NULL);

    SendVtem(pDispEvo, head, &pApiHeadState->infoFrame.empCtrl, NV_FALSE,
             updateState);
}

/*
 * The HDMI library calls this function during initialization to ask the
 * implementation to allocate and map a NV*71_DISP_SF_USER object.  The
 * appropriate class, mapping size, and subdevice ID are provided.  A handle is
 * generated here and passed back to the library; the same handle is provided
 * in the symmetric HdmiLibRmFreeMemoryMap() function so we don't have to save
 * a copy of it in nvkms's data structures.
 */
static NvBool HdmiLibRmGetMemoryMap(
    NvHdmiPkt_CBHandle handle,
    NvU32 dispSfUserClassId,
    NvU32 dispSfUserSize,
    NvU32 sd,
    NvU32 *pDispSfHandle,
    void **pPtr)
{
    NVDevEvoRec *pDevEvo = handle;
    void *ptr = NULL;
    NvU32 ret;
    NvU32 dispSfHandle = nvGenerateUnixRmHandle(&pDevEvo->handleAllocator);

    if (dispSfHandle == 0) {
        return FALSE;
    }

    ret = nvRmApiAlloc(nvEvoGlobal.clientHandle,
                       pDevEvo->pSubDevices[sd]->handle,
                       dispSfHandle,
                       dispSfUserClassId,
                       NULL);

    if (ret != NVOS_STATUS_SUCCESS) {
        nvFreeUnixRmHandle(&pDevEvo->handleAllocator,
                           dispSfHandle);
        return FALSE;
    }

    ret = nvRmApiMapMemory(nvEvoGlobal.clientHandle,
                           pDevEvo->pSubDevices[sd]->handle,
                           dispSfHandle,
                           0,
                           dispSfUserSize,
                           &ptr,
                           0);
    if (ret != NVOS_STATUS_SUCCESS) {
        nvRmApiFree(nvEvoGlobal.clientHandle,
                    pDevEvo->pSubDevices[sd]->handle,
                    dispSfHandle);
        nvFreeUnixRmHandle(&pDevEvo->handleAllocator,
                           dispSfHandle);
        return FALSE;
    }

    *pDispSfHandle = dispSfHandle;
    *pPtr = ptr;

    return TRUE;
}

static void HdmiLibRmFreeMemoryMap(
    NvHdmiPkt_CBHandle handle,
    NvU32 sd,
    NvU32 dispSfHandle,
    void *ptr)
{
    NVDevEvoRec *pDevEvo = handle;
    NvU32 ret;

    if (ptr != NULL) {
        nvAssert(dispSfHandle != 0);
        ret = nvRmApiUnmapMemory(nvEvoGlobal.clientHandle,
                                 pDevEvo->pSubDevices[sd]->handle,
                                 dispSfHandle,
                                 ptr,
                                 0);
        if (ret != NVOS_STATUS_SUCCESS) {
            nvAssert(ret == NVOS_STATUS_SUCCESS);
        }
    }

    if (dispSfHandle) {
        ret = nvRmApiFree(nvEvoGlobal.clientHandle,
                          pDevEvo->pSubDevices[sd]->handle,
                          dispSfHandle);
        if (ret != NVOS_STATUS_SUCCESS) {
            nvAssert(ret == NVOS_STATUS_SUCCESS);
        }
        nvFreeUnixRmHandle(&pDevEvo->handleAllocator,
                           dispSfHandle);
    }
}

/* Wrapper around RmControl for 0073 (NV04_DISPLAY_COMMON) object. */
static NvBool HdmiLibRmDispControl(
    NvHdmiPkt_CBHandle handle,
    NvU32 subDevice,
    NvU32 cmd,
    void *pParams,
    NvU32 paramSize)
{
    NVDevEvoRec *pDevEvo = handle;
    NvU32 ret;

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         cmd,
                         pParams,
                         paramSize);

    return ret == NVOS_STATUS_SUCCESS;
}

static void HdmiLibAcquireMutex(
    NvHdmiPkt_CBHandle handle)
{
    /* The HDMI library only executes when nvkms calls it, and nvkms will only
     * call it while holding the nvkms lock.  So there is no concurrency to
     * protect against with this mutex. */
}

static void HdmiLibReleaseMutex(
    NvHdmiPkt_CBHandle handle)
{
}

static void *HdmiLibMalloc(NvHdmiPkt_CBHandle handle, NvLength len)
{
    return nvAlloc(len);
}

static void HdmiLibFree(NvHdmiPkt_CBHandle handle, void *p)
{
    nvFree(p);
}

static void HdmiLibPrint(
    NvHdmiPkt_CBHandle handle,
    const char *format, ...)
{
    const NVDevEvoRec *pDevEvo = handle;
    char *msg, prefix[30];

    if (!nvDoDebugLogging()) return;

    va_list ap;
    va_start(ap, format);
    msg = nv_vasprintf(format, ap);
    va_end(ap);
    if (msg == NULL) {
        return;
    }
    nvkms_snprintf(prefix, sizeof(prefix), "GPU:%d: HdmiPacketLibrary: ",
                   pDevEvo->gpuLogIndex);

    /* The HDMI library doesn't have log levels. It's pretty chatty (e.g., it
     * prints "Initialize Success" when it inits), so hardcode it to INFO level
     * for now. */
    nvkms_log(NVKMS_LOG_LEVEL_INFO, prefix, msg);

    nvFree(msg);
}

static void HdmiLibAssert(
    const char *expr,
    const char *filename,
    const char *function,
    unsigned int line)
{
#ifdef DEBUG
    nvDebugAssert(expr, filename, function, line);
#endif
}

static NvU64 hdmiLibTimerStartTime = 0;
static NvU64 hdmiLibTimerTimeout = 0;

static NvBool HdmiLibSetTimeout(NvHdmiPkt_CBHandle handle,
                                NvU32 timeoutUs)
{
    hdmiLibTimerTimeout = timeoutUs;
    hdmiLibTimerStartTime = nvkms_get_usec();
    return TRUE;
}

static NvBool HdmiLibCheckTimeout(NvHdmiPkt_CBHandle handle)
{
    const NvU64 currentTime = nvkms_get_usec();
    if (currentTime < hdmiLibTimerStartTime) {
        return TRUE;
    }
    return (currentTime - hdmiLibTimerStartTime) > hdmiLibTimerTimeout;
}

static const NVHDMIPKT_CALLBACK HdmiLibCallbacks =
{
    .rmGetMemoryMap = HdmiLibRmGetMemoryMap,
    .rmFreeMemoryMap = HdmiLibRmFreeMemoryMap,
    .rmDispControl2 = HdmiLibRmDispControl,
    .acquireMutex = HdmiLibAcquireMutex,
    .releaseMutex = HdmiLibReleaseMutex,
    .setTimeout = HdmiLibSetTimeout,
    .checkTimeout = HdmiLibCheckTimeout,
    .malloc = HdmiLibMalloc,
    .free = HdmiLibFree,
    .print = HdmiLibPrint,
    .assert = HdmiLibAssert,
};

void nvTeardownHdmiLibrary(NVDevEvoRec *pDevEvo)
{
    NvHdmiPkt_DestroyLibrary(pDevEvo->hdmiLib.handle);
}

NvBool nvInitHdmiLibrary(NVDevEvoRec *pDevEvo)
{
    pDevEvo->hdmiLib.handle =
        NvHdmiPkt_InitializeLibrary(pDevEvo->dispClass,
                                    pDevEvo->numSubDevices,
                                    pDevEvo, // callback handle
                                    &HdmiLibCallbacks,
                                    0,     // not used because we set
                                    NULL); // NVHDMIPKT_RM_CALLS_INTERNAL=0

    if (pDevEvo->hdmiLib.handle == NVHDMIPKT_INVALID_HANDLE) {
        pDevEvo->hdmiLib.handle = NULL;
        return FALSE;
    }

    return TRUE;
}

/* Failed link trainings of modesets in a row to report to the clients. */
#define MAX_REPORTED_FRL_LINK_FAILURES 3

static void SaveTrainedFrlCaps(NVDpyEvoPtr pDpyEvo)
{
    const NVEdidRec *pEdid = &pDpyEvo->edid;

    pDpyEvo->hdmi.lastTrainedFrl.valid = FALSE;

    if ((pEdid->buffer == NULL) ||
        (pEdid->length > sizeof(pDpyEvo->hdmi.lastTrainedFrl.edid))) {
        return;
    }

    pDpyEvo->hdmi.lastTrainedFrl.srcCaps = pDpyEvo->hdmi.srcCaps;
    pDpyEvo->hdmi.lastTrainedFrl.sinkCaps = pDpyEvo->hdmi.sinkCaps;
    pDpyEvo->hdmi.lastTrainedFrl.edidLength = pEdid->length;
    nvkms_memcpy(pDpyEvo->hdmi.lastTrainedFrl.edid, pEdid->buffer,
                 pEdid->length);
    pDpyEvo->hdmi.lastTrainedFrl.valid = TRUE;
}

/*
 * Go back to the caps of the last successful link training when the link can't
 * be assessed, or when a display that is off only trains at a lower rate. A
 * sink that just woke up may not be ready for link training for a while, and
 * without these caps its FRL-only modes (or those that need the higher rate)
 * would be gone from the mode list until the display is probed again.
 *
 * The caps stay in use while modesets are failing, because a retry gives a slow
 * sink more time. Stop after the last failure that is reported, so that clients
 * can fall back to TMDS on a link that really is dead.
 *
 * Returns true if the caps were restored, and false otherwise.
 */
NvBool nvHdmiFrlRestoreTrainedCaps(NVDpyEvoPtr pDpyEvo)
{
    const NVEdidRec *pEdid = &pDpyEvo->edid;
    const NvBool wasRestored = pDpyEvo->hdmi.frlCapsRestored;

    pDpyEvo->hdmi.frlCapsRestored = FALSE;

    if (pDpyEvo->hdmi.frlLinkFailures >= MAX_REPORTED_FRL_LINK_FAILURES) {
        pDpyEvo->hdmi.lastTrainedFrl.valid = FALSE;
    }

    /* The sink caps come from the EDID, so they only apply to the same EDID. */
    if (!pDpyEvo->hdmi.lastTrainedFrl.valid ||
        (pEdid->buffer == NULL) ||
        (pEdid->length != pDpyEvo->hdmi.lastTrainedFrl.edidLength) ||
        (nvkms_memcmp(pEdid->buffer, pDpyEvo->hdmi.lastTrainedFrl.edid,
                      pEdid->length) != 0)) {
        return FALSE;
    }

    pDpyEvo->hdmi.srcCaps = pDpyEvo->hdmi.lastTrainedFrl.srcCaps;
    pDpyEvo->hdmi.sinkCaps = pDpyEvo->hdmi.lastTrainedFrl.sinkCaps;
    pDpyEvo->hdmi.frlCapsRestored = TRUE;

    if (!wasRestored) {
        pDpyEvo->hdmi.frlRestoredAssessments = 0;
        nvEvoLogDisp(pDpyEvo->pDispEvo, EVO_LOG_WARN,
                     "HDMI FRL link assessment didn't reach the rate of the "
                     "last link training, keeping its caps.");
    }

    return TRUE;
}

/*
 * Call the HDMI library to "assess" the link.  This basically does link
 * training to see what the maximum lane configuration is.  We do this when the
 * monitor is connected after reading the EDID, so we can validate modes
 * against the link capabilities.
 *
 * If that fails, the caps of the last successful link training may be restored,
 * see nvHdmiFrlRestoreTrainedCaps().
 *
 * Returns true if the link was assessed to be capable of FRL or the caps were
 * restored, and false otherwise.
 */
NvBool nvHdmiFrlAssessLink(NVDpyEvoPtr pDpyEvo)
{
    NVDispEvoPtr pDispEvo = pDpyEvo->pDispEvo;
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NVHDMIPKT_RESULT ret;
    const NvU32 displayId = nvDpyIdToNvU32(pDpyEvo->pConnectorEvo->displayId);
    NvBool bIsDisplayActive = NV_FALSE;
    NvBool bPerformLinkTrainingToAssess = NV_TRUE;
    HDMI_FRL_DATA_RATE currFRLRate = HDMI_FRL_DATA_RATE_NONE;

    nvAssert(nvDpyIsHdmiEvo(pDpyEvo) && nvHdmiDpySupportsFrl(pDpyEvo));

    if (pDpyEvo->apiHead != NV_INVALID_HEAD) {
        const NvU32 head =
            nvGetPrimaryHwHead(pDispEvo, pDpyEvo->apiHead);
        const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
        const HDMI_FRL_CONFIG *pFrlConfig = &pHeadState->hdmiFrlConfig;

        bIsDisplayActive = NV_TRUE;
        if (pFrlConfig->frlRate == HDMI_FRL_DATA_RATE_NONE) {
            bPerformLinkTrainingToAssess = NV_FALSE;
        } else {
            bPerformLinkTrainingToAssess = NV_TRUE;
        }
        currFRLRate = pFrlConfig->frlRate;
    }

    /* HDMI dpys not dynamic dpy so its connector should have a dpyId. */
    nvAssert(displayId != 0);
    nvAssert(pDpyEvo->parsedEdid.valid);

    ret = NvHdmi_AssessLinkCapabilities2(pDevEvo->hdmiLib.handle,
                                         pDispEvo->displayOwner,
                                         displayId,
                                         &pDpyEvo->parsedEdid.info,
                                         bPerformLinkTrainingToAssess,
                                         bIsDisplayActive,
                                         currFRLRate,
                                         &pDpyEvo->hdmi.srcCaps,
                                         &pDpyEvo->hdmi.sinkCaps);
    if (ret != NVHDMIPKT_SUCCESS) {
        nvAssert(ret == NVHDMIPKT_SUCCESS);
        return nvHdmiFrlRestoreTrainedCaps(pDpyEvo);
    }

    if (pDpyEvo->hdmi.sinkCaps.linkMaxFRLRate == HDMI_FRL_DATA_RATE_NONE) {
        /* The library reports success when training failed at every rate. */
        return bPerformLinkTrainingToAssess ?
            nvHdmiFrlRestoreTrainedCaps(pDpyEvo) : FALSE;
    }

    /*
     * A sink that is waking up, e.g. on resume, may train at a lower rate only.
     * For a display that is off, that would replace the caps of the last link
     * training, and with them the modes that need the higher rate, until the
     * sink is hotplugged. Keep them instead: as restored caps, the display is
     * assessed again on the next probes while it is off, and the link training
     * of its next modeset decides.
     */
    if (bPerformLinkTrainingToAssess && !bIsDisplayActive &&
        pDpyEvo->hdmi.lastTrainedFrl.valid &&
        (pDpyEvo->hdmi.sinkCaps.linkMaxFRLRate <
         pDpyEvo->hdmi.lastTrainedFrl.sinkCaps.linkMaxFRLRate) &&
        nvHdmiFrlRestoreTrainedCaps(pDpyEvo)) {
        return TRUE;
    }

    pDpyEvo->hdmi.frlCapsRestored = FALSE;

    if (bPerformLinkTrainingToAssess) {
        SaveTrainedFrlCaps(pDpyEvo);
    }

    return TRUE;
}

/*
 * Determine if the given HDMI dpy supports FRL.
 *
 * Returns TRUE if the dpy supports FRL, or FALSE otherwise.
 */
NvBool nvHdmiDpySupportsFrl(const NVDpyEvoRec *pDpyEvo)
{
    const NVDevEvoRec *pDevEvo = pDpyEvo->pDispEvo->pDevEvo;

    /*
     * Can't use FRL if HDMI is not supported by the GPU and the monitor
     * connection.
     */
    if (!nvDpyIsHdmiEvo(pDpyEvo)) {
        return FALSE;
    }

    /* Can't use FRL if disabled by kernel module param. */
    if (nvkms_disable_hdmi_frl()) {
        return FALSE;
    }

    /* Can't use FRL if the display hardware doesn't support it. */
    if (!pDevEvo->hal->caps.supportsHDMIFRL) {
        return FALSE;
    }

    /*
     * Can't use FRL if the connector is not natively HDMI (e.g., if
     * using a passive DP-to-HDMI dongle, or if overrideMetadata/forceConnected
     * attempted to force HDMI FRL on a DP connector).
     */
    if (pDpyEvo->pConnectorEvo->type != NVKMS_CONNECTOR_TYPE_HDMI) {
        return FALSE;
    }

    /* Can't use FRL if the HDMI sink doesn't support it. */
    if (!pDpyEvo->parsedEdid.valid ||
        !pDpyEvo->parsedEdid.info.hdmiForumInfo.max_FRL_Rate) {
        return FALSE;
    }

    return TRUE;
}

static void DetectBuggyHDMITmdsSink(
    const NVDispEvoRec *pDispEvo,
    const NVT_EDID_INFO *pEdidInfo)
{
    NvU32 rldPclkKHz = 0;
    NvU32 i;

    if (pEdidInfo->hdmiLlcInfo.effective_tmds_clock != 0) {
        return;
    }

    if (pEdidInfo->ext861.valid.H14B_VSDB == 0) {
        return;
    }

    for (i = 0; i < NVT_EDID_MAX_LONG_DISPLAY_DESCRIPTOR; i++) {
        if (pEdidInfo->ldd[i].tag == NVT_EDID_DISPLAY_DESCRIPTOR_DRL) {
            rldPclkKHz =
                pEdidInfo->ldd[i].u.range_limit.max_pclk_MHz * 1000UL;
            break;
        }
    }

    if (rldPclkKHz > 165000UL) {
        nvEvoLogDisp(pDispEvo, EVO_LOG_WARN,
                     "RLD advertized maximum pixel clock %u KHz violates "
                     "maximum pixel clock constraint for HDMI",
                     rldPclkKHz);
    }
}

NvU32 nvHdmiTmdsGetPixelClockKHz(
    const NVDpyEvoRec *pDpyEvo,
    NvU32 maxPixelClockKHz)
{
    const NVDispEvoRec *pDispEvo = pDpyEvo->pDispEvo;
    const NVParsedEdidEvoRec *pParsedEdid = &pDpyEvo->parsedEdid;
    const NVT_EDID_INFO *pEdidInfo = &pParsedEdid->info;
    const NVT_HDMI_LLC_INFO *pHdmiLlcInfo = &pEdidInfo->hdmiLlcInfo;
    const NvU32 effective_tmds_clock_khz =
        pHdmiLlcInfo->effective_tmds_clock * 5000;

    /* If the EDID is not valid, there is not much to check. */
    if (!pParsedEdid->valid) {
        return maxPixelClockKHz;
    }

    DetectBuggyHDMITmdsSink(pDispEvo, pEdidInfo);

    if (pEdidInfo->ext861.valid.H20_HF_VSDB == 1 ||
        pEdidInfo->ext861.valid.SCDB) {

        return NV_MIN(maxPixelClockKHz,
                      NV_MAX(effective_tmds_clock_khz,
                             340000UL));
    }

    if (pEdidInfo->ext861.valid.H14B_VSDB == 1) {
        return NV_MIN(maxPixelClockKHz, 340000UL);
    }

    return maxPixelClockKHz;
}

static NvU32 GetMaxPossibleTmdsPixelClockKHz(
    const NVDpyEvoRec *pDpyEvo,
    const NVDpyAttributeColor *pDpyColor)
{
    ct_assert(NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_BPC_12 ==
              NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_BPC_MAX);

    nvAssert(nvDpyIsHdmiEvo(pDpyEvo));

    /*
     * HDMI requires 8+ BPC, enforced via nvDpyGetOutputColorFormatInfo() and
     * IsColorBpcSupported(), so just assert instead of handling < 8 BPC.
     */
    nvAssert(pDpyColor->bpc >= NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_BPC_8);

    /* For YCbCr422, return maximum pixel clock despite BPC. */
    if (pDpyColor->format == NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr422) {
        return pDpyEvo->maxSingleLinkPixelClockKHz;
    }

    if (pDpyColor->bpc == NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_BPC_12) {
        const NvU32 adjustedMaxPixelClock =
            (pDpyEvo->maxSingleLinkPixelClockKHz * 2ULL) / 3ULL;

        nvAssert(nvDpyIsHdmiDepth36Evo(pDpyEvo));

        return adjustedMaxPixelClock;
    }

    if (pDpyColor->bpc == NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_BPC_10) {
        const NvU32 hdmiTmds10BpcMaxPClkKHz =
            pDpyEvo->pDispEvo->pDevEvo->caps.hdmiTmds10BpcMaxPClkMHz * 1000UL;
        const NvU32 adjustedMaxPixelClock =
            (pDpyEvo->maxSingleLinkPixelClockKHz * 4ULL) / 5ULL;

        nvAssert(nvDpyIsHdmiDepth30Evo(pDpyEvo));

        if (hdmiTmds10BpcMaxPClkKHz > 0) {
            return NV_MIN(hdmiTmds10BpcMaxPClkKHz, adjustedMaxPixelClock);
        }

        return adjustedMaxPixelClock;
    }

    /* For 8 BPC, return maximum pixel clock. */
    nvAssert(pDpyColor->bpc == NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_BPC_8);
    return pDpyEvo->maxSingleLinkPixelClockKHz;
}

NvBool nvEvoHdmiTmdsMaxPixelClockCheck(
    const NVDpyEvoRec *pDpyEvo,
    const struct NvKmsModeValidationParams *pValidationParams,
    const NvBool colorFormatSpecified,
    const NvBool colorBpcSpecified,
    NVDpyAttributeColor *pDpyColor,
    NVHwModeTimingsEvoPtr pTimings,
    NVEvoInfoStringPtr pInfoString)
{
    const NvKmsDpyOutputColorFormatInfo colorFormatsInfo =
        nvDpyGetOutputColorFormatInfo(pDpyEvo);
    /* For YUV420 HW mode, divide pixel clock by 2. */
    const NvU64 pixelClock = (pTimings->yuv420Mode == NV_YUV420_MODE_HW) ?
        (pTimings->pixelClockHz / 2) : pTimings->pixelClockHz;

    if ((pValidationParams->overrides &
         NVKMS_MODE_VALIDATION_NO_MAX_PCLK_CHECK) != 0x0) {
        return TRUE;
    }

    NvU64 maxPossiblePixelClock =
        KHzToHz(GetMaxPossibleTmdsPixelClockKHz(pDpyEvo, pDpyColor));
    while (pixelClock > maxPossiblePixelClock) {
        if (nvIs3DVisionStereoEvo(pValidationParams->stereoMode) &&
                pDpyEvo->stereo3DVision.requiresModetimingPatching &&
                (pixelClock - maxPossiblePixelClock) < 5000) {
            nvAssert(!pTimings->hdmi3D);
            nvEvoLogInfoString(pInfoString,
                "PixelClock (" NV_FMT_DIV_1000_POINT_1 " MHz) is slightly higher than Display Device maximum (" NV_FMT_DIV_1000_POINT_1 " MHz), but is within tolerance for 3D Vision Stereo.",
                NV_VA_DIV_1000_POINT_1(HzToKHz(pixelClock)),
                 NV_VA_DIV_1000_POINT_1(HzToKHz(maxPossiblePixelClock)));
            break;
        }

        if (!nvDowngradeColorFormatAndBpc(pDpyEvo,
                                          &colorFormatsInfo,
                                          colorFormatSpecified,
                                          colorBpcSpecified,
                                          pDpyColor)) {
            const NvU32 hdmi3DPixelClock =
                pTimings->hdmi3D ? (pixelClock / 2) : pixelClock;
            nvEvoLogInfoString(pInfoString,
                "PixelClock (" NV_FMT_DIV_1000_POINT_1 " MHz%s) too high for Display Device (Max: " NV_FMT_DIV_1000_POINT_1 " MHz)",
                NV_VA_DIV_1000_POINT_1(HzToKHz(hdmi3DPixelClock)),
                pTimings->hdmi3D ?
                ", doubled for HDMI 3D" : "",
                NV_VA_DIV_1000_POINT_1(HzToKHz(maxPossiblePixelClock)));
            return FALSE;
        }

        maxPossiblePixelClock =
            KHzToHz(GetMaxPossibleTmdsPixelClockKHz(pDpyEvo, pDpyColor));

    }

    return TRUE;
}

NvBool nvHdmiIsTmdsPossible(const NVDpyEvoRec *pDpyEvo,
                            const NVHwModeTimingsEvo *pHwTimings,
                            const NVDpyAttributeColor *pDpyColor)
{
    /* For YUV420 HW mode, divide pixel clock by 2. */
    const NvU64 pixelClock = (pHwTimings->yuv420Mode == NV_YUV420_MODE_HW) ?
        (pHwTimings->pixelClockHz / 2) : pHwTimings->pixelClockHz;

    nvAssert((pHwTimings->yuv420Mode == NV_YUV420_MODE_NONE) ||
                (pDpyColor->format ==
                 NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr420));

    return pixelClock <= KHzToHz(GetMaxPossibleTmdsPixelClockKHz(pDpyEvo,
                                                                 pDpyColor));
}

static NvU64 GetHdmiFrlLinkRate(HDMI_FRL_DATA_RATE frlRate)
{
    const NvU64 giga = 1000000000ULL;
    NvU64 hdmiLinkRate = 0;
    switch(frlRate )
    {
        case HDMI_FRL_DATA_RATE_NONE:
            hdmiLinkRate = 0;
            break;
        case HDMI_FRL_DATA_RATE_3LANES_3GBPS:
            hdmiLinkRate =  3 * giga;
            break;
        case HDMI_FRL_DATA_RATE_3LANES_6GBPS:
        case HDMI_FRL_DATA_RATE_4LANES_6GBPS:
            hdmiLinkRate =  6 * giga;
            break;
        case HDMI_FRL_DATA_RATE_4LANES_8GBPS:
            hdmiLinkRate =  8 * giga;
            break;
        case HDMI_FRL_DATA_RATE_4LANES_10GBPS:
            hdmiLinkRate = 10 * giga;
            break;
        case HDMI_FRL_DATA_RATE_4LANES_12GBPS:
            hdmiLinkRate = 12 * giga;
            break;
        case HDMI_FRL_DATA_RATE_UNSPECIFIED:
            nvAssert(!"Unspecified FRL data rate");
            break;
    };

    return hdmiLinkRate;
}

NvBool nvHdmiFrlQueryConfigOneColorFormatAndBpc(
    const NVDpyEvoRec *pDpyEvo,
    const NvModeTimings *pModeTimings,
    const enum NvYuv420Mode yuv420Mode,
    const NVHwModeTimingsEvo *pHwTimings,
    const NVDpyAttributeColor *pDpyColor,
    const NvBool b2Heads1Or,
    const struct NvKmsModeValidationParams *pValidationParams,
    HDMI_FRL_CONFIG *pConfig,
    NVDscInfoEvoRec *pDscInfo)
{
    const NVDispEvoRec *pDispEvo = pDpyEvo->pDispEvo;
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    const enum NvKmsFrlRateForce forceMaxFrlType =
        GetForceMaxFrlRateType(pDpyEvo);
    HDMI_VIDEO_TRANSPORT_INFO videoTransportInfo = { };
    HDMI_QUERY_FRL_CLIENT_CONTROL clientControl = { };
    const NVT_TIMING *pNvtTiming;
    NVT_TIMING nvtTiming = { };
    NVHDMIPKT_RESULT ret;

    if (pHwTimings->protocol != NVKMS_PROTOCOL_SOR_HDMI_FRL) {
        nvkms_memset(pDscInfo, 0, sizeof(*pDscInfo));
        nvkms_memset(pConfig, 0, sizeof(*pConfig));
        return TRUE;
    }

    nvAssert(nvDpyIsHdmiEvo(pDpyEvo));
    nvAssert(nvHdmiIsFrlPossible(pDpyEvo));

    nvAssert(!nvHdmiIsTmdsPossible(pDpyEvo, pHwTimings, pDpyColor) ||
             nvGetPreferHdmiFrlMode(pDevEvo, pValidationParams));

    /* See if we can find an NVT_TIMING for this mode from the EDID. */
    pNvtTiming = nvFindEdidNVT_TIMING(pDpyEvo, pModeTimings,
                                      TRUE /* yuv420ModeSpecified */,
                                      yuv420Mode,
                                      NULL /* pYuv420ModeOut */,
                                      pValidationParams);

    if (pNvtTiming == NULL) {
        /*
         * No luck finding this mode in the EDID.
         *
         * Construct enough of an NVT_TIMING for the hdmi library, based on the
         * pHwTimings mode.
         *
         * The HDMI library's hdmiQueryFRLConfigC671 uses:
         * - pVidTransInfo->pTiming->pclk
         * - pVidTransInfo->pTiming->HTotal
         * - pVidTransInfo->pTiming->HVisible
         * - pVidTransInfo->pTiming->VVisible
         * - pVidTransInfo->pTiming->VTotal
         * - pVidTransInfo->pTiming->interlaced
         *
         * This is also used, although we don't have a CEA format so we just
         * set it to 0:
         * - NVT_GET_CEA_FORMAT(pVidTransInfo->pTiming->etc.status)
         */

        /* Convert from Hz to 10kHz/kHz; round up for the purposes of determining a
         * minimum FRL rate. */
        nvtTiming.pclk = (pHwTimings->pixelClockHz + 9999) / 10000;
        nvtTiming.pclk1khz = (pHwTimings->pixelClockHz + 999) / 1000;
        nvtTiming.HVisible = pHwTimings->rasterBlankStart.x -
                             pHwTimings->rasterBlankEnd.x;
        nvtTiming.HTotal = pHwTimings->rasterSize.x;
        nvtTiming.VVisible = pHwTimings->rasterBlankStart.y -
                             pHwTimings->rasterBlankEnd.y;
        nvtTiming.VTotal = pHwTimings->rasterSize.y;
        nvtTiming.interlaced = pModeTimings->interlaced;
        nvtTiming.etc.status = 0;

        pNvtTiming = &nvtTiming;
    }

    videoTransportInfo.pTiming = pNvtTiming;
    /*
     * pTimings->pixelDepth isn't assigned yet at this point in mode
     * validation, so we can't use that.
     * This matches the non-DP default assigned later in
     * nvConstructHwModeTimingsEvo().
     */
    switch(pDpyColor->bpc) {
        case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_BPC_12:
            videoTransportInfo.bpc = HDMI_BPC12;
            break;
        case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_BPC_10:
            videoTransportInfo.bpc = HDMI_BPC10;
            break;
        case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_BPC_8:
            videoTransportInfo.bpc = HDMI_BPC8;
            break;
        default:
            return FALSE;
    }

    switch (pDpyColor->format) {
        case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_RGB:
            videoTransportInfo.packing = HDMI_PIXEL_PACKING_RGB;
            break;
        case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr422:
            nvAssert(pDevEvo->hal->caps.supportsYCbCr422OverHDMIFRL);
            videoTransportInfo.packing = HDMI_PIXEL_PACKING_YCbCr422;
            break;
        case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr444:
            videoTransportInfo.packing = HDMI_PIXEL_PACKING_YCbCr444;
            break;
        case NV_KMS_DPY_ATTRIBUTE_CURRENT_COLOR_FORMAT_YCbCr420:
            switch (yuv420Mode) {
                case NV_YUV420_MODE_NONE:
                case NV_YUV420_MODE_SW:
                    /*
                     * Don't bother implementing this with FRL.
                     * HDMI FRL and HW YUV420 support were both added in nvdisplay 4.0
                     * hardware, so if the hardware supports FRL it should support
                     * YUV420_MODE_HW.
                     */
                    return FALSE;
                case NV_YUV420_MODE_HW:
                    videoTransportInfo.packing = HDMI_PIXEL_PACKING_YCbCr420;
                    break;
            }
            break;
    }

    videoTransportInfo.bDualHeadMode = b2Heads1Or;

    clientControl.option = HDMI_QUERY_FRL_HIGHEST_PIXEL_QUALITY;

    switch (pValidationParams->dscMode) {
        case NVKMS_DSC_MODE_FORCE_DISABLE:
            clientControl.forceDisableDSC = TRUE;
            break;
        case NVKMS_DSC_MODE_FORCE_ENABLE:
            clientControl.enableDSC = TRUE;
            break;
        case NVKMS_DSC_MODE_DEFAULT:
            clientControl.forceFRLRate = (forceMaxFrlType != NVKMS_FRL_RATE_FORCE_NONE);
            switch (forceMaxFrlType) {
                case NVKMS_FRL_RATE_FORCE_MAX:
                    clientControl.forceDisableDSC = TRUE;
                    clientControl.frlRate =
                        NV_MIN(pDpyEvo->hdmi.srcCaps.linkMaxFRLRate,
                               pDpyEvo->hdmi.sinkCaps.linkMaxFRLRate);
                    break;
                case NVKMS_FRL_RATE_FORCE_MAX_DSC:
                    clientControl.enableDSC = TRUE;
                    clientControl.frlRate =
                        NV_MIN(pDpyEvo->hdmi.srcCaps.linkMaxFRLRate,
                               pDpyEvo->hdmi.sinkCaps.linkMaxFRLRateDSC);
                    break;
                case NVKMS_FRL_RATE_FORCE_NONE:
                    break;
            }
            break;
    }

    /*
     * 2Heads1Or requires either YUV420 or DSC; if b2Heads1Or is enabled
     * but YUV420 is not, force DSC.
     */
    if (b2Heads1Or && (yuv420Mode != NV_YUV420_MODE_HW)) {
        if (clientControl.forceDisableDSC) {
            return FALSE;
        }
        clientControl.enableDSC = TRUE;
    }

    if (pValidationParams->dscOverrideBitsPerPixelX16 != 0) {
        clientControl.forceBppx16 = TRUE;
        clientControl.bitsPerPixelX16 =
            pValidationParams->dscOverrideBitsPerPixelX16;
    }

    ret = NvHdmi_QueryFRLConfig(pDevEvo->hdmiLib.handle,
                                &videoTransportInfo,
                                &clientControl,
                                &pDpyEvo->hdmi.srcCaps,
                                &pDpyEvo->hdmi.sinkCaps,
                                pConfig);

    if ((ret == NVHDMIPKT_SUCCESS) && b2Heads1Or) {
        /*
         * 2Heads1Or requires either YUV420 or DSC; pConfig->dscInfo.bEnableDSC
         * is assigned by NvHdmi_QueryFRLConfig().
         */
        nvAssert(pConfig->dscInfo.bEnableDSC ||
                    (yuv420Mode == NV_YUV420_MODE_HW));
    }

    if (ret == NVHDMIPKT_SUCCESS) {
        if (pDscInfo != NULL) {
            const NvU64 hdmiLinkRate = GetHdmiFrlLinkRate(pConfig->frlRate);

            nvAssert((hdmiLinkRate != 0) ||
                        (pConfig->frlRate == HDMI_FRL_DATA_RATE_NONE));

            nvkms_memset(pDscInfo, 0, sizeof(*pDscInfo));

            if ((pConfig->frlRate != HDMI_FRL_DATA_RATE_NONE) &&
                    pConfig->dscInfo.bEnableDSC &&
                    (hdmiLinkRate != 0)) {

                if (pValidationParams->dscMode ==
                        NVKMS_DSC_MODE_FORCE_DISABLE) {
                    ret = NVHDMIPKT_FAIL;
                    goto done;
                }

                pDscInfo->type = NV_DSC_INFO_EVO_TYPE_HDMI;
                pDscInfo->sliceCount = pConfig->dscInfo.sliceCount;
                /*
                 * XXX NvHdmi_QueryFRLConfig() might get updated in future, but
                 * today it does not return the possible DSC slice counts.
                 * NvHdmi_QueryFRLConfig() returns the slice count which it has
                 * been used to calculate DSC PPS, populate
                 * 'possibleSliceCountMask' using that slice count.
                 */
                pDscInfo->possibleSliceCountMask =
                    NVBIT(pDscInfo->sliceCount - 1);
                pDscInfo->hdmi.dscMode = b2Heads1Or ?
                    NV_DSC_EVO_MODE_DUAL : NV_DSC_EVO_MODE_SINGLE;
                pDscInfo->hdmi.bitsPerPixelX16 =
                    pConfig->dscInfo.bitsPerPixelX16;
                ct_assert(sizeof(pDscInfo->hdmi.pps) ==
                          sizeof(pConfig->dscInfo.pps));
                nvkms_memcpy(pDscInfo->hdmi.pps,
                             pConfig->dscInfo.pps,
                             sizeof(pDscInfo->hdmi.pps));
                pDscInfo->hdmi.dscHActiveBytes =
                    pConfig->dscInfo.dscHActiveBytes;
                pDscInfo->hdmi.dscHActiveTriBytes =
                    pConfig->dscInfo.dscHActiveTriBytes;
                pDscInfo->hdmi.dscHBlankTriBytes =
                    pConfig->dscInfo.dscHBlankTriBytes;
                pDscInfo->hdmi.dscTBlankToTTotalRatioX1k =
                    pConfig->dscInfo.dscTBlankToTTotalRatioX1k;
                {
                    /*
                     * hdmiLinkRate is per lane. FRL carries
                     * lanes * laneRate * 16/18 (16b/18b coding) bits/s,
                     * 24 bits per tri-byte.
                     */
                    const NvU64 frlLanes =
                        ((pConfig->frlRate == HDMI_FRL_DATA_RATE_3LANES_3GBPS) ||
                         (pConfig->frlRate == HDMI_FRL_DATA_RATE_3LANES_6GBPS)) ?
                            3 : 4;
                    const NvU64 triBytesPerSec =
                        ((NvU64)hdmiLinkRate * frlLanes * 16) / (18 * 24);

                    pDscInfo->hdmi.hblankMin = (NvU32)
                        NV_UNSIGNED_DIV_CEIL((pHwTimings->pixelClockHz *
                                              pConfig->dscInfo.dscHBlankTriBytes),
                                             triBytesPerSec);
                }
            } else {
                pDscInfo->type = NV_DSC_INFO_EVO_TYPE_DISABLED;
            }
        }
    }

done:
    return ret == NVHDMIPKT_SUCCESS;
}

void nvHdmiFrlClearConfig(NVDispEvoRec *pDispEvo, NvU32 activeRmId)
{
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;

    NVHDMIPKT_RESULT ret;
    ret = NvHdmi_ClearFRLConfig(pDevEvo->hdmiLib.handle,
                                pDispEvo->displayOwner, activeRmId);
    if (ret != NVHDMIPKT_SUCCESS) {
        nvAssert(ret == NVHDMIPKT_SUCCESS);
    }
}

/*
 * Refresh the cached value of SCDC offset 0x35 (Source Test Configuration
 * Request).
 */
void nvHdmiRefreshScdcSrcTestConfig(NVDpyEvoPtr pDpyEvo)
{
    const NVDispEvoRec *pDispEvo = pDpyEvo->pDispEvo;
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    const NVParsedEdidEvoRec *pParsedEdid = &pDpyEvo->parsedEdid;
    const NVT_HDMI_FORUM_INFO *pHdmiInfo = &pParsedEdid->info.hdmiForumInfo;
    NV0073_CTRL_SPECIFIC_GET_HDMI_SCDC_DATA_PARAMS scdcParams;
    NvU32 ret;

    pDpyEvo->hdmi.scdcSrcTestConfig = 0;

    if (!pParsedEdid->valid || !pHdmiInfo->scdc_present) {
        return;
    }

    nvkms_memset(&scdcParams, 0, sizeof(scdcParams));
    scdcParams.displayId =
        nvDpyIdToNvU32(pDpyEvo->pConnectorEvo->displayId);
    scdcParams.offset =
        NV0073_CTRL_CMD_SPECIFIC_GET_HDMI_SCDC_DATA_OFFSET_SOURCE_TEST_CONFIGURATION;

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_SPECIFIC_GET_HDMI_SCDC_DATA,
                         &scdcParams,
                         sizeof(scdcParams));

    if (ret != NVOS_STATUS_SUCCESS) {
        /*
        * There's no need to log the failure here as in majority of sinks this failure
        * does not matter, and when a monitor is faked, it can lead to log spamming
        * as physical SCDC registers aren't present there. This codepath only matters
        * for HDMI FRL CTS tests, debug instrumentation can be added here temporarily if needed.
        */
        return;
    }

    pDpyEvo->hdmi.scdcSrcTestConfig = scdcParams.data;
}

NvBool nvHdmiScdcWantsForceFrl(const NVDpyEvoRec *pDpyEvo)
{
    const NvU8 cfg = pDpyEvo->hdmi.scdcSrcTestConfig;
    const NvBool bFrlMax = !!(cfg & NVBIT(SRC_TEST_CONFIG_FRL_MAX_OFFSET));
    const NvBool bDscFrlMax =
        !!(cfg & NVBIT(SRC_TEST_CONFIG_DSC_FRL_MAX_OFFSET));
    return (bFrlMax != bDscFrlMax);
}

/*
 * Decide the FRL rate-force policy for the upcoming modeset.
 */
static enum NvKmsFrlRateForce GetForceMaxFrlRateType(
    const NVDpyEvoRec *pDpyEvo)
{
    const NvU8 cfg = pDpyEvo->hdmi.scdcSrcTestConfig;
    const NvBool bTestMaxFrlRate =
        !!(cfg & NVBIT(SRC_TEST_CONFIG_FRL_MAX_OFFSET));
    const NvBool bTestMaxDscFrlRate =
        !!(cfg & NVBIT(SRC_TEST_CONFIG_DSC_FRL_MAX_OFFSET));
    
    if (nvkms_force_frl_rate() != NVKMS_FRL_RATE_FORCE_NONE) {
        return nvkms_force_frl_rate();
    }

    if (bTestMaxFrlRate != bTestMaxDscFrlRate) {
        const enum NvKmsFrlRateForce force =
            bTestMaxFrlRate ? NVKMS_FRL_RATE_FORCE_MAX :
                              NVKMS_FRL_RATE_FORCE_MAX_DSC;
        return force;
    }
    return NVKMS_FRL_RATE_FORCE_NONE;
}

/*
 * Track failed FRL link training of a modeset. The display stays black after
 * a failure, and nothing else tells the clients: reassess the link and send
 * them a dpy event, which nvidia-drm turns into a BAD link-status so that the
 * compositor sets a mode again. Give up after a few failures in a row, so that
 * a link that keeps failing doesn't cause modesets forever.
 */
static void HandleFrlLinkTrainingResult(NVDispEvoPtr pDispEvo,
                                        const NVConnectorEvoRec *pConnectorEvo,
                                        NvBool trained)
{
    NVDpyEvoPtr pDpyEvo =
        nvGetDpyEvoFromDispEvo(pDispEvo, pConnectorEvo->displayId);

    if (pDpyEvo == NULL) {
        return;
    }

    if (trained) {
        pDpyEvo->hdmi.frlLinkFailures = 0;
        /* Training at the mode's rate confirms restored caps well enough. */
        pDpyEvo->hdmi.frlCapsRestored = FALSE;
        return;
    }

    if (pDpyEvo->hdmi.frlLinkFailures >= MAX_REPORTED_FRL_LINK_FAILURES) {
        return;
    }

    pDpyEvo->hdmi.frlLinkFailures++;
    pDpyEvo->hdmi.reassessFrlLinkCaps = TRUE;
    nvSendDpyEventEvo(pDpyEvo, NVKMS_EVENT_TYPE_DPY_CHANGED);
}

void nvHdmiFrlSetConfig(NVDispEvoRec *pDispEvo, NvU32 head)
{
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    NVDispHeadStateEvoRec *pHeadState =
        &pDispEvo->headState[head];
    HDMI_FRL_CONFIG *pFrlConfig = &pHeadState->hdmiFrlConfig;
    NVHDMIPKT_RESULT ret;
    NvU32 retries = 0;
    const NvU32 MAX_RETRIES = 5;
    NvBool trained;

    if (pFrlConfig->frlRate == HDMI_FRL_DATA_RATE_NONE) {
        return;
    }

    nvAssert(pHeadState->activeRmId != 0);

    do {
        /* Give the sink time to get ready for link training again. */
        if (retries != 0) {
            nvkms_usleep(200000);
        }

        ret = NvHdmi_SetFRLConfig(pDevEvo->hdmiLib.handle,
                                  pDispEvo->displayOwner,
                                  pHeadState->activeRmId,
                                  NV_FALSE /* bFakeLt */,
                                  pFrlConfig);
    } while (ret != NVHDMIPKT_SUCCESS && retries++ < MAX_RETRIES);

    trained = (ret == NVHDMIPKT_SUCCESS);

    if (ret != NVHDMIPKT_SUCCESS) {
        nvEvoLogDisp(pDispEvo, EVO_LOG_WARN,
                     "HDMI FRL link training failed.");

        /*
         * Link training failed even after retrying.  Since link training
         * happens after we've already committed to a modeset and failing is
         * not an option, try one last time with the 'bFakeLt' parameter
         * set, which should enable enough of the display hardware to
         * prevent hangs when we attempt to drive the OR with
         * PROTOCOL_HDMI_FRL.
         */
        ret = NvHdmi_SetFRLConfig(pDevEvo->hdmiLib.handle,
                                  pDispEvo->displayOwner,
                                  pHeadState->activeRmId,
                                  NV_TRUE /* bFakeLt */,
                                  pFrlConfig);

        if (ret != NVHDMIPKT_SUCCESS) {
            nvEvoLogDisp(pDispEvo, EVO_LOG_ERROR,
                         "HDMI FRL fallback link training failed.");
        }
    }

    if (retries != 0) {
        nvEvoLogDispDebug(pDispEvo, EVO_LOG_WARN,
                          "HDMI FRL link training retried %d times.",
                          retries);
    }

    HandleFrlLinkTrainingResult(pDispEvo, pHeadState->pConnectorEvo, trained);
}
