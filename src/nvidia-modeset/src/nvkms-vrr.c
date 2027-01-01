/*
 * SPDX-FileCopyrightText: Copyright (c) 2015-2020 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include "nvkms-dma.h"
#include "nvkms-evo.h"
#include "nvkms-hdmi.h"
#include "nvkms-rm.h"
#include "nvkms-rmapi.h"
#include "nvkms-vrr.h"
#include "dp/nvdp-connector-event-sink.h"
#include "nvkms-dpy.h"

#include <ctrl/ctrl0000/ctrl0000unix.h>


/*!
 * This file contains routines for handling Variable Refresh Rate (VRR) display
 * mode, also known as G-SYNC (not to be confused with the feature formerly
 * known as G-SYNC, which is now called Quadro Sync).
 *
 * VRR in NVKMS is handled in several phases:
 *
 *  1. During modeset, if NvKmsSetModeRequest::allowVrr is true and VRR-capable
 *     dpys are present, VRR is "enabled". This means that
 *
 *     a. VRR is disabled, if it was enabled before.
 *     b. The raster timings are adjusted by extending the back porch by 2
 *        lines. This signals to the monitor that it should enter G-SYNC mode.
 *     c. The mode is set.
 *     d. (EVO only) The RM VRR state machine is initialized, but left in
 *        "suspended" mode.
 *     e. Raster lock and frame lock are disabled.
 *
 *     pDevEvo->vrr.enabled indicates whether VRR was enabled successfully at
 *     modeset time.
 *
 *  2. At flip time, for each apiHead, if pHeadState[apiHead].flip.allowVrr is true,
 *     VRR is "activated".
 *
 *     a. Stall lock is enabled.
 *     b. (NVDisplay only) The RG is switched from continuous mode to one-shot
 *        mode.
 *     c. (EVO only) RM's VRR state machine is enabled.
 *     d. (EVO only) The NVKMS client is told to release a special frame ready
 *        semaphore which tells RM to unstall the head.
 *     e. (NVDisplay only) The window channel flip is submitted with
 *        NVC37E_UPDATE_RELEASE_ELV_TRUE to trigger an unstall when the frame is
 *        ready.
 *
 *     pApiHeadState->vrr.active indicates whether VRR was activated successfully 
 *     on a particular apiHead at flip time.
 *
 *  3. Also at flip time, for each apiHead, if pHeadState[apiHead].flip.allowVrr is 
 *     false, VRR is "deactivated".
 *
 *     a. Stall lock is disabled.
 *     b. (NVDisplay only) the RG is switched from one-shot mode to continuous
 *        mode.
 *     c. (EVO only) RM's VRR state machine is suspended.
 */

static void VrrLfcCancelOneDisp(NVDispEvoPtr pDispEvo);
static void ConfigVrrPstateSwitch(NVDispEvoPtr pDispEvo,
                                  NvBool vrrEnabled,
                                  NvBool vrrState,
                                  NvBool vrrDirty,
                                  NvU32 head);


/*!
 * Return TRUE dpy support G-SYNC.
 */
static NvBool DpyIsGsync(const NVDpyEvoRec *pDpyEvo)
{
    return nvIsGsyncDpyVrrType(pDpyEvo->vrr.type) ||
           nvIsGsyncV2DpyVrrType(pDpyEvo->vrr.type);
}

NvBool nvAnyActiveVrrHeads(const NVDevEvoRec *pDevEvo)
{
    NvU32 apiHead;
    NVDispEvoPtr pDispEvo;

    pDispEvo = pDevEvo->gpus[0].pDispEvo;

    for (apiHead = 0; apiHead < pDevEvo->numApiHeads; apiHead++) {
        if (!nvApiHeadIsActive(pDispEvo, apiHead)) {
            continue;
        }
        
        const NVDispApiHeadStateEvoRec *pApiHeadState =
            &pDispEvo->apiHeadState[apiHead];

        if (!pApiHeadState->vrr.active) {
            continue;
        }
        
        return NV_TRUE;
    }

    return NV_FALSE;
}

static NvBool DpyAllowsAdaptiveSync(
    const NVDpyEvoRec *pDpyEvo,
    const enum NvKmsAllowAdaptiveSync allowAdaptiveSync,
    const NvModeTimings *pTimings)
{
    /*
     * HDMI VRR and HDMI 3D both use the vendor specific infoframe in HW,
     * so disallow HDMI VRR when attempting to set an HDMI 3D mode.
     */

    if (pTimings->hdmi3D) {
        return FALSE;
    }

    return ((allowAdaptiveSync ==
             NVKMS_ALLOW_ADAPTIVE_SYNC_DEFAULTLISTED_ONLY) &&
            (pDpyEvo->vrr.type ==
             NVKMS_DPY_VRR_TYPE_ADAPTIVE_SYNC_DEFAULTLISTED)) ||
           ((allowAdaptiveSync == NVKMS_ALLOW_ADAPTIVE_SYNC_ALL) &&
            nvDpyIsAdaptiveSync(pDpyEvo));
}

NvBool nvDispSupportsVrr(const NVDispEvoRec *pDispEvo)
{
    // Don't allow VRR if a framelock device is present.
    // (In other words, don't allow G-SYNC with Quadro Sync).
    return !pDispEvo->pFrameLockEvo;
}

enum NvKmsDpyVRRType
nvGetAllowedDpyVrrType(const NVDpyEvoRec *pDpyEvo,
                       const NvModeTimings *pTimings,
                       enum NvKmsStereoMode stereoMode,
                       const NvBool allowGsync,
                       const enum NvKmsAllowAdaptiveSync allowAdaptiveSync)
{

    if (nvConnectorUsesDPLib(pDpyEvo->pConnectorEvo)) {
        if (((!nvDPLibDpyIsAdaptiveSyncSdpSupported(pDpyEvo)) ||
             (!nvkms_enhanced_pcon_support())) &&
            nvDPLibDpyUsesHDMIActivePcon(pDpyEvo)) {

            return NVKMS_DPY_VRR_TYPE_NONE;
        }
    }

    if (nvDpyIsHdmiEvo(pDpyEvo)) {
        /*
         * Do not allow HDMI VRR if refresh rate less than
         * 50Hz or Vactive < 720.
         */
        if ((pTimings->vVisible < 720) || (pTimings->RRx1k < 50000)) {
            return NVKMS_DPY_VRR_TYPE_NONE;
        }

        if (pDpyEvo->parsedEdid.valid &&
            ((pDpyEvo->parsedEdid.info.product_id == 0x7232) &&
             (pDpyEvo->parsedEdid.info.manuf_id == 0x2D4C))) {

            const NvU32 vVisible = pTimings->vVisible;
            const NvU32 hVisible = pTimings->hVisible;

            // Filter out non-16:9 modes
            if ((vVisible * 16) != (hVisible * 9)) {
                return NVKMS_DPY_VRR_TYPE_NONE;
            }
        }
    }

    /*
     * Mark these mode timings as indicating a VRR mode, even if the timings
     * don't need to be adjusted; this is used to distinguish between VRR and
     * non-VRR heads elsewhere.
     */

    if ((stereoMode == NVKMS_STEREO_DISABLED) &&
        ((allowGsync && DpyIsGsync(pDpyEvo)) ||
         DpyAllowsAdaptiveSync(pDpyEvo, allowAdaptiveSync, pTimings))) {
        return pDpyEvo->vrr.type;
    }

    return NVKMS_DPY_VRR_TYPE_NONE;
}

static NvBool GetEdidMinRefreshRate(
    const NVDpyEvoRec *pDpyEvo,
    const NVHwModeTimingsEvo *pTimings,
    NvU32 *pEdidMinRefreshRate)
{
    const NvU32 rrx10K = nvGetRefreshRatex10K(pTimings);
    const NVParsedEdidEvoRec *pParsedEdid = &pDpyEvo->parsedEdid;
    const NVT_DISPLAYID_2_0_INFO *pDisplayIdInfo = NULL;
    const NvU32 nominalRefreshRateHz = rrx10K / 10000; // XXX round?
    NVT_PROTOCOL sinkProtocol = NVT_PROTOCOL_UNKNOWN;
    NvU32 fmin;
    
    /*
    At this point, we have verified that we have a valid display, so
    nominalRefreshRateHz should be != 0. Assert so Coverity doesn't complain
    about potential divide by 0 later in the function.
    */
    nvAssert(nominalRefreshRateHz != 0);

    if (!pParsedEdid->valid) {
        return FALSE;
    }

    // XXX not sufficient; see what DD does in changelist 34157172
    if (nvDpyUsesDPLib(pDpyEvo)) {
        sinkProtocol = NVT_PROTOCOL_DP;
    } else if (nvDpyIsHdmiEvo(pDpyEvo)) {
        sinkProtocol = NVT_PROTOCOL_HDMI;
    }

    if (sinkProtocol == NVT_PROTOCOL_HDMI) {
        if (pDpyEvo->hdmi.useAmdFreeSync) {
            fmin = pParsedEdid->info.amdVsdbInfo.minRefreshRate;
        } else if (nvkms_hdmi_forum_vrr()) {
            fmin = pParsedEdid->info.hdmiForumInfo.vrr_min;
        } else {
            fmin = 0;
        }
    } else {
        fmin = NvTiming_GetVrrFmin(&pParsedEdid->info,
                                   pDisplayIdInfo,
                                   nominalRefreshRateHz,
                                   sinkProtocol);
    }
    *pEdidMinRefreshRate = fmin;

    if (fmin == 0) {
        if (pDpyEvo->internal && pDpyEvo->pDispEvo->vrr.hasPlatformCookie) {

            /*
             * An internal notebook VRR panel must have a non-zero fmin.  The
             * recommendation from hardware is to use a default of fmin =
             * rr/2.4.
             */
            *pEdidMinRefreshRate = ((NvU64) nominalRefreshRateHz * 10) / 24;
            *pEdidMinRefreshRate = NV_MAX(*pEdidMinRefreshRate, 1);
            return TRUE;
        }

        if (nvIsGsyncDpyVrrType(pDpyEvo->vrr.type)) {
            /* GSYNC can have fmin==0; i.e., the panel is self-refreshing. */
            return TRUE;
        }

        /* Otherwise, VRR is not possible. */
        return FALSE;
    }

    return TRUE;
}

/*
 * Highest refresh rate the EDID allows VRR at for an Adaptive-Sync display:
 * the DP range limits, or the HDMI 2.1 HF-VSDB VRRmax.  0 means no limit.
 */
static NvU32 GetEdidMaxRefreshRate(
    const NVDpyEvoRec *pDpyEvo,
    const NVHwModeTimingsEvo *pTimings)
{
    const NVParsedEdidEvoRec *pParsedEdid = &pDpyEvo->parsedEdid;
    NVT_PROTOCOL sinkProtocol;

    if (!pParsedEdid->valid) {
        return 0;
    }

    if (nvDpyUsesDPLib(pDpyEvo)) {
        sinkProtocol = NVT_PROTOCOL_DP;
    } else if (nvDpyIsHdmiEvo(pDpyEvo)) {
        sinkProtocol = NVT_PROTOCOL_HDMI;
    } else {
        return 0;
    }

    if (sinkProtocol == NVT_PROTOCOL_HDMI) {
        if (pDpyEvo->hdmi.useAmdFreeSync) {
            return pParsedEdid->info.amdVsdbInfo.maxRefreshRate;
        }
        if (nvkms_hdmi_forum_vrr()) {
            return pParsedEdid->info.hdmiForumInfo.vrr_max;
        }
        return 0;
    }

    return NvTiming_GetVrrFmax(&pParsedEdid->info,
                               NULL,
                               nvGetRefreshRatex10K(pTimings) / 10000,
                               sinkProtocol);
}

/*! Adjust mode timings as necessary for VRR. */
void nvAdjustHwModeTimingsForVrrEvo(const NVDpyEvoRec *pDpyEvo,
                                    const enum NvKmsRequestedVrrType vrrType,
                                    const NvU32 vrrOverrideMinRefreshRate,
                                    NVHwModeTimingsEvoPtr pTimings)
{
    NvU32 minRefreshRate;
    NvU32 edidMinRefreshRate;

    if (!GetEdidMinRefreshRate(pDpyEvo,
                               pTimings,
                               &edidMinRefreshRate)) {
        return;
    }

    // Allow overriding the EDID min refresh rate on Adaptive-Sync
    // displays.
    if (nvIsAdaptiveSyncDpyVrrType(pDpyEvo->vrr.type) && vrrOverrideMinRefreshRate) {
        NvU32 minMinRefreshRate, maxMinRefreshRate;
        NvU32 clampedMinRefreshRate;

        nvGetDpyMinRefreshRateValidValues(pTimings,
                                          pDpyEvo->vrr.type,
                                          edidMinRefreshRate,
                                          &minMinRefreshRate,
                                          &maxMinRefreshRate);

        clampedMinRefreshRate =
            NV_MAX(vrrOverrideMinRefreshRate, minMinRefreshRate);

        clampedMinRefreshRate =
            NV_MIN(clampedMinRefreshRate, maxMinRefreshRate);

        minRefreshRate = clampedMinRefreshRate;
    } else {
        minRefreshRate = edidMinRefreshRate;
    }

    pTimings->vrr.minRefreshRate = minRefreshRate;

    // Disallow VRR if the refresh rate is less than 110% of the VRR minimum
    // refresh rate.
    if (nvGetRefreshRatex10K(pTimings) < ((NvU64) 11000 * minRefreshRate)) {
        return;
    }

    /*
     * Disallow VRR on Adaptive-Sync displays if the refresh rate is above the
     * EDID's VRR maximum (DP range limits, HDMI 2.1 VRRmax).  Round like
     * drm_mode_vrefresh(), so a 240.002 Hz mode passes a 240 Hz limit.
     */
    if ((pDpyEvo->vrr.type == NVKMS_DPY_VRR_TYPE_ADAPTIVE_SYNC_DEFAULTLISTED) ||
        (pDpyEvo->vrr.type == NVKMS_DPY_VRR_TYPE_ADAPTIVE_SYNC_NON_DEFAULTLISTED)) {
        const NvU32 maxRefreshRate = GetEdidMaxRefreshRate(pDpyEvo, pTimings);

        if ((maxRefreshRate != 0) &&
            (((nvGetRefreshRatex10K(pTimings) + 5000) / 10000) > maxRefreshRate)) {
            return;
        }
    }

    /*
     * On G-SYNC panels, the back porch extension is used to indicate to
     * the monitor that VRR is enabled.  It is not necessary on
     * Adaptive-Sync displays.
     */
    if (nvIsGsyncDpyVrrType(pDpyEvo->vrr.type)) {
        pTimings->rasterSize.y += 2;
        pTimings->rasterBlankEnd.y += 2;
        pTimings->rasterBlankStart.y += 2;
    }

    switch (vrrType) {
        case NVKMS_REQUESTED_VRR_TYPE_GAMING:
            pTimings->vrr.type = NVKMS_VRR_TYPE_GAMING;
            break;
        case NVKMS_REQUESTED_VRR_TYPE_MEDIA:
            pTimings->vrr.type = NVKMS_VRR_TYPE_MEDIA;
    }
}

static void TellRMAboutVrrHead(NVDispEvoPtr pDispEvo,
                               NVDispHeadStateEvoRec *pHeadState,
                               NvBool vrrPossible)
{
    if (pHeadState->activeRmId != 0) {
        NV0073_CTRL_SYSTEM_VRR_DISPLAY_INFO_PARAMS params = { };
        NvU32 ret;

        params.displayId = pHeadState->activeRmId;
        params.bAddition = vrrPossible;

        ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                             pDispEvo->pDevEvo->displayCommonHandle,
                             NV0073_CTRL_CMD_SYSTEM_VRR_DISPLAY_INFO,
                             &params, sizeof(params));
        if (ret != NVOS_STATUS_SUCCESS) {
            nvEvoLogDispDebug(pDispEvo, EVO_LOG_WARN,
                "NV0073_CTRL_CMD_SYSTEM_VRR_DISPLAY_INFO failed");
        }
    }
}

static void SetVrrActive(NVDispEvoRec *pDispEvo,
                         struct NvKmsFlipWorkArea *pWorkArea,
                         const NvU32 applyAllowVrrApiHeadMask,
                         const NvU32 vrrActiveApiHeadMask,
                         const NvU32 keepFixedRateApiHeadMask);

static void RmDisableVrr(NVDispEvoRec *pDispEvo)
{
    NvU32 head;
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;

    for (head = 0; head < pDevEvo->numHeads; head++) {
        ConfigVrrPstateSwitch(pDispEvo, FALSE /* vrrEnabled */,
                              FALSE /* vrrState */,
                              TRUE /* vrrDirty */,
                              head);
    }
}

/*!
 * Disable VRR on a disp before a modeset.
 *
 * \param[in]  keepFixedRateApiHeadMask  The api heads that the modeset
 *            leaves unchanged.  Merge mode heads among them stay in the
 *            fixed rate one-shot mode (see UseVrrFixedRateOneShot()) instead
 *            of being switched to continuous mode and back for a modeset
 *            that doesn't touch them.
 */
void nvDisableVrr(NVDispEvoRec *pDispEvo,
                  NvU32 keepFixedRateApiHeadMask,
                  NVEvoUpdateState *updateState)
{
    NvU32 apiHead, head;
    NVDispHeadStateEvoRec *pHeadState;
    NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    NVDpyEvoRec *pDpyEvo;

    VrrLfcCancelOneDisp(pDispEvo);

    for (head = 0; head < pDevEvo->numHeads; head++) {
        pHeadState = &pDispEvo->headState[head];

        TellRMAboutVrrHead(pDispEvo, pHeadState, FALSE);
    }

    if (!pDevEvo->vrr.enabled) {
        return;
    }

    // set vrr on all apiHeads to inactive
    const NvU32 fullApiHeadMask = ~0u;
    const NvU32 emptyApiHeadMask = 0;

    SetVrrActive(pDispEvo, NULL, fullApiHeadMask, emptyApiHeadMask,
                 keepFixedRateApiHeadMask);
    RmDisableVrr(pDispEvo);

    for (apiHead = 0; apiHead < pDevEvo->numApiHeads; apiHead++) {
        NVDispApiHeadStateEvoRec *pApiHeadState =
            &pDispEvo->apiHeadState[apiHead];
        NvBool vrrEnabled;

        if (!nvApiHeadIsActive(pDispEvo, apiHead)) {
            continue;
        }

        head = nvGetPrimaryHwHeadFromMask(pApiHeadState->hwHeadsMask);
        nvAssert(head != NV_INVALID_HEAD);

        pHeadState = &pDispEvo->headState[head];
        nvAssert(pHeadState->pConnectorEvo != NULL);

        vrrEnabled = (pHeadState->timings.vrr.type != NVKMS_VRR_TYPE_NONE);
        pDpyEvo = nvGetOneArbitraryDpyEvo(pApiHeadState->activeDpys, pDispEvo);

        /*
         * A new EDID may have changed vrr.type or useAmdFreeSync since VTEM
         * was enabled, and then nvHdmiSetVRR() below doesn't disable it.  Do
         * this before the SPD InfoFrame: pre-C8 GPUs send both through the
         * same generic packet.
         */
        if (!nvConnectorUsesDPLib(pHeadState->pConnectorEvo) &&
            pApiHeadState->infoFrame.empCtrl.EnableVRR &&
            (pDpyEvo->hdmi.useAmdFreeSync ||
             !nvIsAdaptiveSyncDpyVrrType(pDpyEvo->vrr.type))) {
            nvHdmiDisableVtem(pDispEvo, head, pApiHeadState, updateState);
        }

        if (vrrEnabled && nvIsAdaptiveSyncDpyVrrType(pDpyEvo->vrr.type)) {
            if (nvConnectorUsesDPLib(pHeadState->pConnectorEvo)) {
                nvDPLibSetAdaptiveSync(pDispEvo, head, FALSE);
                nvDpyUpdateAdaptiveSyncSdp(pDpyEvo, &pApiHeadState->timings, NV_FALSE);
            } else {
                nvHdmiSetVRR(pDispEvo, head, pDpyEvo, pApiHeadState,
                             FALSE, FALSE, updateState);
            }
        } else if (!nvConnectorUsesDPLib(pHeadState->pConnectorEvo) &&
                   pApiHeadState->infoFrame.flipState.spdInfoframeTransmitCtrl.curEnabled) {
            /*
             * ApplyNewEdid() resets vrr.type and useAmdFreeSync on a monitor
             * swap; explicitly disable any lingering FreeSync SPD packet so
             * the next display does not inherit it.
             */
            nvHdmiDisableAmdFreeSync(pDispEvo, head, pApiHeadState);
        }
    }

    pDevEvo->vrr.enabled = FALSE;
    nvAssert(!nvAnyActiveVrrHeads(pDevEvo));
}

static void RmEnableVrr(NVDispEvoRec *pDispEvo)
{
    NvU32 head;
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;

    for (head = 0; head < pDevEvo->numHeads; head++) {
        ConfigVrrPstateSwitch(pDispEvo, TRUE /* vrrEnabled */,
                              FALSE /* vrrState */,
                              TRUE/* vrrDirty */,
                              head);
    }
}

void nvGetDpyMinRefreshRateValidValues(
    const NVHwModeTimingsEvo *pTimings,
    const enum NvKmsDpyVRRType vrrType,
    const NvU32 edidMinRefreshRate,
    NvU32 *minMinRefreshRate,
    NvU32 *maxMinRefreshRate)
{
    if (nvIsAdaptiveSyncDpyVrrType(vrrType)) {
        /*
         * Adaptive-Sync monitors must always define a nonzero minimum refresh
         * rate in the EDID, and a modeset may override this within a range
         * of NVKMS_VRR_MIN_REFRESH_RATE_MAX_VARIANCE, as long as the minimum
         * is not below 1hz and the maximum does not exceed the current
         * refresh rate.
         */
        NvU32 maxRefreshRate = (NvU32)
            (pTimings->pixelClockHz / ((NvU64) pTimings->rasterSize.y * pTimings->rasterSize.x));

        if (edidMinRefreshRate <= NVKMS_VRR_MIN_REFRESH_RATE_MAX_VARIANCE) {
            *minMinRefreshRate = 1;
        } else {
            *minMinRefreshRate = edidMinRefreshRate -
                NVKMS_VRR_MIN_REFRESH_RATE_MAX_VARIANCE;
        }

        *maxMinRefreshRate = NV_MIN(maxRefreshRate,
            edidMinRefreshRate + NVKMS_VRR_MIN_REFRESH_RATE_MAX_VARIANCE);
    } else {
        /*
         * Non-Adaptive-Sync panels may not override the EDID-provided minimum
         * refresh rate, which will be 1hz for most G-SYNC panels or 0hz for
         * true self-refresh panels.
         */
        *minMinRefreshRate = *maxMinRefreshRate = edidMinRefreshRate;
    }
}

/*!
 * Modify the VRR state to enable (but not activate) VRR at modeset time.
 *
 * This prepares Adaptive-Sync VRR displays for VRR (through a DP MSA override or
 * HDMI VRR-VTEM) and sets up the RM
 * VRR state machine (for pre-nvdisplay) but does not actually start VRR
 * flipping until nvSetVrrActive() is called at flip time.
 *
 * \param[in]  pDevEvo            The device that is enabling VRR.
 */
void nvEnableVrr(NVDispEvoRec *pDispEvo, NVEvoUpdateState *updateState)
{
    NvU32 apiHead, head;
    NVDispHeadStateEvoRec *pHeadState;
    NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    NVDpyEvoRec *pDpyEvo;
    NvBool anyEnabledVrrHeads = FALSE;

    nvAssert(!pDevEvo->vrr.enabled);

    for (apiHead = 0; apiHead < pDevEvo->numApiHeads; apiHead++) {
        NVDispApiHeadStateEvoRec *pApiHeadState =
            &pDispEvo->apiHeadState[apiHead];
        NvBool vrrEnabled;

        if (!nvApiHeadIsActive(pDispEvo, apiHead)) {
            continue;
        }

        head = nvGetPrimaryHwHeadFromMask(pApiHeadState->hwHeadsMask);
        nvAssert(head != NV_INVALID_HEAD);

        pHeadState = &pDispEvo->headState[head];
        nvAssert(pHeadState->pConnectorEvo != NULL);

        vrrEnabled = (pHeadState->timings.vrr.type != NVKMS_VRR_TYPE_NONE);
        pDpyEvo = nvGetOneArbitraryDpyEvo(pApiHeadState->activeDpys, pDispEvo);

        anyEnabledVrrHeads = anyEnabledVrrHeads || vrrEnabled;

        if (vrrEnabled && nvIsAdaptiveSyncDpyVrrType(pDpyEvo->vrr.type)) {
            if (nvConnectorUsesDPLib(pHeadState->pConnectorEvo)) {
                if (nvDPLibDpyIsAdaptiveSyncSdpSupported(pDpyEvo)) {
                    nvDpyUpdateAdaptiveSyncSdp(pDpyEvo, &pApiHeadState->timings, NV_TRUE);
                }
                nvDPLibSetAdaptiveSync(pDispEvo, head, TRUE);
            } else {
                nvHdmiSetVRR(pDispEvo, head, pDpyEvo, pApiHeadState,
                             TRUE, FALSE, updateState);
            }
        }

        // To allow VRR-based mclk switching, RM needs to know which heads
        // are driving VRR displays capable of extending vblank.  This
        // includes all G-SYNC displays (regardless of whether the modeset
        // indicates that G-SYNC is allowed) but only Adaptive-Sync
        // displays which put the display into Adaptive-Sync mode by calling
        // nvDPLibSetAdaptiveSync above.
        TellRMAboutVrrHead(pDispEvo,
                           pHeadState,
                           (pDpyEvo->vrr.type != NVKMS_DPY_VRR_TYPE_NONE));
    }

    if (!anyEnabledVrrHeads) {
        return;
    }

    RmEnableVrr(pDispEvo);
    pDevEvo->vrr.enabled = TRUE;
}

static void ClearElvBlock(NVDispEvoPtr pDispEvo, NvU32 head)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    NV0073_CTRL_SYSTEM_CLEAR_ELV_BLOCK_PARAMS params = { };

    params.displayId = pHeadState->activeRmId;

    if (nvRmApiControl(nvEvoGlobal.clientHandle,
                       pDispEvo->pDevEvo->displayCommonHandle,
                       NV0073_CTRL_CMD_SYSTEM_CLEAR_ELV_BLOCK,
                       &params, sizeof(params))
            != NVOS_STATUS_SUCCESS) {
        nvAssert(!"CLEAR_ELV_BLOCK failed");
    }
}

static void ConfigVrrPstateSwitch(NVDispEvoPtr pDispEvo, NvBool vrrEnabled,
                                  NvBool vrrState, NvBool vrrDirty, NvU32 head)
{
    NV0073_CTRL_SYSTEM_CONFIG_VRR_PSTATE_SWITCH_PARAMS params = { };
    NvU32 ret;
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];
    const NVHwModeTimingsEvo *pTimings = &pHeadState->timings;

    if (nvkms_disable_vrr_memclk_switch() ||
        (pTimings->vrr.type == NVKMS_VRR_TYPE_NONE)) {
        return;
    }

    /*
     * An inactive head should always have pTimings->vrr.type ==
     * NVKMS_DPY_VRR_TYPE_NONE and therefore return early above.
     */
    nvAssert(nvHeadIsActive(pDispEvo, head));

    params.displayId = pHeadState->activeRmId;
    params.bVrrEnabled = vrrEnabled;
    params.bVrrState = vrrState;
    params.bVrrDirty = vrrDirty;

    if (params.bVrrDirty) {
        NvU64 frameTimeUs = axb_div_c_64(pTimings->rasterSize.y * 1000000ULL,
                                         pTimings->rasterSize.x, pTimings->pixelClockHz);
        NvU64 timePerLineNs = (frameTimeUs * 1000ULL) / pTimings->rasterSize.y;

        /*
         * XXX TODO: maxFrameTimeUs should be (maxRasterSize / (timePerLineNs / 1000))
         * if minRefreshRate = 0.
         */ 
        NvU64 maxFrameTimeUs = (pTimings->vrr.minRefreshRate) ?
                                   (1000000ULL / pTimings->vrr.minRefreshRate) : 0;
        NvU64 maxVblankExtTimeNs = (maxFrameTimeUs - frameTimeUs) * 1000ULL;

        params.maxVblankExtension = maxVblankExtTimeNs / timePerLineNs;
    }

    ret = nvRmApiControl(nvEvoGlobal.clientHandle,
                         pDispEvo->pDevEvo->displayCommonHandle,
                         NV0073_CTRL_CMD_SYSTEM_CONFIG_VRR_PSTATE_SWITCH,
                         &params, sizeof(params));
    if (ret != NVOS_STATUS_SUCCESS) {
        nvEvoLogDispDebug(pDispEvo, EVO_LOG_WARN,
            "NV0073_CTRL_CMD_SYSTEM_CONFIG_VRR_PSTATE_SWITCH failed");
    }
}

/*
 * Merge mode (2Heads1OR) with Gaming VRR: the secondary head follows the
 * primary head through the stall lock pin (see
 * nvEvoEnableMergeModePreModeset()).  Switching both heads between
 * continuous mode and stall lock can break the raster lock between them,
 * in either direction, and some sinks then blank for seconds.  So such
 * heads are kept in stall lock for as long as the mode is up: while VRR
 * is not active, the min refresh interval is set to the raster period, so
 * each frame is released at the native frame period, which gives a fixed
 * refresh rate.  Toggling VRR then only changes the min refresh interval.
 *
 * Round the period down: a timeout longer than the raster would stretch
 * every frame past the native refresh rate.  A period of 0 would program
 * _MIN_REFRESH_DISABLE and leave the head stalled, so don't use the fixed
 * rate one-shot mode then.
 */
static NvU32 VrrRasterPeriodUs(const NVHwModeTimingsEvo *pTimings)
{
    if (pTimings->pixelClockHz == 0) {
        return 0;
    }

    return (NvU32)(((NvU64)pTimings->rasterSize.y *
                    pTimings->rasterSize.x * 1000000ULL) /
                   pTimings->pixelClockHz);
}

/*
 * Only heads that finished the merge mode setup: if
 * nvEvoEnableMergeModePostModeset() timed out waiting for the raster lock,
 * the heads stay in NV_EVO_MERGE_MODE_SETUP, and stall locking the
 * secondary head to a pin whose lock never formed could leave it stalled.
 */
static NvBool UseVrrFixedRateOneShot(const NVDispEvoRec *pDispEvo,
                                     NvU32 head)
{
    const NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];

    return nvHeadIsActive(pDispEvo, head) &&
           (pHeadState->timings.vrr.type == NVKMS_VRR_TYPE_GAMING) &&
           ((pHeadState->mergeMode == NV_EVO_MERGE_MODE_PRIMARY) ||
            (pHeadState->mergeMode == NV_EVO_MERGE_MODE_SECONDARY)) &&
           (VrrRasterPeriodUs(&pHeadState->timings) != 0);
}

static void SetVrrFixedRateOneShot(NVDispEvoPtr pDispEvo, NvU32 head,
                                   NVEvoUpdateState *pUpdateState)
{
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];

    pDevEvo->hal->SetStallLock(pDispEvo, head, NV_TRUE, pUpdateState);
    pDevEvo->hal->SetDisplayRate(pDispEvo, head, NV_TRUE, pUpdateState,
                                 VrrRasterPeriodUs(&pHeadState->timings));
    pHeadState->vrr.fixedRateOneShot = NV_TRUE;
}

static NvBool AnyVrrFixedRateOneShotHeads(const NVDispEvoRec *pDispEvo,
                                          NvU32 apiHeadMask)
{
    NvU32 apiHead, head;

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        if (!(apiHeadMask & (1 << apiHead))) {
            continue;
        }
        FOR_EACH_EVO_HW_HEAD_IN_MASK(pDispEvo->apiHeadState[apiHead].hwHeadsMask, head) {
            if (pDispEvo->headState[head].vrr.fixedRateOneShot) {
                return NV_TRUE;
            }
        }
    }

    return NV_FALSE;
}

/*!
 * Put merge mode heads with Gaming VRR into the fixed rate one-shot mode
 * (see UseVrrFixedRateOneShot()).
 *
 * Call this after the post-modeset update that finishes the merge mode
 * setup (nvEvoEnableMergeModePostModeset()) has been kicked off.  This is
 * the only switch from continuous mode to stall lock for such heads while
 * the mode is up; later VRR toggles only change the min refresh interval.
 */
void nvEnterVrrFixedRateOneShot(NVDispEvoRec *pDispEvo)
{
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NVEvoUpdateState updateState = { };
    NvU32 headMask = 0;
    NvU32 head;

    if (!pDevEvo->vrr.enabled) {
        // nvEnableVrr() enables VRR whenever a kept head has Gaming VRR.
        nvAssert(!AnyVrrFixedRateOneShotHeads(pDispEvo, ~0u));
        return;
    }

    /*
     * Heads the modeset left unchanged are still in the fixed rate mode
     * (see nvDisableVrr()); only enter it on the others.
     */
    for (head = 0; head < pDevEvo->numHeads; head++) {
        if (UseVrrFixedRateOneShot(pDispEvo, head) &&
            !pDispEvo->headState[head].vrr.fixedRateOneShot) {
            headMask |= NVBIT(head);
        }
    }

    if (headMask == 0) {
        return;
    }

    // VRR is never active right after a modeset.
    nvAssert(!nvAnyActiveVrrHeads(pDevEvo));

    // Wait for the merge mode setup update to complete.
    nvRMSyncEvoChannel(pDevEvo, pDevEvo->core, __LINE__);

    FOR_EACH_EVO_HW_HEAD_IN_MASK(headMask, head) {
        nvEvoArmLightweightSupervisor(pDispEvo, head, NV_FALSE, TRUE);
        SetVrrFixedRateOneShot(pDispEvo, head, &updateState);
    }

    nvEvoUpdateAndKickOff(pDispEvo, TRUE, &updateState,
                          TRUE /* releaseElv */);

    FOR_EACH_EVO_HW_HEAD_IN_MASK(headMask, head) {
        nvEvoArmLightweightSupervisor(pDispEvo, head, NV_FALSE, FALSE);
    }
}

static void SetVrrHwStateOneDisp(NVDispEvoPtr pDispEvo,
                                 const struct NvKmsFlipWorkArea *pWorkArea,
                                 NvU32 applyAllowVrrApiHeadMask,
                                 NvU32 enableApiHeadMask,
                                 NvU32 keepFixedRateApiHeadMask)
{
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvBool enableVrrOnHead[NVKMS_MAX_HEADS_PER_DISP];
    NVEvoUpdateState updateState = { };
    NvU32 apiHead, head;

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        if (!(applyAllowVrrApiHeadMask & (1 << apiHead))) {
            continue;
        }
        NvBool enable = enableApiHeadMask & (1 << apiHead);
        if (!enable) {
            continue;
        }
        FOR_EACH_EVO_HW_HEAD_IN_MASK(pDispEvo->apiHeadState[apiHead].hwHeadsMask, head) {
            // ignores inactive heads
            ConfigVrrPstateSwitch(pDispEvo, TRUE /* vrrEnabled */,
                                    TRUE /* vrrState */,
                                    FALSE/* vrrDirty */,
                                    head);
        }
    }

    // Make sure any pending updates that we didn't wait for previously have
    // completed.
    nvRMSyncEvoChannel(pDevEvo, pDevEvo->core, __LINE__);

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        if (!(applyAllowVrrApiHeadMask & (1 << apiHead))) {
            continue;
        }
        
        NvBool enable = enableApiHeadMask & (1 << apiHead);

        FOR_EACH_EVO_HW_HEAD_IN_MASK(pDispEvo->apiHeadState[apiHead].hwHeadsMask, head) {
            NVDispHeadStateEvoRec *pHeadState = &pDispEvo->headState[head];

            enableVrrOnHead[head] = ((pHeadState->timings.vrr.type !=
                                        NVKMS_VRR_TYPE_NONE) && enable);

            if (pHeadState->timings.vrr.type == NVKMS_VRR_TYPE_GAMING) {
                const NvU32 timeout = (pHeadState->timings.vrr.minRefreshRate) ?
                                          (1000000ULL / pHeadState->timings.vrr.minRefreshRate) : 0;

                // LFC's interval is replaced below.
                pDispEvo->vrr.lfc[apiHead].hwIntervalUs = 0;
                /*
                 * Merge mode: when VRR is toggled off at flip time, go
                 * back to the fixed rate one-shot mode instead of
                 * continuous mode (see UseVrrFixedRateOneShot()).
                 *
                 * nvDisableVrr() passes pWorkArea == NULL before every
                 * modeset; nothing outside this file reprograms stall lock
                 * or the display rate, so it must really disable them on
                 * heads the modeset changes.  nvEnterVrrFixedRateOneShot()
                 * re-enters the fixed rate mode after the modeset.  Heads
                 * the modeset leaves unchanged (keepFixedRateApiHeadMask)
                 * stay in the fixed rate mode, so the modeset doesn't
                 * switch them to continuous mode and back.
                 */
                if (!enableVrrOnHead[head] &&
                    ((pWorkArea != NULL) ||
                     (keepFixedRateApiHeadMask & (1 << apiHead))) &&
                    UseVrrFixedRateOneShot(pDispEvo, head)) {
                    nvEvoArmLightweightSupervisor(pDispEvo, head,
                                                  NV_FALSE, TRUE);
                    ClearElvBlock(pDispEvo, head);
                    SetVrrFixedRateOneShot(pDispEvo, head, &updateState);
                } else {
                    // ignores inactive heads
                    nvEvoArmLightweightSupervisor(pDispEvo, head,
                                                enableVrrOnHead[head], TRUE);
                    if (!enableVrrOnHead[head]) {
                        ClearElvBlock(pDispEvo, head);
                    }
                    pDevEvo->hal->SetStallLock(pDispEvo, head,
                                            enableVrrOnHead[head],
                                            &updateState);
                    pDevEvo->hal->SetDisplayRate(pDispEvo, head,
                                            enableVrrOnHead[head],
                                            &updateState,
                                            timeout);
                    pHeadState->vrr.fixedRateOneShot = NV_FALSE;
                }
            } else if (pHeadState->timings.vrr.type == NVKMS_VRR_TYPE_MEDIA) {
                NvU64 targetVTotal = pHeadState->timings.rasterSize.y;
                NvU16 targetFraction = 0;

                if (enableVrrOnHead[head] && (pWorkArea != NULL)) {
                    targetVTotal = pWorkArea->sd[0].head[head].newState.vrr.targetVTotal;
                    targetFraction = pWorkArea->sd[0].head[head].newState.vrr.targetFraction;
                }

                pHeadState->vrr.targetVTotal = targetVTotal;
                pHeadState->vrr.targetFraction = targetFraction;

                nvAssert(pDevEvo->hal->SetVTotalAndFraction != NULL);

                pDevEvo->hal->SetVTotalAndFraction(pDevEvo, head, &pHeadState->timings,
                                                   targetVTotal, targetFraction, &updateState);
            }

            if ((pWorkArea != NULL) &&
                (pHeadState->timings.vrr.type != NVKMS_VRR_TYPE_NONE) &&
                !nvConnectorUsesDPLib(pHeadState->pConnectorEvo) &&
                (head == nvGetPrimaryHwHeadFromMask(pDispEvo->apiHeadState[apiHead].hwHeadsMask))) {
                NVDispApiHeadStateEvoRec *pApiHeadState = &pDispEvo->apiHeadState[apiHead];
                const NVDpyEvoRec *pDpyEvo =
                    nvGetOneArbitraryDpyEvo(pApiHeadState->activeDpys, pDispEvo);

                if ((pDpyEvo != NULL) &&
                    pDpyEvo->hdmi.useAmdFreeSync &&
                    (pApiHeadState->vrr.active != enableVrrOnHead[head])) {
                    nvHdmiSetVRR(pDispEvo, head, pDpyEvo, pApiHeadState,
                                 TRUE, enableVrrOnHead[head], &updateState);
                }
            }
        }
    }

    nvEvoUpdateAndKickOff(pDispEvo, TRUE, &updateState,
                          TRUE /* releaseElv */);

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        if (!(applyAllowVrrApiHeadMask & (1 << apiHead))) {
            continue;
        }
        FOR_EACH_EVO_HW_HEAD_IN_MASK(pDispEvo->apiHeadState[apiHead].hwHeadsMask, head) {
            nvEvoArmLightweightSupervisor(pDispEvo, head,
                                          enableVrrOnHead[head], FALSE);
        }
    }

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        if (!(applyAllowVrrApiHeadMask & (1 << apiHead))) {
            continue;
        }
        NvBool enable = enableApiHeadMask & (1 << apiHead);
        if (enable) {
            continue;
        }
        FOR_EACH_EVO_HW_HEAD_IN_MASK(pDispEvo->apiHeadState[apiHead].hwHeadsMask, head) {
            ConfigVrrPstateSwitch(pDispEvo, TRUE /* vrrEnabled */,
                                    FALSE /* vrrState */,
                                    FALSE/* vrrDirty */,
                                    head);
        }
    }
}

static NvBool IsMediaVrrStateChanged(
    const struct NvKmsFlipWorkArea *pWorkArea,
    NvU32 head)
{
    if (pWorkArea == NULL) {
        return FALSE;
    }

    if ((pWorkArea->sd[0].head[head].newState.vrr.targetVTotal !=
         pWorkArea->sd[0].head[head].oldState.vrr.targetVTotal)) {
        return TRUE;
    }

    if ((pWorkArea->sd[0].head[head].newState.vrr.targetFraction !=
         pWorkArea->sd[0].head[head].oldState.vrr.targetFraction)) {
        return TRUE;
    }

    return FALSE;
}

static void SetVrrActive(NVDispEvoRec *pDispEvo,
                         struct NvKmsFlipWorkArea *pWorkArea,
                         const NvU32 applyAllowVrrApiHeadMask,
                         const NvU32 vrrActiveApiHeadMask,
                         const NvU32 keepFixedRateApiHeadMask)
{
    NvU32 apiHead;
    NvU32 currVrrActiveApiHeadMask = 0;
    NvBool isUpdate;
    NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    const NvU32 sd = pDispEvo->displayOwner;

    isUpdate = NV_FALSE;

    if (!pDevEvo->vrr.enabled) {
        return;
    }

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        if (pDispEvo->apiHeadState[apiHead].vrr.active) {
            currVrrActiveApiHeadMask |= (1 << apiHead);
        }
    }

    // check if we are asking to update the existing activeMasks
    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        NvU32 head =
            nvGetPrimaryHwHeadFromMask(pDispEvo->apiHeadState[apiHead].hwHeadsMask);

        if (!(applyAllowVrrApiHeadMask & (1 << apiHead))) {
            continue;
        }
        if ((vrrActiveApiHeadMask & (1 << apiHead)) !=
            (currVrrActiveApiHeadMask & (1 << apiHead))) {
            isUpdate = NV_TRUE;
            break;
        }

        if ((pDispEvo->apiHeadState[apiHead].timings.vrr.type == NVKMS_VRR_TYPE_MEDIA) &&
            (vrrActiveApiHeadMask & (1 << apiHead)) &&
            IsMediaVrrStateChanged(pWorkArea, head)) {

            isUpdate = NV_TRUE;
            break;
        }
    }

    /*
     * Before a modeset (pWorkArea == NULL, from nvDisableVrr()), heads in
     * the fixed rate one-shot mode that the modeset changes must leave
     * stall lock even though their VRR active state does not change.
     */
    if (!isUpdate && (pWorkArea == NULL)) {
        isUpdate = AnyVrrFixedRateOneShotHeads(pDispEvo,
                                               applyAllowVrrApiHeadMask &
                                               ~keepFixedRateApiHeadMask);
    }

    if (!isUpdate) {
        return;
    }

    SetVrrHwStateOneDisp(pDispEvo, pWorkArea, applyAllowVrrApiHeadMask,
                         vrrActiveApiHeadMask, keepFixedRateApiHeadMask);

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        if (!(applyAllowVrrApiHeadMask & (1 << apiHead))) {
            continue;
        }
        pDispEvo->apiHeadState[apiHead].vrr.active =
            (vrrActiveApiHeadMask & (1 << apiHead)) > 0;

        if ((pWorkArea != NULL) &&
            (pDispEvo->apiHeadState[apiHead].allmMode ==
                NVKMS_ALLM_MODE_ENABLED_DYNAMIC)) {
            NVProposedFlipStateOneApiHead *pProposedApiHead =
                &pWorkArea->disp[sd].apiHead[apiHead].proposedFlipState;

            pProposedApiHead->dirty.allmMode = TRUE;
            pProposedApiHead->allmMode = NVKMS_ALLM_MODE_ENABLED_DYNAMIC;
        }
    }
}

/*!
 * Modify the VRR state to activate or deactivate VRR on the heads of a pDevEvo.
 */
void nvSetVrrActive(NVDispEvoRec *pDispEvo,
                    struct NvKmsFlipWorkArea *pWorkArea,
                    const NvU32 applyAllowVrrApiHeadMask,
                    const NvU32 vrrActiveApiHeadMask)
{
    SetVrrActive(pDispEvo, pWorkArea, applyAllowVrrApiHeadMask,
                 vrrActiveApiHeadMask, 0 /* keepFixedRateApiHeadMask */);
}

/*!
 * Override flip parameters for a head based on VRR state.
 */
void nvApplyVrrBaseFlipOverrides(const NVDispEvoRec *pDispEvo, NvU32 head,
                                 const NVFlipChannelEvoHwState *pOld,
                                 NVFlipChannelEvoHwState *pNew)
{
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;
    const NVDispHeadStateEvoRec *pHeadState = NULL;

    if (!pDevEvo->vrr.enabled) {
        return;
    }

    if (head != NV_INVALID_HEAD) {
        pHeadState = &pDispEvo->headState[head];
        nvAssert(pDevEvo->head[head].layer[NVKMS_MAIN_LAYER]->caps.vrrTearingFlips);
    }

    // Tell RM the real requested tearing mode so that it can honor
    // __GL_SYNC_TO_VBLANK.
    pNew->vrrTearing = pNew->tearing;

    // If this head is driving non-VRR displays, force swap interval to be 0.
    // RM will block the flips as necessary using the pre-update trap methods
    // based on the vrrTearing flag above.
    if (pHeadState != NULL &&
            (pHeadState->timings.vrr.type == NVKMS_VRR_TYPE_NONE)) {
        pNew->tearing = TRUE;
        pNew->minPresentInterval = 0;
    }

    // If oneshot mode is in use, and the previous flip was non-tearing with
    // nonzero MIN_PRESENT_INTERVAL, and the new flip will be tearing with
    // MIN_PRESENT_INTERVAL 0, then force this first new flip to be
    // non-tearing to WAR bug 2406398 which causes these transitional flips
    // to stall for up to the display's minimum refresh rate.
    if ((pHeadState != NULL) &&
        (pHeadState->timings.vrr.type == NVKMS_VRR_TYPE_GAMING) &&
        !pOld->tearing &&
        (pOld->minPresentInterval != 0) &&
        pNew->tearing &&
        (pNew->minPresentInterval == 0)) {
        pNew->tearing = FALSE;
    }
}

void nvCancelVrrFrameReleaseTimers(NVDevEvoPtr pDevEvo,
                                   const NvU32 applyAllowVrrApiHeadMask)
{
    NVDispEvoPtr pDispEvo;
    NvU32 dispIndex, apiHead;

    FOR_ALL_EVO_DISPLAYS(pDispEvo, dispIndex, pDevEvo) {
        NvBool pendingCursorMotionUnflipped = NV_FALSE;

        for (apiHead = 0; apiHead < pDevEvo->numApiHeads; apiHead++) {
            if (!(applyAllowVrrApiHeadMask & (1 << apiHead))) {
                // This apiHead is not currently flipping:
                // Check if this apiHead is pending cursor motion;
                // if so, we don't want to cancel the unstall timer yet, 
                // as the cursor on this apiHead could then freeze up
                pendingCursorMotionUnflipped = (pendingCursorMotionUnflipped) || 
                                               (pDispEvo->apiHeadState[apiHead].vrr.pendingCursorMotion);
            } else {
                // clear pendingCursorMotion for all flipped apiHeads
                pDispEvo->apiHeadState[apiHead].vrr.pendingCursorMotion = NV_FALSE;
            }
        }
        
        if (!pendingCursorMotionUnflipped) {
            nvkms_free_timer(pDispEvo->vrr.unstallTimer);
            pDispEvo->vrr.unstallTimer = NULL;
        }
    }
}

static void
VrrUnstallNow(NVDispEvoPtr pDispEvo)
{
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvU32 apiHead, head;

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        if (!pDispEvo->apiHeadState[apiHead].vrr.pendingCursorMotion) {
            continue;
        }
        FOR_EACH_EVO_HW_HEAD_IN_MASK (pDispEvo->apiHeadState[apiHead].hwHeadsMask, head) {
            if (!nvHeadIsActive(pDispEvo, head)) {
                continue;
            }
            pDevEvo->cursorHal->ReleaseElv(pDevEvo, head);
        }
        pDispEvo->apiHeadState[apiHead].vrr.pendingCursorMotion = NV_FALSE;
    }
}

static void
VrrUnstallTimer(void *dataPtr, NvU32 dataU32)
{
    NVDispEvoPtr pDispEvo = dataPtr;

    VrrUnstallNow(pDispEvo);
    nvkms_free_timer(pDispEvo->vrr.unstallTimer);
    pDispEvo->vrr.unstallTimer = NULL;
}

/*
 * Low framerate compensation (LFC).
 *
 * Below the display's minimum refresh rate, the hardware repeats the current
 * frame when SET_DISPLAY_RATE's MIN_REFRESH_INTERVAL expires, however close the
 * next frame is. A flip that arrives during that scanout has to wait for it to
 * finish.
 *
 * So, when the frame rate gets close to the minimum, predict that the next
 * frame takes as long as the last one and repeat the current frame at even
 * intervals, leaving the scanout idle when the next frame is due. The hardware
 * timer stays armed, so a frame that takes longer than predicted is no worse
 * off than without LFC. LFC needs a maximum refresh rate of at least twice the
 * minimum, to have an interval to repeat at.
 *
 * The thresholds and the choice of multiplier follow amdgpu's
 * apply_below_the_range(), with these differences, because the repeats are timed
 * by software and a wrong repeat costs a real frame up to a whole scanout:
 *
 *  - Predict with the shorter of the last two frames, so that a single slow
 *    frame or uneven frame pacing falls back to the hardware timer.
 *  - Don't repeat while the last flip is still pending, e.g. on an acquire
 *    fence: it would show up during that repeat's scanout.
 *  - Stop for a while if new frames keep arriving during repeats, like amdgpu's
 *    flip interval workaround stops varying the refresh rate.
 *
 * With the vrr_lfc_lowest_multiplier module parameter, LFC only starts once
 * frames are longer than the minimum refresh rate allows, and the multiplier
 * is the lowest one that fits in the VRR range instead of the one closest to
 * its middle.
 */
#define NVKMS_VRR_LFC_MAX_MARGIN_US   2500
#define NVKMS_VRR_LFC_MIN_HYSTERESIS_US 1000
#define NVKMS_VRR_LFC_DRIFT_MARGIN_US 2000
#define NVKMS_VRR_LFC_GUARD_US        1000
#define NVKMS_VRR_LFC_MIN_GUARD_US    200
#define NVKMS_VRR_LFC_MAX_FRAME_US    200000
#define NVKMS_VRR_LFC_STALE_LATCH_US  1000
/*
 * Collisions raise a score by NVKMS_VRR_LFC_COLLISION_COST and frames without
 * one lower it by 1, so that LFC backs off when more than about a third of the
 * repeated frames collide, not only when NVKMS_VRR_LFC_MAX_COLLISIONS collide
 * in a row.
 */
#define NVKMS_VRR_LFC_MAX_COLLISIONS  5
#define NVKMS_VRR_LFC_COLLISION_COST  2
#define NVKMS_VRR_LFC_BACKOFF_US      2000000
/*
 * How much earlier than a repeat is due to set its timer: about how long the
 * timer callback takes to run on the nvkms kthread after the hrtimer fires.
 */
#define NVKMS_VRR_LFC_TIMER_SLACK_US  100

static void LfcEvent(const NVDispEvoRec *pDispEvo, const NvU32 apiHead,
                     const enum NvKmsVrrLfcEvent event)
{
    const NVDevEvoRec *pDevEvo = pDispEvo->pDevEvo;

    nvkms_vrr_lfc_event(pDevEvo->pSubDevices[pDispEvo->displayOwner]->gpuId,
                        apiHead, event);
}

/*!
 * Get how long to leave the scanout idle after a repeat, in case the next frame
 * is early or the timer is late.
 *
 * Frames right below the minimum refresh rate can't be repeated if this is more
 * than what is left of them after two refreshes, so shrink it when the maximum
 * refresh rate is close to twice the minimum. A frame that is late because of a
 * repeat is still no worse off than with the hardware timer, which would repeat
 * even later.
 */
static NvU32 LfcGuardUs(const NvU32 minUs, const NvU32 maxUs)
{
    const NvU32 slackUs = (maxUs > (minUs * 2)) ? (maxUs - (minUs * 2)) / 2 : 0;

    return NV_MIN(NV_MAX(slackUs, NVKMS_VRR_LFC_MIN_GUARD_US),
                  NVKMS_VRR_LFC_GUARD_US);
}

static NvU32 LfcMidPointDelta(const NvU32 frameUs, const NvU32 multiplier,
                              const NvU32 midPointUs)
{
    const NvU32 intervalUs = frameUs / multiplier;

    return (intervalUs > midPointUs) ? (intervalUs - midPointUs) :
                                       (midPointUs - intervalUs);
}

/*!
 * Choose the multiplier closest to the middle of the VRR range, like amdgpu.
 */
static NvU32 LfcMidPointMultiplier(const NvU32 frameUs, const NvU32 minUs,
                                   const NvU32 maxUs, const NvU32 maxFrameUs,
                                   const NvU32 current)
{
    const NvU32 midPointUs = (minUs + maxUs) / 2;
    const NvU32 minIntervalUs = minUs + LfcGuardUs(minUs, maxUs);
    const NvU32 ceil = (frameUs + midPointUs - 1) / midPointUs;
    const NvU32 floor = frameUs / midPointUs;
    const NvU32 ceilDelta = LfcMidPointDelta(frameUs, ceil, midPointUs);
    const NvU32 floorDelta = (floor != 0) ?
        LfcMidPointDelta(frameUs, floor, midPointUs) : NV_U32_MAX;
    const NvU32 deltaDiff = (ceilDelta > floorDelta) ?
        (ceilDelta - floorDelta) : (floorDelta - ceilDelta);
    NvU32 multiplier;

    if ((frameUs / ceil) < minIntervalUs) {
        multiplier = floor;
    } else if (floor < 2) {
        multiplier = ceil;
    } else if (ceilDelta < floorDelta) {
        multiplier = ceil;
    } else {
        multiplier = floor;
    }

    // Prefer the current multiplier, unless it has drifted too far.
    if ((current != 0) &&
        (deltaDiff < NVKMS_VRR_LFC_DRIFT_MARGIN_US) &&
        ((frameUs / current) < maxFrameUs) &&
        ((frameUs / current) >= minIntervalUs)) {
        multiplier = current;
    }

    return multiplier;
}

/*!
 * Choose the lowest multiplier whose refresh interval fits below maxFrameUs,
 * e.g. 30 fps at 60 Hz rather than 90 Hz. That keeps the refresh rate as low
 * and as steady as possible, at the cost of less slack before the hardware
 * timer repeats the frame by itself.
 */
static NvU32 LfcLowestMultiplier(const NvU32 frameUs, const NvU32 maxFrameUs,
                                 const NvU32 current)
{
    NvU32 multiplier = 1;

    while ((frameUs / multiplier) > maxFrameUs) {
        multiplier++;
    }

    /*
     * Only step down from the current multiplier once the lower one fits with
     * some room to spare, so that a frame rate right at the boundary doesn't
     * switch back and forth.
     */
    if ((current == (multiplier + 1)) &&
        ((frameUs / multiplier) + NVKMS_VRR_LFC_GUARD_US > maxFrameUs)) {
        multiplier = current;
    }

    return multiplier;
}

/*!
 * Choose how many refreshes to split a frame into.
 *
 * \param[in] frameUs     The duration of the frame.
 * \param[in] minUs       The duration of a refresh at the maximum refresh rate.
 * \param[in] maxUs       The duration of a refresh at the minimum refresh rate.
 * \param[in] maxFrameUs  The frame duration that LFC is centered on.
 * \param[in] current     The current multiplier, or 0 if there is none.
 *
 * \return  The number of refreshes; less than 2 means no repeats.
 */
static NvU32 LfcChooseMultiplier(const NvU32 frameUs, const NvU32 minUs,
                                 const NvU32 maxUs, const NvU32 maxFrameUs,
                                 const NvU32 current)
{
    const NvU32 minIntervalUs = minUs + LfcGuardUs(minUs, maxUs);
    NvU32 multiplier = nvkms_vrr_lfc_lowest_multiplier() ?
        LfcLowestMultiplier(frameUs, maxFrameUs, current) :
        LfcMidPointMultiplier(frameUs, minUs, maxUs, maxFrameUs, current);

    while ((multiplier > 1) && ((frameUs / multiplier) < minIntervalUs)) {
        multiplier--;
    }

    return multiplier;
}

/*!
 * Get the range of refresh durations, if the apiHead can use LFC.
 */
static NvBool LfcGetRefreshRange(const NVDispEvoRec *pDispEvo,
                                 const NvU32 apiHead,
                                 NvU32 *pMinUs, NvU32 *pMaxUs)
{
    const NvU32 head =
        nvGetPrimaryHwHeadFromMask(pDispEvo->apiHeadState[apiHead].hwHeadsMask);
    const NVHwModeTimingsEvo *pTimings;

    if ((head == NV_INVALID_HEAD) ||
        !pDispEvo->apiHeadState[apiHead].vrr.active) {
        return FALSE;
    }

    pTimings = &pDispEvo->headState[head].timings;

    /*
     * Only stall-lock (gaming) VRR repeats frames when the minimum refresh
     * interval expires; media VRR runs at a fixed virtual refresh rate.
     */
    if ((pTimings->vrr.type != NVKMS_VRR_TYPE_GAMING) ||
        (pTimings->vrr.minRefreshRate == 0) ||
        (pTimings->pixelClockHz == 0)) {
        return FALSE;
    }

    *pMaxUs = 1000000 / pTimings->vrr.minRefreshRate;
    *pMinUs = axb_div_c_64(pTimings->rasterSize.y * 1000000ULL,
                           pTimings->rasterSize.x, pTimings->pixelClockHz);

    return (*pMinUs != 0) && (*pMaxUs >= (*pMinUs * 2));
}

/*!
 * Return whether a flip on the main layer of the apiHead is still pending.
 */
static NvBool LfcFlipPending(NVDispEvoPtr pDispEvo, const NvU32 apiHead)
{
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvU32 head;

    FOR_EACH_EVO_HW_HEAD_IN_MASK(pDispEvo->apiHeadState[apiHead].hwHeadsMask, head) {
        NvBool isIdle = FALSE;

        if (!pDevEvo->hal->IsChannelIdle(pDevEvo,
                                         pDevEvo->head[head].layer[NVKMS_MAIN_LAYER],
                                         pDispEvo->displayOwner, &isIdle) ||
            !isIdle) {
            return TRUE;
        }
    }

    return FALSE;
}

/*
 * Hardware timed repeats (vrr_lfc_hw_timer).
 *
 * MIN_REFRESH_INTERVAL makes the hardware repeat a frame at an exact interval,
 * without the latency of a timer on the nvkms kthread. A core channel update
 * without RELEASE_ELV changes it for the refresh in progress, and doesn't start
 * a new one. So set it to the repeat interval when a frame takes effect, and
 * back to the display's minimum during the last refresh of that frame, which
 * then lasts until the next one. Like amdgpu does with V_TOTAL_MIN/MAX.
 *
 * The timer for the latter aims at the middle of the refresh, so that it can be
 * late.
 */
static NvBool LfcUseHwTimer(const NVDispEvoRec *pDispEvo, const NvU32 apiHead)
{
    return nvkms_vrr_lfc_hw_timer() &&
           (nvPopCount32(pDispEvo->apiHeadState[apiHead].hwHeadsMask) == 1);
}

/*!
 * Set the interval at which the hardware repeats the frame, or 0 to only repeat
 * it at the minimum refresh rate of the display.
 */
static void LfcSetHwInterval(NVDispEvoPtr pDispEvo, const NvU32 apiHead,
                             const NvU32 intervalUs)
{
    NVVrrLfcState *pLfc = &pDispEvo->vrr.lfc[apiHead];
    NVEvoUpdateState updateState = { };
    NvU32 minUs, maxUs;

    if (pLfc->hwIntervalUs == intervalUs) {
        return;
    }

    pLfc->hwIntervalUs = 0;

    // If VRR is off, whatever turned it off has replaced the interval.
    if (!LfcGetRefreshRange(pDispEvo, apiHead, &minUs, &maxUs)) {
        return;
    }

    pDispEvo->pDevEvo->hal->SetDisplayRate(
        pDispEvo,
        nvGetPrimaryHwHeadFromMask(pDispEvo->apiHeadState[apiHead].hwHeadsMask),
        TRUE /* enable */,
        &updateState,
        (intervalUs != 0) ? intervalUs : maxUs);
    nvEvoUpdateAndKickOff(pDispEvo, FALSE /* sync */, &updateState,
                          FALSE /* releaseElv */);
    pLfc->hwIntervalUs = intervalUs;
}

static void LfcHwTimer(void *dataPtr, NvU32 apiHead)
{
    NVDispEvoPtr pDispEvo = dataPtr;
    NVVrrLfcState *pLfc = &pDispEvo->vrr.lfc[apiHead];

    nvkms_free_timer(pLfc->repeatTimer);
    pLfc->repeatTimer = NULL;
    pLfc->hwTimer = FALSE;

    LfcSetHwInterval(pDispEvo, apiHead, 0);

    /*
     * Leave lastRepeatUs at 0, so that this repeat never counts as a collision:
     * it was on time, and backing off would only move it to the minimum refresh
     * rate, where it can collide just as well.
     */
    LfcEvent(pDispEvo, apiHead, NVKMS_VRR_LFC_EVENT_REPEAT);
}

static void LfcStartHwRepeats(NVDispEvoPtr pDispEvo, const NvU32 apiHead)
{
    NVVrrLfcState *pLfc = &pDispEvo->vrr.lfc[apiHead];
    const NvU64 nowUs = nvkms_get_usec();
    const NvU64 targetUs = pLfc->lastFlipUs +
        ((NvU64)(pLfc->refreshes - 1) * pLfc->repeatIntervalUs) +
        (pLfc->repeatIntervalUs / 2);

    LfcSetHwInterval(pDispEvo, apiHead, pLfc->repeatIntervalUs);

    pLfc->repeatTimer =
        nvkms_alloc_hrtimer(LfcHwTimer, pDispEvo, apiHead,
                            (targetUs > nowUs) ? (targetUs - nowUs) : 0);
    pLfc->hwTimer = (pLfc->repeatTimer != NULL);

    // Without the timer, the hardware would keep repeating at this interval.
    if (!pLfc->hwTimer) {
        LfcSetHwInterval(pDispEvo, apiHead, 0);
    }
}

static void LfcRepeatTimer(void *dataPtr, NvU32 apiHead);

/*!
 * Schedule the next repeat, relative to the flip so that late timers don't add
 * up: a repeat that ends up skipped lets the hardware timer run out instead,
 * possibly just before the next frame.
 */
static void LfcScheduleRepeat(NVDispEvoPtr pDispEvo, const NvU32 apiHead,
                              const NvU64 nowUs, const NvU64 earliestUs)
{
    NVVrrLfcState *pLfc = &pDispEvo->vrr.lfc[apiHead];
    const NvU64 targetUs =
        NV_MAX(pLfc->lastFlipUs +
               ((NvU64)(pLfc->refreshes - pLfc->repeatsLeft) *
                pLfc->repeatIntervalUs),
               earliestUs);

    pLfc->repeatTimer =
        nvkms_alloc_hrtimer(LfcRepeatTimer, pDispEvo, apiHead,
                            (targetUs > (nowUs + NVKMS_VRR_LFC_TIMER_SLACK_US)) ?
                                (targetUs - nowUs - NVKMS_VRR_LFC_TIMER_SLACK_US) : 0);
}

static void LfcRepeatTimer(void *dataPtr, NvU32 apiHead)
{
    NVDispEvoPtr pDispEvo = dataPtr;
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NVVrrLfcState *pLfc = &pDispEvo->vrr.lfc[apiHead];
    NvU32 minUs, maxUs, head;
    NvU64 nowUs;

    nvkms_free_timer(pLfc->repeatTimer);
    pLfc->repeatTimer = NULL;

    if (!nvkms_vrr_lfc() ||
        !LfcGetRefreshRange(pDispEvo, apiHead, &minUs, &maxUs)) {
        return;
    }

    if (LfcFlipPending(pDispEvo, apiHead)) {
        LfcEvent(pDispEvo, apiHead,
                 NVKMS_VRR_LFC_EVENT_SKIP_FLIP_PENDING);
        return;
    }

    // If this timer ran late, a repeat could collide with the next frame.
    nowUs = nvkms_get_usec();
    if ((nowUs + minUs + LfcGuardUs(minUs, maxUs)) > pLfc->nextFrameUs) {
        LfcEvent(pDispEvo, apiHead, NVKMS_VRR_LFC_EVENT_SKIP_LATE);
        return;
    }

    FOR_EACH_EVO_HW_HEAD_IN_MASK(pDispEvo->apiHeadState[apiHead].hwHeadsMask, head) {
        if (nvHeadIsActive(pDispEvo, head)) {
            pDevEvo->cursorHal->ReleaseElv(pDevEvo, head);
        }
    }

    pLfc->lastRepeatUs = nowUs;
    LfcEvent(pDispEvo, apiHead, NVKMS_VRR_LFC_EVENT_REPEAT);

    if (--pLfc->repeatsLeft > 0) {
        LfcScheduleRepeat(pDispEvo, apiHead, nowUs,
                          nowUs + minUs + LfcGuardUs(minUs, maxUs));
    }
}

/*!
 * Update LFC for a new frame on an apiHead.
 *
 * \param[in] frameStartUs  When the frame started scanning out, or as close to
 *                          that as is known.
 */
static void LfcNewFrame(NVDispEvoPtr pDispEvo, const NvU32 apiHead,
                        const NvBool tearing, const NvU64 frameStartUs)
{
    NVVrrLfcState *pLfc = &pDispEvo->vrr.lfc[apiHead];
    const NvU64 lastRepeatUs = pLfc->lastRepeatUs;
    NvU32 minUs = 0, maxUs = 0, marginUs, maxFrameUs, engageUs, hysteresisUs;
    const NvBool haveRange =
        LfcGetRefreshRange(pDispEvo, apiHead, &minUs, &maxUs);

    nvkms_free_timer(pLfc->repeatTimer);
    pLfc->repeatTimer = NULL;
    pLfc->repeatsLeft = 0;
    pLfc->hwTimer = FALSE;
    pLfc->lastRepeatUs = 0;
    pLfc->lastFlipUs = frameStartUs;

    if (haveRange && (lastRepeatUs != 0) && (frameStartUs > lastRepeatUs)) {
        if ((frameStartUs - lastRepeatUs) >= minUs) {
            if (pLfc->collisionScore > 0) {
                pLfc->collisionScore--;
            }
        } else {
            LfcEvent(pDispEvo, apiHead, NVKMS_VRR_LFC_EVENT_COLLISION);

            pLfc->collisionScore += NVKMS_VRR_LFC_COLLISION_COST;
            if (pLfc->collisionScore >=
                (NVKMS_VRR_LFC_MAX_COLLISIONS * NVKMS_VRR_LFC_COLLISION_COST)) {
                LfcEvent(pDispEvo, apiHead, NVKMS_VRR_LFC_EVENT_BACKOFF);
                pLfc->collisionScore = 0;
                pLfc->backoffUntilUs = frameStartUs + NVKMS_VRR_LFC_BACKOFF_US;
            }
        }
    }

    // A tearing flip doesn't have to wait for a scanout to finish.
    if (!nvkms_vrr_lfc() || tearing || !haveRange ||
        (pLfc->lastIntervalUs == 0) || (pLfc->prevIntervalUs == 0) ||
        (frameStartUs < pLfc->backoffUntilUs)) {
        LfcSetHwInterval(pDispEvo, apiHead, 0);
        pLfc->active = FALSE;
        pLfc->multiplier = 0;
        return;
    }

    pLfc->frameUs = NV_MIN(pLfc->lastIntervalUs, pLfc->prevIntervalUs);

    marginUs = NV_MIN(maxUs - (2 * minUs), NVKMS_VRR_LFC_MAX_MARGIN_US);
    maxFrameUs = maxUs - marginUs;

    if (nvkms_vrr_lfc_lowest_multiplier()) {
        /*
         * Show a frame that still fits in the VRR range once, e.g. 50 fps at
         * 50 Hz on a 48 Hz minimum, and only repeat frames that are longer
         * than the minimum refresh rate allows.
         */
        engageUs = maxUs;
        hysteresisUs = NV_MAX(marginUs / 2, NVKMS_VRR_LFC_MIN_HYSTERESIS_US);
    } else {
        engageUs = maxFrameUs + (marginUs / 2);
        hysteresisUs = NV_MAX(marginUs, NVKMS_VRR_LFC_MIN_HYSTERESIS_US);
    }

    /*
     * The margin shrinks to nothing when the maximum refresh rate is close to
     * twice the minimum, so keep a minimum gap between switching LFC on and
     * off: otherwise a steady frame rate at the threshold switches every frame.
     */
    if ((pLfc->frameUs + hysteresisUs) < engageUs) {
        pLfc->active = FALSE;
    } else if (pLfc->frameUs > engageUs) {
        pLfc->active = TRUE;
    }

    if (!pLfc->active) {
        LfcSetHwInterval(pDispEvo, apiHead, 0);
        pLfc->multiplier = 0;
        return;
    }

    pLfc->multiplier = LfcChooseMultiplier(pLfc->frameUs, minUs, maxUs,
                                           maxFrameUs, pLfc->multiplier);

    /*
     * The hardware's repeats don't depend on when the next frame is due: only
     * the last refresh does, and it ends with that frame. So keep the interval
     * as steady as the frame rate, even if this frame was early or late.
     */
    if ((pLfc->multiplier > 1) && LfcUseHwTimer(pDispEvo, apiHead)) {
        pLfc->refreshes = pLfc->multiplier;
        pLfc->repeatIntervalUs = pLfc->frameUs / pLfc->multiplier;
        LfcStartHwRepeats(pDispEvo, apiHead);
        return;
    }

    if (pLfc->multiplier > 1) {
        /*
         * Spread the repeats between when this frame started scanning out and
         * when the next one is due. The frame can start late, e.g. after a
         * refresh in progress, and the next one is still due on time.
         */
        const NvU32 minIntervalUs = minUs + LfcGuardUs(minUs, maxUs);
        const NvU64 nextFrameUs = pLfc->lastSubmitUs + pLfc->frameUs +
            pLfc->latchDelayUs;
        const NvU64 spanUs = (nextFrameUs > frameStartUs) ?
            (nextFrameUs - frameStartUs) : 0;
        NvU32 refreshes = pLfc->multiplier;

        while ((refreshes > 1) && ((spanUs / refreshes) < minIntervalUs)) {
            refreshes--;
        }

        if (refreshes > 1) {
            const NvU64 nowUs = nvkms_get_usec();

            pLfc->nextFrameUs = nextFrameUs;
            pLfc->refreshes = refreshes;
            pLfc->repeatIntervalUs = spanUs / refreshes;
            pLfc->repeatsLeft = refreshes - 1;

            LfcSetHwInterval(pDispEvo, apiHead, 0);
            LfcScheduleRepeat(pDispEvo, apiHead, nowUs, nowUs);
        }
    }

    LfcSetHwInterval(pDispEvo, apiHead, 0);
}

/*!
 * Record when a flip with a new frame was submitted.
 *
 * Frame durations come from the submits, which follow the client's pacing.
 * When frames take effect doesn't: a refresh in progress delays a frame by up
 * to a scanout, and the hardware timer's refreshes below the minimum refresh
 * rate do so every other frame. Measuring those would keep LFC from engaging
 * in exactly the case it is for.
 */
static void LfcRecordSubmit(NVVrrLfcState *pLfc, const NvU64 nowUs)
{
    const NvU64 intervalUs = (nowUs > pLfc->lastSubmitUs) ?
        (nowUs - pLfc->lastSubmitUs) : NV_U64_MAX;

    pLfc->prevIntervalUs = pLfc->lastIntervalUs;
    pLfc->lastIntervalUs =
        ((pLfc->lastSubmitUs != 0) && (intervalUs <= NVKMS_VRR_LFC_MAX_FRAME_US)) ?
            (NvU32)intervalUs : 0;
    pLfc->lastSubmitUs = nowUs;
}

static void LfcDequeueLatch(NVVrrLfcState *pLfc)
{
    NvU32 i;

    for (i = 1; i < pLfc->latchesPending; i++) {
        pLfc->pendingLatches[i - 1] = pLfc->pendingLatches[i];
    }
    pLfc->latchesPending--;
}

/*!
 * Queue a flip that will call nvVrrLfcNotifyFlipLatched().
 *
 * Every flip that asks for its completion notifier event normally gets one,
 * in order. If events get lost, e.g. while a modeset re-registers them, the
 * queue would hold flips that never take effect for LFC: drop those that
 * should long have, and the oldest if it is full. The next event then
 * still times the frame it reports from when it took effect.
 */
static void LfcQueueLatch(NVVrrLfcState *pLfc, const NvBool tearing,
                          const NvU64 nowUs)
{
    while ((pLfc->latchesPending > 0) &&
           ((pLfc->latchesPending == ARRAY_LEN(pLfc->pendingLatches)) ||
            ((nowUs - pLfc->pendingLatches[0].submitUs) >
                NVKMS_VRR_LFC_MAX_FRAME_US))) {
        LfcDequeueLatch(pLfc);
    }

    pLfc->pendingLatches[pLfc->latchesPending].submitUs = nowUs;
    pLfc->pendingLatches[pLfc->latchesPending].tearing = tearing;
    pLfc->latchesPending++;
}

/*!
 * Keep a moving average of how long flips take to take effect.
 *
 * Mostly that is the wait for the acquire fence. The next frame will probably
 * wait as long, so the repeats of the current one have to be spread until then:
 * if they were only spread until the next submit, the last refresh of every
 * frame would be longer than the others by this delay.
 */
static void LfcUpdateLatchDelay(NVDispEvoPtr pDispEvo, const NvU32 apiHead,
                                const NvU64 submitUs, const NvU64 latchUs)
{
    NVVrrLfcState *pLfc = &pDispEvo->vrr.lfc[apiHead];
    const NvU32 delayUs = (latchUs > submitUs) ?
        (NvU32)NV_MIN(latchUs - submitUs, NVKMS_VRR_LFC_MAX_FRAME_US) : 0;
    NvU32 minUs, maxUs;

    /*
     * Ignore a flip that may have waited for a repeat to finish. Otherwise late
     * repeats would raise the average, which makes the next ones even later.
     */
    if ((pLfc->lastRepeatUs != 0) &&
        LfcGetRefreshRange(pDispEvo, apiHead, &minUs, &maxUs) &&
        (latchUs < (pLfc->lastRepeatUs + minUs + LfcGuardUs(minUs, maxUs)))) {
        return;
    }

    pLfc->latchDelayUs = (pLfc->latchDelayUs == 0) ?
        delayUs : (((pLfc->latchDelayUs * 3) + delayUs) / 4);
}

/*!
 * Update LFC for a flip with a new frame on an apiHead.
 *
 * \param[in] latchEvent  Whether nvVrrLfcNotifyFlipLatched() will be called
 *                        when the flip takes effect.
 *
 * Time the repeats from when the frame starts scanning out rather than from
 * when it is flipped: a flip can wait for its acquire fence or for a scanout
 * to finish, and repeats timed from the flip would then come too soon after
 * the frame and leave uneven refreshes. Only fall back to the time of the
 * flip if it won't signal its completion.
 */
void nvVrrLfcNotifyFlip(NVDispEvoPtr pDispEvo, const NvU32 apiHead,
                        const NvBool tearing, const NvBool latchEvent)
{
    NVVrrLfcState *pLfc = &pDispEvo->vrr.lfc[apiHead];
    const NvU64 nowUs = nvkms_get_usec();

    LfcRecordSubmit(pLfc, nowUs);

    if (!latchEvent) {
        // Events of earlier flips would come after this frame started.
        pLfc->latchesPending = 0;
        pLfc->latchDelayUs = 0;
        LfcNewFrame(pDispEvo, apiHead, tearing, nowUs);
        return;
    }

    /*
     * Don't repeat the current frame anymore: the new one is on its way. The
     * timer for hardware repeats has to run though: it ends them.
     */
    if (!pLfc->hwTimer) {
        nvkms_free_timer(pLfc->repeatTimer);
        pLfc->repeatTimer = NULL;
        pLfc->repeatsLeft = 0;
    }

    LfcQueueLatch(pLfc, tearing, nowUs);
}

/*!
 * Update LFC for a flip on the main layer of an apiHead that took effect.
 *
 * \param[in] latchUs  When the flip took effect.
 */
void nvVrrLfcNotifyFlipLatched(NVDispEvoPtr pDispEvo, const NvU32 apiHead,
                               const NvU64 latchUs)
{
    NVVrrLfcState *pLfc;
    NvBool tearing;

    if (apiHead >= ARRAY_LEN(pDispEvo->vrr.lfc)) {
        return;
    }

    pLfc = &pDispEvo->vrr.lfc[apiHead];

    /*
     * The flip was submitted before LFC was reset, or before the flips it is
     * waiting for, or it didn't ask for this. A flip can take effect right
     * away, before nvPostFlip() has read the time of its submit, so only an
     * event well before the submit is stale.
     */
    if ((pLfc->latchesPending == 0) ||
        ((latchUs + NVKMS_VRR_LFC_STALE_LATCH_US) <
            pLfc->pendingLatches[0].submitUs)) {
        return;
    }

    LfcUpdateLatchDelay(pDispEvo, apiHead, pLfc->pendingLatches[0].submitUs,
                        latchUs);

    tearing = pLfc->pendingLatches[0].tearing;
    LfcDequeueLatch(pLfc);
    LfcNewFrame(pDispEvo, apiHead, tearing, latchUs);
}

static void VrrLfcCancelOneDisp(NVDispEvoPtr pDispEvo)
{
    NvU32 apiHead;

    for (apiHead = 0; apiHead < ARRAY_LEN(pDispEvo->vrr.lfc); apiHead++) {
        LfcSetHwInterval(pDispEvo, apiHead, 0);
        nvkms_free_timer(pDispEvo->vrr.lfc[apiHead].repeatTimer);
        nvkms_memset(&pDispEvo->vrr.lfc[apiHead], 0,
                     sizeof(pDispEvo->vrr.lfc[apiHead]));
    }
}

void nvVrrLfcCancel(NVDevEvoPtr pDevEvo)
{
    NVDispEvoPtr pDispEvo;
    NvU32 dispIndex;

    FOR_ALL_EVO_DISPLAYS(pDispEvo, dispIndex, pDevEvo) {
        VrrLfcCancelOneDisp(pDispEvo);
    }
}

/*!
 * Schedule a timer to trigger a VRR unstall if no flip occurs soon.
 *
 * When VRR is active and something other than a flip (i.e. cursor motion)
 * changes the screen, RM needs to be notified so that it can trigger a VRR
 * unstall to present the new frame.  However, if it does that immediately, then
 * applications that flip in response to cursor motion will end up always
 * flipping during the unstall, causing stutter.  So instead, schedule a timeout
 * for some time in the future in order to give the application some time to
 * respond, but force a minimum refresh rate if it doesn't.
 *
 * Only the VRR head the cursor moved on needs this: the other heads' screens
 * didn't change, and an unstall would add a refresh to their refresh rate. The
 * timer is shared, so a head that moves its cursor while it is running gets
 * less than the full timeout.
 *
 * On nvdisplay, this schedules an nvkms timer and uses a method to trigger an
 * unstall. On EVO, it calls into RM to do something equivalent.
 */
void nvTriggerVrrUnstallMoveCursor(NVDispEvoPtr pDispEvo, const NvU32 head)
{
    const NvU32 timeoutMs = 33; // 30 fps

    NvU32 apiHead;
    NvBool pending = NV_FALSE;

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        NVDispApiHeadStateEvoRec *pApiHeadState =
            &pDispEvo->apiHeadState[apiHead];

        if (pApiHeadState->vrr.active &&
            ((pApiHeadState->hwHeadsMask & NVBIT(head)) != 0)) {
            pApiHeadState->vrr.pendingCursorMotion = NV_TRUE;
            pending = NV_TRUE;
        }
    }

    if (!pending) {
        return;
    }

    if (!pDispEvo->vrr.unstallTimer) {
        pDispEvo->vrr.unstallTimer =
            nvkms_alloc_timer(VrrUnstallTimer, pDispEvo, 0, timeoutMs * 1000);
    }
}

/*!
 * Trigger a VRR unstall right away for a flip that only moved the cursor.
 *
 * Unlike cursor motion through NVKMS_IOCTL_MOVE_CURSOR, a flip is the client
 * presenting a new frame, and no window flip will follow to show it. So don't
 * make it wait for the unstall timer: release ELV on this head now, and clear
 * the head's pending cursor motion so the timer doesn't unstall it again.
 */
void nvTriggerVrrUnstallCursorFlip(NVDispEvoPtr pDispEvo, const NvU32 head)
{
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;
    NvU32 apiHead;

    if (!nvHeadIsActive(pDispEvo, head)) {
        return;
    }

    for (apiHead = 0; apiHead < NVKMS_MAX_HEADS_PER_DISP; apiHead++) {
        NVDispApiHeadStateEvoRec *pApiHeadState =
            &pDispEvo->apiHeadState[apiHead];

        if (pApiHeadState->vrr.active &&
            ((pApiHeadState->hwHeadsMask & NVBIT(head)) != 0)) {
            pDevEvo->cursorHal->ReleaseElv(pDevEvo, head);
            pApiHeadState->vrr.pendingCursorMotion = NV_FALSE;
        }
    }
}

/*!
 * Trigger a VRR unstall in response to a cursor image change.
 */
void nvTriggerVrrUnstallSetCursorImage(NVDispEvoPtr pDispEvo,
                                       NvBool elvReleased)
{
    NVDevEvoPtr pDevEvo = pDispEvo->pDevEvo;

    if (nvAnyActiveVrrHeads(pDevEvo)) {
        if (!elvReleased) {
            // On nvdisplay, no unstall is necessary if the cursor image update
            // path did a releaseElv=true Update.
            //
            // But, if elv was not released, then force an immediate unstall
            // now.
            VrrUnstallNow(pDispEvo);
        }
    }
}
