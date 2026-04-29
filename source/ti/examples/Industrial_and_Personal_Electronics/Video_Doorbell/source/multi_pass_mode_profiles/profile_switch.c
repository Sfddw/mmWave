/*
 * Copyright (C) 2024 Texas Instruments Incorporated
 *
 * All rights reserved not granted herein.
 * Limited License.
 *
 * Texas Instruments Incorporated grants a world-wide, royalty-free,
 * non-exclusive license under copyrights and patents it now or hereafter
 * owns or controls to make, have made, use, import, offer to sell and sell ("Utilize")
 * this software subject to the terms herein.  With respect to the foregoing patent
 * license, such license is granted  solely to the extent that any such patent is necessary
 * to Utilize the software alone.  The patent license shall not apply to any combinations which
 * include this software, other than combinations with devices manufactured by or for TI ("TI Devices").
 * No hardware patent is licensed hereunder.
 *
 * Redistributions must preserve existing copyright notices and reproduce this license (including the
 * above copyright notice and the disclaimer and (if applicable) source code license limitations below)
 * in the documentation and/or other materials provided with the distribution
 *
 * Redistribution and use in binary form, without modification, are permitted provided that the following
 * conditions are met:
 *
 *	* No reverse engineering, decompilation, or disassembly of this software is permitted with respect to any
 *     software provided in binary form.
 *	* any redistribution and use are licensed by TI for use only with TI Devices.
 *	* Nothing shall obligate TI to provide you with source code for the software licensed and provided to you in object code.
 *
 * If software source code is provided to you, modification and redistribution of the source code are permitted
 * provided that the following conditions are met:
 *
 *   * any redistribution and use of the source code, including any resulting derivative works, are licensed by
 *     TI for use only with TI Devices.
 *   * any redistribution and use of any object code compiled from the source code and any resulting derivative
 *     works, are licensed by TI for use only with TI Devices.
 *
 * Neither the name of Texas Instruments Incorporated nor the names of its suppliers may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * DISCLAIMER.
 *
 * THIS SOFTWARE IS PROVIDED BY TI AND TI'S LICENSORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING,
 * BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
 * IN NO EVENT SHALL TI AND TI'S LICENSORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA,
 * OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include "profile_switch.h"
#include "mmw_cli.h"
#include "mathutils/mathutils.h"

extern MmwDemo_MSS_MCB gMmwMssMCB;
extern void            mmwDemo_switchFromFirstPassToSecondPass();
extern void            mmwDemo_switchFromSecondPassToFirstPass();
extern void            mmwDemo_switchFromSecondPassToThirdPass();
extern void            mmwDemo_switchFromThirdPassToFirstPass();

extern CLI_MCB gCLI;
extern uint8_t gUserCfgPresenceTrack;
extern int32_t CLI_ByPassApi(CLI_Cfg *ptrCLICfg, uint8_t profileSwitch);

uint8_t gMode1Saved = 0;
uint8_t gMode2Saved = 0;
uint8_t gMode3Saved = 0;


#ifdef MULTI_PASS_MODE
/**
 *  @b Description
 *  @n
 *    Function to calculate the chirping parameters based on the switched configuration
 */
void mmwDemo_ChirpConfigSwitch_Calc()
{
    uint8_t i;
    float   scale, rfBandwidth, rampDownTime;
    /* Calculation of channel configuration: 1 1 0 */
    if ((gMmwMssMCB.channelCfg.h_RxChCtrlBitMask & 2) == 2)
    {
        gMmwMssMCB.angleDimension = 2;
    }
    else
    {
        gMmwMssMCB.angleDimension = 1;
    }

    gMmwMssMCB.numRxAntennas = 0;
    gMmwMssMCB.numTxAntennas = 0;
    for (i = 0; i < 16; i++)
    {
        if ((gMmwMssMCB.channelCfg.h_TxChCtrlBitMask >> i) & 0x1)
        {
            gMmwMssMCB.numTxAntennas++;
        }
        if ((gMmwMssMCB.channelCfg.h_RxChCtrlBitMask >> i) & 0x1)
        {
            gMmwMssMCB.rxAntOrder[gMmwMssMCB.numRxAntennas] = (uint8_t)i;
            gMmwMssMCB.numRxAntennas++;
        }
    }

    /* Calculation of Chirp Common configuration: 21 0 0 128 1 34 0 */
    gMmwMssMCB.adcSamplingRate = 100.0 / gMmwMssMCB.profileComCfg.c_DigOutputSampRate; // Range 1MHz to 12.5MHz
    gMmwMssMCB.numRangeBins    = mathUtils_pow2roundup(gMmwMssMCB.profileComCfg.h_NumOfAdcSamples) / 2; // Real only sampling
    if (gMmwMssMCB.profileComCfg.c_ChirpTxMimoPatSel == 1 || gMmwMssMCB.profileComCfg.c_ChirpTxMimoPatSel == 0)
    {
        /* TDM-MIMO*/
        gMmwMssMCB.isBpmEnabled = 0;
    }
    else if (gMmwMssMCB.profileComCfg.c_ChirpTxMimoPatSel == 4)
    {
        /* BPM-MIMO*/
        gMmwMssMCB.isBpmEnabled = 1;
    }
    /* Calculate CRD NSLOPE Magnitude */
    {
#ifdef SOC_XWRL64XX
        scale = 65536. / (3 * 100 * 100);
#else
        scale = 65536. / (4 * 100 * 100);
#endif
        rfBandwidth                             = (gMmwMssMCB.profileComCfg.h_ChirpRampEndTime * 0.1) * gMmwMssMCB.chirpSlope; // In MHz/usec
        rampDownTime                            = MIN((gMmwMssMCB.profileTimeCfg.h_ChirpIdleTime * 0.1 - 1.0), 6.0); // In usec
        gMmwMssMCB.profileComCfg.h_CrdNSlopeMag = (uint16_t)fabs((scale * rfBandwidth / rampDownTime + 0.5));
    }

    /* Chirp Timing Configuration */
    {
        gMmwMssMCB.profileTimeCfg.h_ChirpTxEnSel    = gMmwMssMCB.channelCfg.h_TxChCtrlBitMask;
        gMmwMssMCB.profileTimeCfg.h_ChirpTxBpmEnSel = 0U;
    }

/* Check for Rx Saturation on 6432 AOP devices */
#if defined(SOC_XWRL64XX)
    if (gMmwMssMCB.isDevAOP == 1u)
    {
        float rxSatFactor = (gMmwMssMCB.factoryCalCfg.rxGain - (gMmwMssMCB.factoryCalCfg.txBackoffSel / 2) - (6 * gMmwMssMCB.profileComCfg.c_ChirpRxHpfSel) +
                             (20 * log10((gMmwMssMCB.chirpSlope / 100))));
        /* The case of c_ChirpTxMimoPatSel = 0 is grouped with 1 as h_ChirpTxBpmEnSel is hardcoded to 0 in this demo implementation */
        if (((gMmwMssMCB.profileComCfg.c_ChirpTxMimoPatSel <= 1) && (rxSatFactor > 23.5)) || ((gMmwMssMCB.profileComCfg.c_ChirpTxMimoPatSel == 4) && (rxSatFactor > 20.5)))
        {
            CLI_write("Warning! Be cautious about ADC saturation when using this config\r\n");
        }
    }
#endif
    /* FEC Power Config */
    {
        /* RDIF clock enable control.*/
        gMmwMssMCB.channelCfg.c_MiscCtrl = 1U << M_RL_RF_MISC_CTRL_RDIF_CLK;
    }

    // Note - factory call is NOT re-run here when switching modes.
}


/**
 *  @b Description
 *  @n
 *    Function to reconfigure the demo chain to tracker specific configurations,
 *    to enable profile switching from Presence detection to Tracker
 */
void mmwDemo_switchFromFirstPassToSecondPass()
{
    // ToDo - get this working
    // mmwDemo_disable_clock_gating_for_FECSS_reconfig();

    /* The first time the code switches from 1st to 2nd pass mode,
     * reload the configuration through the CLI interface to calculate all the parameters*/
    if (gMode1Saved == 0)
    {
        // Store the 1st pass configuration
        mmwDemo_saveMode(&mode1DetectParams);

        // Delete the sceneryParams because the CLI will just add onto them
        gMmwMssMCB.sceneryParams.numBoundaryBoxes = 0;
        gMmwMssMCB.sceneryParams.numBoundaryArcs  = 0;
        gMmwMssMCB.sceneryParams.numVirtualZones  = 0;

        // Disable the singlepoint criteria because each mode may not include it
        gMmwMssMCB.singlePointDetectionOnFoVEdge.enabled = 0;
        gMmwMssMCB.rangeCompCfg.enabled                  = 0;

        // Load the 2nd pass configuration through the CLI
        CLI_ByPassApi(&gCLI.cfg, 2);
        // Next time this function is called, just reload the 1st pass mode instead of using CLI
        gMode1Saved = 1;
    }
    else
    {
        // Load the 2nd pass params
        mmwDemo_loadMode(&mode2DetectParams);
    }
    // Recalculate any remaining parameters that don't get set
    mmwDemo_ChirpConfigSwitch_Calc();
}

/**
 *  @b Description
 *  @n
 *    Function to reconfigure the demo chain to presence detect specific configurations,
 *    to enable profile switching from Tracker to Presence detection
 */
void mmwDemo_switchFromSecondPassToFirstPass()
{
    // If mode 2 wasn't already saved by the 2->3 transition
    if (gMode2Saved == 0)
    {
        // Store the 2nd pass configuration
        mmwDemo_saveMode(&mode2DetectParams);
        gMode2Saved = 1;
    }
    // Reload the 1st pass configuration into the global variable
    mmwDemo_loadMode(&mode1DetectParams);

    mmwDemo_ChirpConfigSwitch_Calc();
}

void mmwDemo_switchFromSecondPassToThirdPass()
{
    // If mode 3 has never been entered before
    if (gMode3Saved == 0)
    {
        // If mode 2 wasn't already saved by the 2->1 transition
        if (gMode2Saved == 0)
        {
            // Store the 2nd pass configuration
            mmwDemo_saveMode(&mode2DetectParams);
            gMode2Saved = 1;
        }

        // Delete the sceneryParams because the CLI will just add onto them
        gMmwMssMCB.sceneryParams.numBoundaryBoxes = 0;
        gMmwMssMCB.sceneryParams.numBoundaryArcs  = 0;
        gMmwMssMCB.sceneryParams.numVirtualZones  = 0;
        // Disable the singlepoint criteria because each mode may not include it
        gMmwMssMCB.singlePointDetectionOnFoVEdge.enabled = 0;
        gMmwMssMCB.rangeCompCfg.enabled                  = 0;

        // Load the 3rd pass configuration through the CLI
        CLI_ByPassApi(&gCLI.cfg, 3);
        // Next time this function is called, just reload the 1st pass mode instead of using CLI
    }
    else
    {
        // Load the 3rd pass params
        mmwDemo_loadMode(&mode3DetectParams);
    }
    // Recalculate any remaining parameters that don't get set
    mmwDemo_ChirpConfigSwitch_Calc();
}

void mmwDemo_switchFromThirdPassToFirstPass()
{
    if (gMode3Saved == 0)
    {
        // Store the 3rd pass configuration
        mmwDemo_saveMode(&mode3DetectParams);
        gMode3Saved = 1;
    }
    // Reload the 1st pass configuration into the global variable
    mmwDemo_loadMode(&mode1DetectParams);

    mmwDemo_ChirpConfigSwitch_Calc();
}

void mmwDemo_saveMode(MmwDemo_MSS_MCB *modeToSave)
{
    // only save the top 2 variables here because we use c_MiscCtrl later in the code
    modeToSave->channelCfg.h_RxChCtrlBitMask     = gMmwMssMCB.channelCfg.h_RxChCtrlBitMask;
    modeToSave->channelCfg.h_TxChCtrlBitMask     = gMmwMssMCB.channelCfg.h_TxChCtrlBitMask;
    modeToSave->frameCfg                         = gMmwMssMCB.frameCfg;
    modeToSave->profileComCfg                    = gMmwMssMCB.profileComCfg;
    modeToSave->profileTimeCfg                   = gMmwMssMCB.profileTimeCfg;
    modeToSave->sigProcChainCfg                  = gMmwMssMCB.sigProcChainCfg;
    modeToSave->trackerCfg                       = gMmwMssMCB.trackerCfg;
    modeToSave->microDopplerCliCfg               = gMmwMssMCB.microDopplerCliCfg;
    modeToSave->microDopplerClassifierCliCfg     = gMmwMssMCB.microDopplerClassifierCliCfg;
    modeToSave->cfarCfg                          = gMmwMssMCB.cfarCfg;
    modeToSave->fovCfg                           = gMmwMssMCB.fovCfg;
    modeToSave->rangeSelCfg                      = gMmwMssMCB.rangeSelCfg;
    modeToSave->staticClutterRemovalEnable       = gMmwMssMCB.staticClutterRemovalEnable;
    modeToSave->guiMonSel                        = gMmwMssMCB.guiMonSel;
    modeToSave->majorStateParamCfg               = gMmwMssMCB.majorStateParamCfg;
    modeToSave->minorStateParamCfg               = gMmwMssMCB.minorStateParamCfg;
    modeToSave->clusterParamCfg                  = gMmwMssMCB.clusterParamCfg;
    modeToSave->sceneryParams                    = gMmwMssMCB.sceneryParams;
    modeToSave->fecTxclpcCalCmd                  = gMmwMssMCB.fecTxclpcCalCmd;
    modeToSave->sigProcChainCfg                  = gMmwMssMCB.sigProcChainCfg;
    modeToSave->profileSwitchCfg                 = gMmwMssMCB.profileSwitchCfg;
    modeToSave->dpcZones                         = gMmwMssMCB.dpcZones;
    modeToSave->compRxChannelBiasCfg             = gMmwMssMCB.compRxChannelBiasCfg;
    modeToSave->numTxAntennas                    = gMmwMssMCB.numTxAntennas;
    modeToSave->numRxAntennas                    = gMmwMssMCB.numRxAntennas;
    modeToSave->adcStartTime                     = gMmwMssMCB.adcStartTime;
    modeToSave->rangeStep                        = gMmwMssMCB.rangeStep;
    modeToSave->startFreq                        = gMmwMssMCB.startFreq;
    modeToSave->chirpSlope                       = gMmwMssMCB.chirpSlope;
    modeToSave->adcSamplingRate                  = gMmwMssMCB.adcSamplingRate;
    modeToSave->burstPeriod                      = gMmwMssMCB.burstPeriod;
    modeToSave->numRangeBins                     = gMmwMssMCB.numRangeBins;
    modeToSave->numDopplerBins                   = gMmwMssMCB.numDopplerBins;
    modeToSave->lowPowerMode                     = gMmwMssMCB.lowPowerMode;
    modeToSave->isBpmEnabled                     = gMmwMssMCB.isBpmEnabled;
    modeToSave->rangeStep                        = gMmwMssMCB.rangeStep;
    modeToSave->isMotionPresenceDpuEnabled       = gMmwMssMCB.isMotionPresenceDpuEnabled;
    modeToSave->factoryCalCfg                    = gMmwMssMCB.factoryCalCfg;
    modeToSave->uDopProcOutParams                = gMmwMssMCB.uDopProcOutParams;
    modeToSave->angleDimension                   = gMmwMssMCB.angleDimension;
    modeToSave->minVelocityToInclude             = gMmwMssMCB.minVelocityToInclude;
    modeToSave->diffAcrossFramesEnable           = gMmwMssMCB.diffAcrossFramesEnable;
    modeToSave->timeBetweenPowerMeasurementsMsec = gMmwMssMCB.timeBetweenPowerMeasurementsMsec;
    modeToSave->rangeCompCfg                     = gMmwMssMCB.rangeCompCfg;
    modeToSave->singlePointDetectionOnFoVEdge    = gMmwMssMCB.singlePointDetectionOnFoVEdge;

#ifdef STEERING_VECTORS_ENABLED
    modeToSave->steeringVecCorrCfg = gMmwMssMCB.steeringVecCorrCfg;
    modeToSave->guiMonDebugSel     = gMmwMssMCB.guiMonDebugSel;
#endif
}

void mmwDemo_loadMode(MmwDemo_MSS_MCB *modeToLoad)
{
    // only save the top 2 variables here because we use c_MiscCtrl later in the code
    gMmwMssMCB.channelCfg.h_RxChCtrlBitMask     = modeToLoad->channelCfg.h_RxChCtrlBitMask;
    gMmwMssMCB.channelCfg.h_TxChCtrlBitMask     = modeToLoad->channelCfg.h_TxChCtrlBitMask;
    gMmwMssMCB.frameCfg                         = modeToLoad->frameCfg;
    gMmwMssMCB.profileComCfg                    = modeToLoad->profileComCfg;
    gMmwMssMCB.profileTimeCfg                   = modeToLoad->profileTimeCfg;
    gMmwMssMCB.sigProcChainCfg                  = modeToLoad->sigProcChainCfg;
    gMmwMssMCB.trackerCfg                       = modeToLoad->trackerCfg;
    gMmwMssMCB.microDopplerCliCfg               = modeToLoad->microDopplerCliCfg;
    gMmwMssMCB.microDopplerClassifierCliCfg     = modeToLoad->microDopplerClassifierCliCfg;
    gMmwMssMCB.cfarCfg                          = modeToLoad->cfarCfg;
    gMmwMssMCB.fovCfg                           = modeToLoad->fovCfg;
    gMmwMssMCB.rangeSelCfg                      = modeToLoad->rangeSelCfg;
    gMmwMssMCB.staticClutterRemovalEnable       = modeToLoad->staticClutterRemovalEnable;
    gMmwMssMCB.guiMonSel                        = modeToLoad->guiMonSel;
    gMmwMssMCB.majorStateParamCfg               = modeToLoad->majorStateParamCfg;
    gMmwMssMCB.minorStateParamCfg               = modeToLoad->minorStateParamCfg;
    gMmwMssMCB.clusterParamCfg                  = modeToLoad->clusterParamCfg;
    gMmwMssMCB.sceneryParams                    = modeToLoad->sceneryParams;
    gMmwMssMCB.fecTxclpcCalCmd                  = modeToLoad->fecTxclpcCalCmd;
    gMmwMssMCB.sigProcChainCfg                  = modeToLoad->sigProcChainCfg;
    gMmwMssMCB.profileSwitchCfg                 = modeToLoad->profileSwitchCfg;
    gMmwMssMCB.dpcZones                         = modeToLoad->dpcZones;
    gMmwMssMCB.compRxChannelBiasCfg             = modeToLoad->compRxChannelBiasCfg;
    gMmwMssMCB.numTxAntennas                    = modeToLoad->numTxAntennas;
    gMmwMssMCB.numRxAntennas                    = modeToLoad->numRxAntennas;
    gMmwMssMCB.adcStartTime                     = modeToLoad->adcStartTime;
    gMmwMssMCB.rangeStep                        = modeToLoad->rangeStep;
    gMmwMssMCB.startFreq                        = modeToLoad->startFreq;
    gMmwMssMCB.chirpSlope                       = modeToLoad->chirpSlope;
    gMmwMssMCB.adcSamplingRate                  = modeToLoad->adcSamplingRate;
    gMmwMssMCB.burstPeriod                      = modeToLoad->burstPeriod;
    gMmwMssMCB.numRangeBins                     = modeToLoad->numRangeBins;
    gMmwMssMCB.numDopplerBins                   = modeToLoad->numDopplerBins;
    gMmwMssMCB.lowPowerMode                     = modeToLoad->lowPowerMode;
    gMmwMssMCB.isBpmEnabled                     = modeToLoad->isBpmEnabled;
    gMmwMssMCB.rangeStep                        = modeToLoad->rangeStep;
    gMmwMssMCB.isMotionPresenceDpuEnabled       = modeToLoad->isMotionPresenceDpuEnabled;
    gMmwMssMCB.factoryCalCfg                    = modeToLoad->factoryCalCfg;
    gMmwMssMCB.uDopProcOutParams                = modeToLoad->uDopProcOutParams;
    gMmwMssMCB.angleDimension                   = modeToLoad->angleDimension;
    gMmwMssMCB.minVelocityToInclude             = modeToLoad->minVelocityToInclude;
    gMmwMssMCB.diffAcrossFramesEnable           = modeToLoad->diffAcrossFramesEnable;
    gMmwMssMCB.timeBetweenPowerMeasurementsMsec = modeToLoad->timeBetweenPowerMeasurementsMsec;
    gMmwMssMCB.rangeCompCfg                     = modeToLoad->rangeCompCfg;
    gMmwMssMCB.singlePointDetectionOnFoVEdge    = modeToLoad->singlePointDetectionOnFoVEdge;

#ifdef STEERING_VECTORS_ENABLED
    gMmwMssMCB.steeringVecCorrCfg = modeToLoad->steeringVecCorrCfg;
    gMmwMssMCB.guiMonDebugSel     = modeToLoad->guiMonDebugSel;
#endif
}

/**
 *  @b Description
 *  @n
 *    Function to implement the state machine to monitor the presence detect
 *    or tracking states and enable profile switching based on the user programmed thresholds
 */
void mmwDemo_ProfileSwitchStateMachine()
{
    int16_t i     = 0;
    int16_t state = 0;
    // If motion is detected in any of the zones, set state = 1
    for (i = 0; i < ceil(gMmwMssMCB.sceneryParams.numVirtualZones / 4.0); i++)
    {
        if (*(gMmwMssMCB.dpcZoneState + ((i + 1) * sizeof(uint8_t))))
        {
            state = 1;
            break;
        }
    }
#if defined(STAY_IN_FIRST_PASS_MODE) || defined(STAY_IN_SECOND_PASS_MODE) || defined(STAY_IN_THIRD_PASS_MODE) // If we're measuring the power consumption, stay only in the same mode
    gMmwMssMCB.modeSwitchVars.nextState = gMmwMssMCB.modeSwitchVars.currentState;
#else
    if (gMmwMssMCB.modeSwitchVars.currentState == 0) // If current state is mode 1
    {
        // if motion is detected in any zone and there have been enough counts of motion and it's past the first 10 frames, set the presence detect flag and reset the counter
        if (state && gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp >= gMmwMssMCB.profileSwitchCfg.numFramesForMode1toMode2 && gMmwMssMCB.stats.frameStartIntCounter > FIRST_TEN_FRAMES)
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp = 0;
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown = 0;
            gMmwMssMCB.modeSwitchVars.nextState = 1;
        }
        // if motion is detected but not enough times to switch to mode 2, increment the counter
        else if (state && gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp < gMmwMssMCB.profileSwitchCfg.numFramesForMode1toMode2)
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp += 1;
            gMmwMssMCB.modeSwitchVars.nextState = 0;
        }
        // if no motion is detected, reset the motion detected counter
        else
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp = 0;
            gMmwMssMCB.modeSwitchVars.nextState = 0;
        }
    }
    // If current state is mode 2
    else if (gMmwMssMCB.modeSwitchVars.currentState == 1)
    {
        // If no motion is detected in any zone and there have been enough counts of no motion, set the no presence detected flag and reset the counter
        if (!state && gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown >= gMmwMssMCB.profileSwitchCfg.numFramesForMode2toMode1)
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp = 0;
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown = 0;
            gMmwMssMCB.modeSwitchVars.nextState = 0;
        }
        // If no motion is detected but not enough times to switch back to mode 1, increment the down counter, reset the up counter
        else if (!state && gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown < gMmwMssMCB.profileSwitchCfg.numFramesForMode2toMode1)
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown += 1;
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp = 0;
            gMmwMssMCB.modeSwitchVars.nextState = 1;
        }
        // If motion is detected but not enough times to switch up to mode 3, increment the up counter, reset the down counter
        else if (state && gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp < gMmwMssMCB.profileSwitchCfg.numFramesForMode2toMode3)
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp += 1;
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown = 0;
            gMmwMssMCB.modeSwitchVars.nextState = 1;
        }
        else // If motion is detected enough times to switch to mode 3, change to mode 3 and reset the counters
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp = 0;
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown = 0;
            gMmwMssMCB.modeSwitchVars.nextState = 2;
        }
    }
    else // If current state is mode 3
    {
        // If no motion is detected in any zone and there have been enough counts of no motion,
        // set the no presence detected flag, turn off the camera and reset the counters
        if (!state && gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown >= gMmwMssMCB.profileSwitchCfg.numFramesForMode3toMode1)
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown = 0;
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterUp = 0;
            gMmwMssMCB.modeSwitchVars.nextState = 0;
            gMmwMssMCB.modeSwitchVars.cameraOn = 0;
        }
        // If no motion is detected but not enough times to switch back to mode 1, increment the down counter
        else if (!state && gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown < gMmwMssMCB.profileSwitchCfg.numFramesForMode3toMode1)
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown += 1;
            gMmwMssMCB.modeSwitchVars.nextState = 2;
        }
        // If motion is detected, reset the modeSwitchCounterDown counter and
        // set the cameraOn variable to indicate that the video camera should turn on
        else if (state)
        {
            gMmwMssMCB.modeSwitchVars.modeSwitchCounterDown = 0;
            gMmwMssMCB.modeSwitchVars.nextState = 2;
            gMmwMssMCB.modeSwitchVars.cameraOn = 1;
        }
    }
#endif
}

void profileSwitch_change_modes_after_deepsleep()
{

    /* If power switching is enabled and presence has been detected in first pass mode, change to second pass mode*/
    if (gMmwMssMCB.profileSwitchCfg.switchCfgEnable == 1 && gMmwMssMCB.modeSwitchVars.nextState == 1 && gMmwMssMCB.modeSwitchVars.currentState == 0)
    {
        mmwDemo_switchFromFirstPassToSecondPass();
        gMmwMssMCB.oneTimeConfigDone                    = 0;
        gMmwMssMCB.frmCntrModNumFramesPerMinorMot       = 0;
        gMmwMssMCB.modeSwitchVars.newChirpingParameters = 1;
    }
    /* If power switching is enabled and no presence has been detected in second pass mode, change to first pass mode*/
    else if (gMmwMssMCB.profileSwitchCfg.switchCfgEnable == 1 && gMmwMssMCB.modeSwitchVars.nextState == 0 && gMmwMssMCB.modeSwitchVars.currentState == 1)
    {
        mmwDemo_switchFromSecondPassToFirstPass();
        gMmwMssMCB.oneTimeConfigDone                    = 0;
        gMmwMssMCB.frmCntrModNumFramesPerMinorMot       = 0;
        gMmwMssMCB.modeSwitchVars.newChirpingParameters = 1;
    }
    /* If power switching is enabled and presence has been detected in second pass mode, change to third pass mode*/
    else if (gMmwMssMCB.profileSwitchCfg.switchCfgEnable == 1 && gMmwMssMCB.modeSwitchVars.nextState == 2 && gMmwMssMCB.modeSwitchVars.currentState == 1)
    {
        mmwDemo_switchFromSecondPassToThirdPass();
        gMmwMssMCB.oneTimeConfigDone                    = 0;
        gMmwMssMCB.frmCntrModNumFramesPerMinorMot       = 0;
        gMmwMssMCB.modeSwitchVars.newChirpingParameters = 1;
    }
    /* If power switching is enabled and no presence has been detected in third pass mode, change to first pass mode*/
    else if (gMmwMssMCB.profileSwitchCfg.switchCfgEnable == 1 && gMmwMssMCB.modeSwitchVars.nextState == 0 && gMmwMssMCB.modeSwitchVars.currentState == 2)
    {
        mmwDemo_switchFromThirdPassToFirstPass();
        gMmwMssMCB.oneTimeConfigDone                    = 0;
        gMmwMssMCB.frmCntrModNumFramesPerMinorMot       = 0;
        gMmwMssMCB.modeSwitchVars.newChirpingParameters = 1;
    }
    else
    {
        gMmwMssMCB.modeSwitchVars.newChirpingParameters = 0;
    }

    // Transition the state machine to the next state
    gMmwMssMCB.modeSwitchVars.currentState = gMmwMssMCB.modeSwitchVars.nextState;
}

#endif
