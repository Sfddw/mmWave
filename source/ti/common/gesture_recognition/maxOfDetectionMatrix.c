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

/**************************************************************************
 *************************** Include Files ********************************
 **************************************************************************/

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <assert.h>

/* Include files from drivers and datapath */
#include <kernel/dpl/SemaphoreP.h>
#include <datapath/dpedma/v0/dpedmahwa.h>
#include <datapath/dpedma/v0/dpedma.h>
#include <drivers/hwa/v0/hwa.h>
#include <datapath/dpu/rangeproc/v0/rangeprochwa.h>
#include <datapath/dpu/dopplerproc/v0/dopplerprochwa.h>
#include <datapath/dpu/aoaproc/v0/aoaprochwa.h>

/* Include files from local header files used in the demo */
#include "mmw_res.h"
#include "gesture_recognition.h"
#include "ti_drivers_open_close.h"

extern MmwDemo_MSS_MCB gMmwMssMCB;
HWA_Handle             hwaHandle;

/* Semaphores for param done and HWA done */
SemaphoreP_Object hwaParamDoneHandlemaxDetmatrix;
SemaphoreP_Object hwaDoneHandlemaxDetmatrix;
uint32_t          paramSetStartIdxMax;

/**
 *  @b Description
 *  @n
 *      HWA processing completion call back function of max of detection matrix.
 *
 *  @param[in] paramset            - DPU obj
 *  @param[in] Semaphore (arg)     - Semaphore config
 *
 *  \ingroup    DPU_AOAPROC_INTERNAL_FUNCTION
 *
 *  @retval error code.
 */
void HWA_ParamSetISR_Callback_DetMatrix(uint32_t paramSet, void *arg)
{
    if (arg != NULL)
    {
        SemaphoreP_post((SemaphoreP_Object *)arg);
    }
}
/**
 *  @b Description
 *  @n
 *      HWA paramset completion call back function of max of detection matrix.
 *
 *  @param[in] paramset            - DPU obj
 *  @param[in] Semaphore (arg)     - Semaphore config
 *
 *  \ingroup    DPU_AOAPROC_INTERNAL_FUNCTION
 *
 *  @retval error code.
 */
void HWA_DoneISR_Callback_DetMatrix(void *arg)
{
    if (arg != NULL)
    {
        SemaphoreP_post((SemaphoreP_Object *)arg);
    }
}

/**
 *  @b Description
 *  @n
 *      Configures HWA/EDMA for finding the max of Detection Matrix.
 *
 *  \ingroup    DPU_OBJDET_INTERNAL_FUNCTION
 *
 *  @retval error code.
 */

int32_t maxOfDetectionMatrix_config()
{
    HWA_ParamConfig     hwaParamCfg;
    HWA_InterruptConfig paramISRConfig;
    // uint32_t                paramsetIdx = DPU_RANGEPROCHWA_NUM_HWA_PARAM_SETS/2+DPU_DOPPLERPROCHWA_MAX_NUM_HWA_PARAMSET + DPU_AOAPROCHWA_MAX_NUM_HWA_PARAMSET;
    uint32_t           paramsetIdx = gMmwMssMCB.numUsedHwaParamSets;
    int32_t            retVal      = 0U;
    DPEDMA_syncABCfg   syncABCfg;
    DPEDMA_ChanCfg     maxDetMatrixEDMA;
    DPEDMA_ChainingCfg chainingCfg;
#ifdef LOWPOWER_DEMO
    uint32_t numDopplerBinsConsidered = gMmwMssMCB.numDopplerBins - 2 * NUM_ZERO_DOPPLER_BINS - 3; // Takes into account the number of Doppler bins considered after zeroing out
#else
    uint32_t numDopplerBinsConsidered = gMmwMssMCB.numDopplerBins - 2 * NUM_ZERO_DOPPLER_BINS - 1; // Takes into account the number of Doppler bins considered after zeroing out
#endif
    uint32_t numRangeBinsConsidered = gMmwMssMCB.sigProcChainCfg.maxNumRangeBins - gMmwMssMCB.sigProcChainCfg.minNumRangeBins;
    uint8_t  iterationOfData        = ceil((numRangeBinsConsidered * numDopplerBinsConsidered * 1.0) / (CSL_APP_HWA_BANK_SIZE / 4));

    paramSetStartIdxMax = paramsetIdx;

    // Construct Semaphore for pending till the paramset is over and HWA done callback
    retVal = SemaphoreP_constructBinary(&hwaParamDoneHandlemaxDetmatrix, 0);
    if (retVal != SystemP_SUCCESS)
    {
        goto exit;
    }
    // Construct Semaphore for pending till the paramset is over
    retVal = SemaphoreP_constructBinary(&hwaDoneHandlemaxDetmatrix, 0);
    if (retVal != SystemP_SUCCESS)
    {
        goto exit;
    }

    memset(&hwaParamCfg, 0, sizeof(hwaParamCfg));
    /****** Paramset to find the max of detection matrix ******/
    hwaParamCfg.triggerMode             = HWA_TRIG_MODE_SOFTWARE;
    hwaParamCfg.accelMode               = HWA_ACCELMODE_FFT;
    hwaParamCfg.source.srcAddr          = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK0_BASE); // MEM BANK M0
    hwaParamCfg.source.srcAcnt          = (numRangeBinsConsidered / iterationOfData) * numDopplerBinsConsidered - 1; // size in samples - 1
    hwaParamCfg.source.srcAIdx          = sizeof(uint32_t);
    hwaParamCfg.source.srcBcnt          = 1 - 1;
    hwaParamCfg.source.srcBIdx          = 0;
    hwaParamCfg.source.srcShift         = 0;
    hwaParamCfg.source.srcCircShiftWrap = 0;
    hwaParamCfg.source.srcRealComplex   = HWA_SAMPLES_FORMAT_REAL; // real data
    hwaParamCfg.source.srcWidth         = HWA_SAMPLES_WIDTH_32BIT;
    hwaParamCfg.source.srcSign          = HWA_SAMPLES_UNSIGNED;
    hwaParamCfg.source.srcConjugate     = 0; // no conjugate
    hwaParamCfg.source.srcScale         = 0;
    hwaParamCfg.source.bpmEnable        = 0;
    hwaParamCfg.source.bpmPhase         = 0;

    hwaParamCfg.dest.dstAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK3_BASE); // MEM BANK M1
    hwaParamCfg.dest.dstAcnt        = 1 - 1; // Fixed for max statistics
    hwaParamCfg.dest.dstRealComplex = HWA_SAMPLES_FORMAT_COMPLEX; // Fixed for max statistics
    hwaParamCfg.dest.dstAIdx        = 8; // Fixed for max statistics
    hwaParamCfg.dest.dstBIdx        = 8; // Fixed for max statistics
    hwaParamCfg.dest.dstWidth       = HWA_SAMPLES_WIDTH_32BIT; // Fixed for max statistics
    hwaParamCfg.dest.dstScale       = 8; // Fixed for max statistics
    hwaParamCfg.dest.dstSign        = HWA_SAMPLES_UNSIGNED; // Fixed for max statistics
    hwaParamCfg.dest.dstConjugate   = 0; // no conjugate
    hwaParamCfg.dest.dstSkipInit    = 0;

    hwaParamCfg.accelModeArgs.fftMode.fftEn            = 0;
    hwaParamCfg.accelModeArgs.fftMode.butterflyScaling = 0;
    hwaParamCfg.accelModeArgs.fftMode.interfZeroOutEn  = 0; // disabled
    hwaParamCfg.accelModeArgs.fftMode.magLogEn         = HWA_FFT_MODE_MAGNITUDE_LOG2_DISABLED;
    hwaParamCfg.accelModeArgs.fftMode.fftOutMode       = HWA_FFT_MODE_OUTPUT_MAX_STATS;

    hwaParamCfg.complexMultiply.mode = HWA_COMPLEX_MULTIPLY_MODE_DISABLE;
    retVal                           = HWA_configParamSet(hwaHandle,
                                paramsetIdx,
                                &hwaParamCfg,
                                NULL);
    if (retVal != 0)
    {
        goto exit;
    }

    /* Make sure DMA interrupt/trigger is disabled for this paramset*/
    retVal = HWA_disableParamSetInterrupt(hwaHandle,
                                          paramsetIdx,
                                          HWA_PARAMDONE_INTERRUPT_TYPE_DMA | HWA_PARAMDONE_INTERRUPT_TYPE_CPU);
    if (retVal != 0)
    {
        goto exit;
    }

    if (iterationOfData > 1)
    {
        ++paramsetIdx;
        memset(&hwaParamCfg, 0, sizeof(hwaParamCfg));
        /****** Paramset to find the max of detection matrix ******/
        hwaParamCfg.triggerMode             = HWA_TRIG_MODE_IMMEDIATE;
        hwaParamCfg.accelMode               = HWA_ACCELMODE_FFT;
        hwaParamCfg.source.srcAddr          = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK0_BASE) + (numRangeBinsConsidered / iterationOfData) * numDopplerBinsConsidered * sizeof(uint32_t); // MEM BANK M0 + offset
        hwaParamCfg.source.srcAcnt          = (numRangeBinsConsidered / iterationOfData + numRangeBinsConsidered % iterationOfData) * numDopplerBinsConsidered - 1; // size in samples - 1
        hwaParamCfg.source.srcAIdx          = sizeof(uint32_t);
        hwaParamCfg.source.srcBcnt          = 1 - 1;
        hwaParamCfg.source.srcBIdx          = 0;
        hwaParamCfg.source.srcShift         = 0;
        hwaParamCfg.source.srcCircShiftWrap = 0;
        hwaParamCfg.source.srcRealComplex   = HWA_SAMPLES_FORMAT_REAL; // real data
        hwaParamCfg.source.srcWidth         = HWA_SAMPLES_WIDTH_32BIT;
        hwaParamCfg.source.srcSign          = HWA_SAMPLES_UNSIGNED;
        hwaParamCfg.source.srcConjugate     = 0; // no conjugate
        hwaParamCfg.source.srcScale         = 0;
        hwaParamCfg.source.bpmEnable        = 0;
        hwaParamCfg.source.bpmPhase         = 0;

        hwaParamCfg.dest.dstAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK3_BASE) + 2 * sizeof(uint32_t); // MEM BANK M1
        hwaParamCfg.dest.dstAcnt        = 1 - 1; // Fixed for max statistics
        hwaParamCfg.dest.dstRealComplex = HWA_SAMPLES_FORMAT_COMPLEX; // Fixed for max statistics
        hwaParamCfg.dest.dstAIdx        = 8; // Fixed for max statistics
        hwaParamCfg.dest.dstBIdx        = 8; // Fixed for max statistics
        hwaParamCfg.dest.dstWidth       = HWA_SAMPLES_WIDTH_32BIT; // Fixed for max statistics
        hwaParamCfg.dest.dstScale       = 8; // Fixed for max statistics
        hwaParamCfg.dest.dstSign        = HWA_SAMPLES_UNSIGNED; // Fixed for max statistics
        hwaParamCfg.dest.dstConjugate   = 0; // no conjugate
        hwaParamCfg.dest.dstSkipInit    = 0;

        hwaParamCfg.accelModeArgs.fftMode.fftEn            = 0;
        hwaParamCfg.accelModeArgs.fftMode.butterflyScaling = 0;
        hwaParamCfg.accelModeArgs.fftMode.interfZeroOutEn  = 0; // disabled
        hwaParamCfg.accelModeArgs.fftMode.magLogEn         = HWA_FFT_MODE_MAGNITUDE_LOG2_DISABLED;
        hwaParamCfg.accelModeArgs.fftMode.fftOutMode       = HWA_FFT_MODE_OUTPUT_MAX_STATS;

        hwaParamCfg.complexMultiply.mode = HWA_COMPLEX_MULTIPLY_MODE_DISABLE;
        retVal                           = HWA_configParamSet(hwaHandle,
                                    paramsetIdx,
                                    &hwaParamCfg,
                                    NULL);
        if (retVal != 0)
        {
            goto exit;
        }
    }

    /* enable the CPU hookup to this paramset so that data for max of n points in detection matrix is copied out */
    paramISRConfig.interruptTypeFlag = HWA_PARAMDONE_INTERRUPT_TYPE_CPU;
    paramISRConfig.cpu.callbackFn    = HWA_ParamSetISR_Callback_DetMatrix;
    paramISRConfig.cpu.callbackArg   = (void *)&(hwaParamDoneHandlemaxDetmatrix);
    retVal                           = HWA_enableParamSetInterrupt(hwaHandle, paramsetIdx, &paramISRConfig);
    if (retVal != 0)
    {
        goto exit;
    }

    /* EDMA configuration */
    maxDetMatrixEDMA.channel       = DPC_OBJDET_MAX_DETMATRIX_EDMAIN_CH;
    maxDetMatrixEDMA.channelShadow = DPC_OBJDET_MAX_DETMATRIX_EDMAIN_SHADOW;
    maxDetMatrixEDMA.eventQueue    = DPC_OBJDET_MAX_DETMATRIX_EDMAIN_QUE;

    /*******************************************************************************************
     *    PROGRAM DMA channel to transfer detection matrix  to accelerator input buffer        *
     ********************************************************************************************/
    chainingCfg.chainingChan                  = maxDetMatrixEDMA.channel;
    chainingCfg.isIntermediateChainingEnabled = false;
    chainingCfg.isFinalChainingEnabled        = false;

#ifdef LOWPOWER_DEMO
    syncABCfg.srcAddress = (uint32_t)SOC_virtToPhy(&gMmwMssMCB.detMatrix.data[(NUM_ZERO_DOPPLER_BINS + 2 + gMmwMssMCB.sigProcChainCfg.minNumRangeBins * gMmwMssMCB.numDopplerBins) * sizeof(uint32_t)]);
#else
    syncABCfg.srcAddress              = (uint32_t)SOC_virtToPhy(&gMmwMssMCB.detMatrix.data[(NUM_ZERO_DOPPLER_BINS + gMmwMssMCB.sigProcChainCfg.minNumRangeBins * gMmwMssMCB.numDopplerBins) * sizeof(uint32_t)]);
#endif
    syncABCfg.destAddress = (uint32_t)(CSL_APP_HWA_DMA0_RAM_BANK0_BASE);
    syncABCfg.aCount      = sizeof(uint32_t) * numDopplerBinsConsidered;
    syncABCfg.bCount      = numRangeBinsConsidered;
    syncABCfg.cCount      = 1;
    syncABCfg.srcBIdx     = gMmwMssMCB.numDopplerBins * sizeof(uint32_t);
    syncABCfg.dstBIdx     = sizeof(uint32_t) * numDopplerBinsConsidered;
    syncABCfg.srcCIdx     = 0;
    syncABCfg.dstCIdx     = 0;

    retVal = DPEDMA_configSyncAB(gEdmaHandle[0],
                                 &maxDetMatrixEDMA,
                                 &chainingCfg,
                                 &syncABCfg,
                                 false, // isEventTriggered
                                 false, // isIntermediateTransferCompletionEnabled
                                 true, // isTransferCompletionEnabled
                                 NULL, // transferCompletionCallbackFxn
                                 NULL, // transferCompletionCallbackFxnArg
                                 NULL);

    if (retVal != SystemP_SUCCESS)
    {
        goto exit;
    }

    gMmwMssMCB.numUsedHwaParamSets = paramsetIdx + 1;

exit:
    return (retVal);
}

/**
 *  @b Description
 *  @n
 *      Copies the data out after finding the max of detection matrix and zeros the location of max before finding the next max value
 *
 *  \ingroup    DPU_OBJDET_INTERNAL_FUNCTION
 *
 *  @retval error code.
 */
void maxOfDetectionMatrix_copyDataOut()
{
    uint32_t maxValIndex = 0, *maxValIndexAddress, *maxValInputAddress;
    uint16_t rangeIdx, dopplerIdx;
#ifdef LOWPOWER_DEMO
    uint32_t numDopplerBinsConsidered = gMmwMssMCB.numDopplerBins - 2 * NUM_ZERO_DOPPLER_BINS - 3; // Takes into account the number of Doppler bins considered after zeroing out
#else
    uint32_t numDopplerBinsConsidered = gMmwMssMCB.numDopplerBins - 2 * NUM_ZERO_DOPPLER_BINS - 1; // Takes into account the number of Doppler bins considered after zeroing out
#endif
    uint8_t iterationOfData = ceil(((gMmwMssMCB.sigProcChainCfg.maxNumRangeBins - gMmwMssMCB.sigProcChainCfg.minNumRangeBins) * numDopplerBinsConsidered * 1.0) / (CSL_APP_HWA_BANK_SIZE / 4));

    maxValIndexAddress = (uint32_t *)CSL_APP_HWA_DMA0_RAM_BANK3_BASE;
    maxValInputAddress = (uint32_t *)CSL_APP_HWA_DMA0_RAM_BANK0_BASE;
    /* This is now done for the case of 2 max values considering (limitation of Acnt of HWA) detection matrix to be (64 x 128)/4096 = 2. But can be extended for upto 4-values */
    if (iterationOfData == 2)
    {
        if (maxValIndexAddress[1] > maxValIndexAddress[3])
        {
            maxValIndex                                                                                             = maxValIndexAddress[0] + gMmwMssMCB.sigProcChainCfg.minNumRangeBins * numDopplerBinsConsidered;
            maxValInputAddress[maxValIndex - gMmwMssMCB.sigProcChainCfg.minNumRangeBins * numDopplerBinsConsidered] = 0x0; // zero out the max value in the HWA input bank buffer
        }
        else
        {
            maxValIndex                     = maxValIndexAddress[2] + ((gMmwMssMCB.sigProcChainCfg.maxNumRangeBins - gMmwMssMCB.sigProcChainCfg.minNumRangeBins) / iterationOfData) * numDopplerBinsConsidered;
            maxValInputAddress[maxValIndex] = 0x0;
        }
    }
    else if (iterationOfData == 1)
    {
        maxValIndex                                                                                             = maxValIndexAddress[0] + gMmwMssMCB.sigProcChainCfg.minNumRangeBins * numDopplerBinsConsidered;
        maxValInputAddress[maxValIndex - gMmwMssMCB.sigProcChainCfg.minNumRangeBins * numDopplerBinsConsidered] = 0x0; // zero out the max value in the HWA input bank buffer
    }

    rangeIdx   = ceil((maxValIndex * 1.0 + 1) / numDopplerBinsConsidered) - 1;
    dopplerIdx = ((maxValIndex + 1) % numDopplerBinsConsidered) - 1 + NUM_ZERO_DOPPLER_BINS;
#ifdef LOWPOWER_DEMO
    if (dopplerIdx < NUM_ZERO_DOPPLER_BINS)
        dopplerIdx = dopplerIdx + numDopplerBinsConsidered + 2;
    else
        dopplerIdx = dopplerIdx + 2;
#else
    if (dopplerIdx < NUM_ZERO_DOPPLER_BINS)
        dopplerIdx = dopplerIdx + numDopplerBinsConsidered;
#endif

    // The below three arrays will be used by the AoAProc DPU for further processing
    gMmwMssMCB.range_idx[rangeIdx]                                                                                                    = rangeIdx;
    gMmwMssMCB.angle_idx_doppler_count[rangeIdx]                                                                                      = gMmwMssMCB.angle_idx_doppler_count[rangeIdx] + 1;
    gMmwMssMCB.doppler_idx_arr[rangeIdx * gMmwMssMCB.sigProcChainCfg.maxNumPoints + gMmwMssMCB.angle_idx_doppler_count[rangeIdx] - 1] = dopplerIdx;
}
/**
 *  @b Description
 *  @n
 *      Configures common config HWA for finding the max of Detection Matrix.
 *
 *  \ingroup    DPU_OBJDET_INTERNAL_FUNCTION
 *
 *  @retval error code.
 */
int32_t maxOfDetectionMatrix_HWACommonConfig()
{
    HWA_CommonConfig hwaCommonConfig;
    int32_t          retVal = 0;
#ifdef LOWPOWER_DEMO
    uint32_t numDopplerBinsConsidered = gMmwMssMCB.numDopplerBins - 2 * NUM_ZERO_DOPPLER_BINS - 3; // Takes into account the number of Doppler bins considered after zeroing out
#else
    uint32_t numDopplerBinsConsidered = gMmwMssMCB.numDopplerBins - 2 * NUM_ZERO_DOPPLER_BINS - 1; // Takes into account the number of Doppler bins considered after zeroing out
#endif
    uint8_t iterationOfData = ceil(((gMmwMssMCB.sigProcChainCfg.maxNumRangeBins - gMmwMssMCB.sigProcChainCfg.minNumRangeBins) * numDopplerBinsConsidered * 1.0) / (CSL_APP_HWA_BANK_SIZE / 4));

    // Reset the values of arrays where the rangeIdx, dopplerIdx etc are stored
    memset(gMmwMssMCB.rangeGatesCount, 0, sizeof(uint16_t));
    memset(gMmwMssMCB.angle_idx_doppler_count_arr, 0, gMmwMssMCB.numRangeBins * sizeof(uint16_t));
    memset(gMmwMssMCB.angle_idx_doppler_count, 0, gMmwMssMCB.numRangeBins * sizeof(uint16_t));
    memset(gMmwMssMCB.range_idx_arr, 0, gMmwMssMCB.numRangeBins * sizeof(uint16_t));
    memset(gMmwMssMCB.range_idx, 0, gMmwMssMCB.numRangeBins * sizeof(uint16_t));
    memset(gMmwMssMCB.doppler_idx_arr, 0, gMmwMssMCB.numRangeBins * gMmwMssMCB.sigProcChainCfg.maxNumPoints * sizeof(uint16_t));
    memset(gMmwMssMCB.elev_idx, 0, gMmwMssMCB.sigProcChainCfg.maxNumPoints * sizeof(int16_t));
    memset(gMmwMssMCB.azim_idx, 0, gMmwMssMCB.sigProcChainCfg.maxNumPoints * sizeof(int16_t));
    memset(gMmwMssMCB.maxVal_elev_azim, 0, gMmwMssMCB.sigProcChainCfg.maxNumPoints * sizeof(uint32_t));

    /**********************************************/
    /* ENABLE NUMLOOPS DONE INTERRUPT FROM HWA */
    /**********************************************/
    retVal = HWA_enableDoneInterrupt(hwaHandle,
                                     HWA_DoneISR_Callback_DetMatrix,
                                     (void *)&(hwaDoneHandlemaxDetmatrix));
    if (retVal != 0)
    {
        goto exit;
    }

    /***********************/
    /* HWA COMMON CONFIG   */
    /***********************/
    memset((void *)&hwaCommonConfig, 0, sizeof(HWA_CommonConfig));

    /* Config Common Registers */
    hwaCommonConfig.configMask =
        HWA_COMMONCONFIG_MASK_NUMLOOPS |
        HWA_COMMONCONFIG_MASK_PARAMSTARTIDX |
        HWA_COMMONCONFIG_MASK_PARAMSTOPIDX |
        HWA_COMMONCONFIG_MASK_FFT1DENABLE |
        HWA_COMMONCONFIG_MASK_INTERFERENCETHRESHOLD;

    hwaCommonConfig.numLoops = gMmwMssMCB.sigProcChainCfg.maxNumPoints;
    // hwaCommonConfig.paramStartIdx = DPU_RANGEPROCHWA_NUM_HWA_PARAM_SETS/2+DPU_DOPPLERPROCHWA_MAX_NUM_HWA_PARAMSET + DPU_AOAPROCHWA_MAX_NUM_HWA_PARAMSET;
    hwaCommonConfig.paramStartIdx = paramSetStartIdxMax;
    if (iterationOfData == 1)
        hwaCommonConfig.paramStopIdx = paramSetStartIdxMax;
    else
        hwaCommonConfig.paramStopIdx = paramSetStartIdxMax + 1;
    hwaCommonConfig.fftConfig.fft1DEnable           = HWA_FEATURE_BIT_DISABLE;
    hwaCommonConfig.fftConfig.interferenceThreshold = 0xFFFFFF;

    retVal = HWA_configCommon(hwaHandle, &hwaCommonConfig);
    if (retVal != 0)
    {
        goto exit;
    }

    /* Enable the HWA */
    retVal = HWA_enable(hwaHandle, 1);
    if (retVal != 0)
    {
        goto exit;
    }

exit:
    return retVal;
}
