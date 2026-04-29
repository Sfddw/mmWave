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

#define NUM_PARAMSETS_MINORMOTION 4

extern uint8_t         DPC_ObjDet_HwaDmaTrigSrcChanPoolAlloc(HwaDmaTrigChanPoolObj *pool);
extern MmwDemo_MSS_MCB gMmwMssMCB;
HWA_Handle             hwaHandle;
SemaphoreP_Object      hwaDoneMinorMotCalc;
uint32_t               paramsetStartIdxMinor;

/**
 *  @b Description
 *  @n
 *      HWA paramset completion callback function of minor motion calculation.
 *
 *  @param[in] paramset            - DPU obj
 *  @param[in] Semaphore (arg)     - Semaphore config
 *
 *  \ingroup    DPU_OBJDET_INTERNAL_FUNCTION
 *
 *  @retval error code.
 */
void HWA_DoneISR_Callback_MinorMotCalc(void *arg)
{
    if (arg != NULL)
    {
        SemaphoreP_post((SemaphoreP_Object *)arg);
    }
}

/**
 *  @b Description
 *  @n
 *      Calculates range and doppler index for getting ready for AoAProc.
 *
 *  \ingroup    DPU_OBJDET_INTERNAL_FUNCTION
 *
 *  @retval error code.
 */
void rangeDoppMinorCalc_forAoA(uint8_t numPointsDetected)
{

    uint8_t  i, rangeIdx;
    int8_t   dopplerIdx;
    uint8_t *rangeVals   = (uint8_t *)(CSL_APP_HWA_DMA0_RAM_BANK2_BASE + 0x4);
    uint8_t *dopplerVals = (uint8_t *)(CSL_APP_HWA_DMA0_RAM_BANK1_BASE + gMmwMssMCB.numRangeBins * sizeof(uint64_t)); // Getting the peak value index from the MAX_INDEX HWA register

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

    for (i = 0; i < numPointsDetected; ++i)
    {
        rangeIdx = *(rangeVals + i * sizeof(uint64_t));
        // dopplerIdx = *(dopplerVals+i*sizeof(uint64_t));
        dopplerIdx                                                                                                                        = *(dopplerVals);
        gMmwMssMCB.range_idx[rangeIdx]                                                                                                    = rangeIdx;
        gMmwMssMCB.angle_idx_doppler_count[rangeIdx]                                                                                      = gMmwMssMCB.angle_idx_doppler_count[rangeIdx] + 1;
        gMmwMssMCB.doppler_idx_arr[rangeIdx * gMmwMssMCB.sigProcChainCfg.maxNumPoints + gMmwMssMCB.angle_idx_doppler_count[rangeIdx] - 1] = dopplerIdx + 1;

        gMmwMssMCB.detRngDopListMinor[i].rangeIdx = rangeIdx;
        gMmwMssMCB.detRngDopListMinor[i].range    = rangeIdx * gMmwMssMCB.range_step;
        if (dopplerIdx > (gMmwMssMCB.numDopplerBinsMinorMot / 2))
        {
            gMmwMssMCB.detRngDopListMinor[i].dopplerIdx = dopplerIdx + 1 - gMmwMssMCB.numDopplerBinsMinorMot;
        }
        else
        {
            gMmwMssMCB.detRngDopListMinor[i].dopplerIdx = dopplerIdx + 1;
        }

        gMmwMssMCB.detRngDopListMinor[i].doppler = gMmwMssMCB.detRngDopListMinor[i].dopplerIdx * gMmwMssMCB.doppler_step;
    }
}


/**
 *  @b Description
 *  @n
 *      Configures HWA/EDMA for calculating the Minor motion range and doppler value.
 *
 *  \ingroup    DPU_OBJDET_INTERNAL_FUNCTION
 *
 *  @retval error code.
 */

int32_t minorMotionRangeDopp_config()
{
    HWA_ParamConfig    hwaParamCfg;
    uint32_t           paramsetIdx = gMmwMssMCB.numUsedHwaParamSets;
    int32_t            retVal      = 0U;
    DPEDMA_syncABCfg   syncABCfg;
    DPEDMA_ChanCfg     minorMotCalcEDMA, minorMotFormEDMA;
    DPEDMA_ChainingCfg chainingCfg;
    DPEDMA_ChanCfg     minorMotCalcEDMAHotSig;

    uint8_t detMatrixElemLenInBytes = sizeof(uint32_t); // Cahnge here if its 16b detection matrix

    paramsetStartIdxMinor = paramsetIdx;

    uint8_t cfarMaxNumDetPointsMinorMot = gMmwMssMCB.sigProcChainCfg.maxNumPoints - 14; // Restricting to 10 points for accomodating the frame time

    // Construct Semaphore for pending till the paramsets are over
    retVal = SemaphoreP_constructBinary(&hwaDoneMinorMotCalc, 0);
    if (retVal != SystemP_SUCCESS)
    {
        goto exit;
    }

    uint8_t dmaTrigSrc = DPC_ObjDet_HwaDmaTrigSrcChanPoolAlloc(&gMmwMssMCB.HwaDmaChanPoolObj);

    memset(&hwaParamCfg, 0, sizeof(hwaParamCfg));
    /****** Paramset to find the sum across doppler bins (minor motion) ******/
    hwaParamCfg.triggerMode           = HWA_TRIG_MODE_DMA;
    hwaParamCfg.dmaTriggerSrc         = dmaTrigSrc;
    hwaParamCfg.accelMode             = HWA_ACCELMODE_FFT;
    hwaParamCfg.source.srcAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK0_BASE); // MEM BANK M0
    hwaParamCfg.source.srcAcnt        = gMmwMssMCB.numDopplerBinsMinorMot - 2; // size in samples - 1
    hwaParamCfg.source.srcAIdx        = detMatrixElemLenInBytes;
    hwaParamCfg.source.srcBcnt        = gMmwMssMCB.numRangeBins - 1;
    hwaParamCfg.source.srcBIdx        = (gMmwMssMCB.numDopplerBinsMinorMot - 1) * detMatrixElemLenInBytes;
    hwaParamCfg.source.srcRealComplex = HWA_SAMPLES_FORMAT_REAL; // real data
    hwaParamCfg.source.srcWidth       = HWA_SAMPLES_WIDTH_32BIT;
    hwaParamCfg.source.srcSign        = HWA_SAMPLES_UNSIGNED;
    hwaParamCfg.source.srcConjugate   = 0; // no conjugate
    hwaParamCfg.source.srcScale       = 0;

    hwaParamCfg.dest.dstAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK1_BASE); // MEM BANK M1
    hwaParamCfg.dest.dstAcnt        = 1 - 1; // Fixed for sum statistics
    hwaParamCfg.dest.dstRealComplex = HWA_SAMPLES_FORMAT_COMPLEX; // Fixed for sum statistics
    hwaParamCfg.dest.dstAIdx        = 8; // Fixed for sum statistics
    hwaParamCfg.dest.dstBIdx        = 8; // Fixed for sum statistics
    hwaParamCfg.dest.dstWidth       = HWA_SAMPLES_WIDTH_32BIT; // Fixed for sum statistics
    hwaParamCfg.dest.dstScale       = 8; // Fixed for sum statistics
    hwaParamCfg.dest.dstSign        = HWA_SAMPLES_UNSIGNED; // Fixed for sum statistics
    hwaParamCfg.dest.dstConjugate   = 0; // no conjugate
    hwaParamCfg.dest.dstSkipInit    = 0;

    hwaParamCfg.accelModeArgs.fftMode.fftEn            = 0;
    hwaParamCfg.accelModeArgs.fftMode.butterflyScaling = 0;
    hwaParamCfg.accelModeArgs.fftMode.interfZeroOutEn  = 0; // disabled
    hwaParamCfg.accelModeArgs.fftMode.magLogEn         = HWA_FFT_MODE_MAGNITUDE_LOG2_DISABLED;
    hwaParamCfg.accelModeArgs.fftMode.fftOutMode       = HWA_FFT_MODE_OUTPUT_SUM_STATS;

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

    ++paramsetIdx;
    memset(&hwaParamCfg, 0, sizeof(hwaParamCfg));
    /****** Paramset to find peak points using CFAR ******/
    hwaParamCfg.triggerMode           = HWA_TRIG_MODE_IMMEDIATE;
    hwaParamCfg.accelMode             = HWA_ACCELMODE_CFAR;
    hwaParamCfg.source.srcAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK1_BASE) + 0x4; // MEM BANK M1
    hwaParamCfg.source.srcAcnt        = gMmwMssMCB.numRangeBins - 1; // size in samples - 2 as we skip the range bin/doppler bin zero
    hwaParamCfg.source.srcAIdx        = 8;
    hwaParamCfg.source.srcBcnt        = 1 - 1; // As we have collapsed the doppler dimension
    hwaParamCfg.source.srcBIdx        = 0;
    hwaParamCfg.source.srcRealComplex = HWA_SAMPLES_FORMAT_REAL; // real data
    hwaParamCfg.source.srcWidth       = HWA_SAMPLES_WIDTH_32BIT;
    hwaParamCfg.source.srcSign        = HWA_SAMPLES_UNSIGNED;
    hwaParamCfg.source.srcConjugate   = 0; // no conjugate
    hwaParamCfg.source.srcScale       = 0;

    hwaParamCfg.dest.dstAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK2_BASE); // MEM BANK M2
    hwaParamCfg.dest.dstAcnt        = cfarMaxNumDetPointsMinorMot - 1; // Limiting the points based on frame time
    hwaParamCfg.dest.dstRealComplex = HWA_SAMPLES_FORMAT_COMPLEX; // Set as per recommendation
    hwaParamCfg.dest.dstAIdx        = 8; // 8 bytes per sample (contiguously placed)
    hwaParamCfg.dest.dstBIdx        = 0; // Don't Care
    hwaParamCfg.dest.dstWidth       = HWA_SAMPLES_WIDTH_32BIT; // 32-bit output
    hwaParamCfg.dest.dstScale       = 8; // Scaling at the output
    hwaParamCfg.dest.dstSign        = HWA_SAMPLES_SIGNED; // Set as per recommendation
    hwaParamCfg.dest.dstConjugate   = 0; // no conjugate
    hwaParamCfg.dest.dstSkipInit    = 0;

    hwaParamCfg.accelModeArgs.cfarMode.peakGroupEn          = gMmwMssMCB.cfarMinorCfg.peakGroupingEn;
    hwaParamCfg.accelModeArgs.cfarMode.operMode             = HWA_CFAR_OPER_MODE_MAG_INPUT_REAL;
    hwaParamCfg.accelModeArgs.cfarMode.numGuardCells        = gMmwMssMCB.cfarMinorCfg.guardLen;
    hwaParamCfg.accelModeArgs.cfarMode.nAvgDivFactor        = gMmwMssMCB.cfarMinorCfg.noiseDivShift;
    hwaParamCfg.accelModeArgs.cfarMode.nAvgMode             = gMmwMssMCB.cfarMinorCfg.averageMode;
    hwaParamCfg.accelModeArgs.cfarMode.numNoiseSamplesRight = gMmwMssMCB.cfarMinorCfg.winLen >> 1;
    hwaParamCfg.accelModeArgs.cfarMode.numNoiseSamplesLeft  = gMmwMssMCB.cfarMinorCfg.winLen >> 1;
    hwaParamCfg.accelModeArgs.cfarMode.outputMode           = HWA_CFAR_OUTPUT_MODE_I_PEAK_IDX_Q_NEIGHBOR_NOISE_VAL;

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

    ++paramsetIdx;
    memset(&hwaParamCfg, 0, sizeof(hwaParamCfg));
    /****** Paramset to find the sum across range bins (minor motion) ******/
    hwaParamCfg.triggerMode           = HWA_TRIG_MODE_IMMEDIATE;
    hwaParamCfg.accelMode             = HWA_ACCELMODE_FFT;
    hwaParamCfg.source.srcAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK0_BASE); // MEM BANK M0
    hwaParamCfg.source.srcAcnt        = gMmwMssMCB.numRangeBins - 1; // size in samples - 1
    hwaParamCfg.source.srcAIdx        = (gMmwMssMCB.numDopplerBinsMinorMot - 1) * sizeof(uint32_t);
    hwaParamCfg.source.srcBcnt        = gMmwMssMCB.numDopplerBinsMinorMot - 2;
    hwaParamCfg.source.srcBIdx        = sizeof(uint32_t);
    hwaParamCfg.source.srcRealComplex = HWA_SAMPLES_FORMAT_REAL; // real data
    hwaParamCfg.source.srcWidth       = HWA_SAMPLES_WIDTH_32BIT;
    hwaParamCfg.source.srcSign        = HWA_SAMPLES_UNSIGNED;
    hwaParamCfg.source.srcConjugate   = 0; // no conjugate
    hwaParamCfg.source.srcScale       = 0;

    hwaParamCfg.dest.dstAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK3_BASE); // MEM BANK M3
    hwaParamCfg.dest.dstAcnt        = 1 - 1; // Fixed for sum statistics
    hwaParamCfg.dest.dstRealComplex = HWA_SAMPLES_FORMAT_COMPLEX; // Fixed for sum statistics
    hwaParamCfg.dest.dstAIdx        = 8; // Fixed for sum statistics
    hwaParamCfg.dest.dstBIdx        = 8; // Fixed for sum statistics
    hwaParamCfg.dest.dstWidth       = HWA_SAMPLES_WIDTH_32BIT; // Fixed for sum statistics
    hwaParamCfg.dest.dstScale       = 8; // Fixed for sum statistics
    hwaParamCfg.dest.dstSign        = HWA_SAMPLES_UNSIGNED; // Fixed for sum statistics
    hwaParamCfg.dest.dstConjugate   = 0; // no conjugate
    hwaParamCfg.dest.dstSkipInit    = 0;

    hwaParamCfg.accelModeArgs.fftMode.fftEn            = 0;
    hwaParamCfg.accelModeArgs.fftMode.butterflyScaling = 0;
    hwaParamCfg.accelModeArgs.fftMode.interfZeroOutEn  = 0; // disabled
    hwaParamCfg.accelModeArgs.fftMode.magLogEn         = HWA_FFT_MODE_MAGNITUDE_LOG2_DISABLED;
    hwaParamCfg.accelModeArgs.fftMode.fftOutMode       = HWA_FFT_MODE_OUTPUT_SUM_STATS;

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

    ++paramsetIdx;
    memset(&hwaParamCfg, 0, sizeof(hwaParamCfg));
    /****** Paramset to find the max across doppler bins (minor motion) of prev paramset ******/
    hwaParamCfg.triggerMode           = HWA_TRIG_MODE_IMMEDIATE;
    hwaParamCfg.accelMode             = HWA_ACCELMODE_FFT;
    hwaParamCfg.source.srcAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK3_BASE) + 0x4; // MEM BANK M3
    hwaParamCfg.source.srcAcnt        = gMmwMssMCB.numDopplerBinsMinorMot - 2; // size in samples - 1
    hwaParamCfg.source.srcAIdx        = 8;
    hwaParamCfg.source.srcBcnt        = 1 - 1;
    hwaParamCfg.source.srcBIdx        = 0;
    hwaParamCfg.source.srcRealComplex = HWA_SAMPLES_FORMAT_REAL; // real data
    hwaParamCfg.source.srcWidth       = HWA_SAMPLES_WIDTH_32BIT;
    hwaParamCfg.source.srcSign        = HWA_SAMPLES_UNSIGNED;
    hwaParamCfg.source.srcConjugate   = 0; // no conjugate
    hwaParamCfg.source.srcScale       = 0;

    hwaParamCfg.dest.dstAddr        = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(CSL_APP_HWA_DMA0_RAM_BANK1_BASE) + gMmwMssMCB.numRangeBins * 8; // MEM BANK M1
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


    /* EDMA configuration */
    minorMotCalcEDMA.channel       = DPC_OBJDET_MINORMOT_EDMAIN_CH;
    minorMotCalcEDMA.channelShadow = DPC_OBJDET_MINORMOT_EDMAIN_SHADOW;
    minorMotCalcEDMA.eventQueue    = DPC_OBJDET_MINORMOT_EDMAIN_EVENT_QUE;

    /*******************************************************************************************
     *    PROGRAM DMA channel to transfer detection matrix  to accelerator input buffer        *
     ********************************************************************************************/
    chainingCfg.chainingChan                  = DPC_OBJDET_MINORMOT_EDMAIN_SIG_CH;
    chainingCfg.isIntermediateChainingEnabled = true;
    chainingCfg.isFinalChainingEnabled        = true;

    syncABCfg.srcAddress  = (uint32_t)SOC_virtToPhy(&gMmwMssMCB.detMatrixMinorMot.data[detMatrixElemLenInBytes]);
    syncABCfg.destAddress = (uint32_t)(CSL_APP_HWA_DMA0_RAM_BANK0_BASE);
    syncABCfg.aCount      = detMatrixElemLenInBytes * (gMmwMssMCB.numDopplerBinsMinorMot - 1);
    syncABCfg.bCount      = gMmwMssMCB.numRangeBins;
    syncABCfg.cCount      = 1;
    syncABCfg.srcBIdx     = gMmwMssMCB.numDopplerBinsMinorMot * detMatrixElemLenInBytes;
    syncABCfg.dstBIdx     = detMatrixElemLenInBytes * (gMmwMssMCB.numDopplerBinsMinorMot - 1);
    syncABCfg.srcCIdx     = 0;
    syncABCfg.dstCIdx     = 0;

    retVal = DPEDMA_configSyncAB(gEdmaHandle[0],
                                 &minorMotCalcEDMA,
                                 &chainingCfg,
                                 &syncABCfg,
                                 false, // isEventTriggered
                                 true, // isIntermediateTransferCompletionEnabled
                                 false, // isTransferCompletionEnabled
                                 NULL, // transferCompletionCallbackFxn
                                 NULL, // transferCompletionCallbackFxnArg
                                 NULL);

    if (retVal != SystemP_SUCCESS)
    {
        goto exit;
    }

    minorMotCalcEDMAHotSig.channel       = DPC_OBJDET_MINORMOT_EDMAIN_SIG_CH;
    minorMotCalcEDMAHotSig.channelShadow = DPC_OBJDET_MINORMOT_EDMAIN_SIG_SHADOW;
    minorMotCalcEDMAHotSig.eventQueue    = DPC_OBJDET_MINORMOT_EDMAIN_SIG_EVENT_QUE;

    /******************************************************************************************
     *  EDMA SIGNATURE
     *  PROGRAM DMA channel to trigger HWA for processing of input
     ******************************************************************************************/
    retVal = DPEDMAHWA_configOneHotSignature(gEdmaHandle[0],
                                             &minorMotCalcEDMAHotSig,
                                             hwaHandle,
                                             dmaTrigSrc,
                                             false);


    /* EDMA configuration */
    minorMotFormEDMA.channel       = DPC_OBJDET_MINORMOT_EDMAOUT_CH;
    minorMotFormEDMA.channelShadow = DPC_OBJDET_MINORMOT_EDMAOUT_SHADOW;
    minorMotFormEDMA.eventQueue    = DPC_OBJDET_MINORMOT_EDMAOUT_EVENT_QUE;
    /*******************************************************************************************
     *    PROGRAM DMA channel for formation of minor motion radar cube                         *
     ********************************************************************************************/
    chainingCfg.chainingChan                  = minorMotFormEDMA.channel;
    chainingCfg.isIntermediateChainingEnabled = false;
    chainingCfg.isFinalChainingEnabled        = false;

    syncABCfg.srcAddress  = (uint32_t)SOC_virtToPhy(&gMmwMssMCB.radarCube[0].data[0]);
    syncABCfg.destAddress = (uint32_t)SOC_virtToPhy(&gMmwMssMCB.radarCube[1].data[0]);
    syncABCfg.aCount      = gMmwMssMCB.numRangeBins * gMmwMssMCB.numVirtualAntennas * sizeof(cmplx16ImRe_t) * gMmwMssMCB.sigProcChainCfg.numMinorMotionChirpsPerFrame;
    syncABCfg.bCount      = 1;
    syncABCfg.cCount      = gMmwMssMCB.sigProcChainCfg.numFrmPerMinorMotProc;
    syncABCfg.srcBIdx     = 0;
    syncABCfg.dstBIdx     = 0;
    syncABCfg.srcCIdx     = 0;
    syncABCfg.dstCIdx     = gMmwMssMCB.numRangeBins * gMmwMssMCB.numVirtualAntennas * sizeof(cmplx16ImRe_t) * gMmwMssMCB.sigProcChainCfg.numMinorMotionChirpsPerFrame;

    retVal = DPEDMA_configSyncAB(gEdmaHandle[0],
                                 &minorMotFormEDMA,
                                 &chainingCfg,
                                 &syncABCfg,
                                 false, // isEventTriggered
                                 true, // isIntermediateTransferCompletionEnabled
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
 *      Configures common config HWA for finding the range/doppler index of .
 *
 *  \ingroup    DPU_OBJDET_INTERNAL_FUNCTION
 *
 *  @retval error code.
 */
int32_t minorMotionRangeDopp_HWACommonConfig()
{
    HWA_CommonConfig hwaCommonConfig;
    int32_t          retVal         = 0;
    uint16_t         thresholdScale = (uint32_t)lroundf(pow(10, gMmwMssMCB.cfarMinorCfg.threshold_dB / 20.0) * 16.0);
    ; // Threshold scale set for CFAR

    /**********************************************/
    /* ENABLE NUMLOOPS DONE INTERRUPT FROM HWA */
    /**********************************************/
    retVal = HWA_enableDoneInterrupt(hwaHandle,
                                     HWA_DoneISR_Callback_MinorMotCalc,
                                     (void *)&(hwaDoneMinorMotCalc));
    if (retVal != 0)
    {
        goto exit;
    }

    /***********************/
    /* HWA COMMON CONFIG   */
    /***********************/
    /* Config Common Registers */
    hwaCommonConfig.configMask = HWA_COMMONCONFIG_MASK_NUMLOOPS |
        HWA_COMMONCONFIG_MASK_PARAMSTARTIDX |
        HWA_COMMONCONFIG_MASK_PARAMSTOPIDX |
        HWA_COMMONCONFIG_MASK_FFT1DENABLE |
        HWA_COMMONCONFIG_MASK_INTERFERENCETHRESHOLD |
        HWA_COMMONCONFIG_MASK_CFARTHRESHOLDSCALE;

    hwaCommonConfig.numLoops                        = 1;
    hwaCommonConfig.paramStartIdx                   = paramsetStartIdxMinor;
    hwaCommonConfig.paramStopIdx                    = paramsetStartIdxMinor + NUM_PARAMSETS_MINORMOTION - 1;
    hwaCommonConfig.fftConfig.fft1DEnable           = HWA_FEATURE_BIT_DISABLE;
    hwaCommonConfig.fftConfig.interferenceThreshold = 0xFFFFFF;
    hwaCommonConfig.cfarConfig.cfarThresholdScale   = thresholdScale;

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
