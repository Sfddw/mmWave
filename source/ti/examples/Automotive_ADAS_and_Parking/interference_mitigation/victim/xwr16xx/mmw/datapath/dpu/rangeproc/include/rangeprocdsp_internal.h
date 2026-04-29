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

/**
 *   @file  rangeprocdsp_internal.h
 *
 *   @brief
 *      Implements Data path processing functionality.
 */

/**************************************************************************
 *************************** Include Files ********************************
 **************************************************************************/
#ifndef RANGEPROCDSP_INTERNAL_H
#define RANGEPROCDSP_INTERNAL_H

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

/* mmWave SDK include files */
#include <ti/utils/cycleprofiler/cycle_profiler.h>

#include "../rangeprocdsp.h"
#include "rangeproc_internal.h"

/* C674x mathlib */
/* Suppress the mathlib.h warnings
 *  #48-D: incompatible redefinition of macro "TRUE"
 *  #48-D: incompatible redefinition of macro "FALSE"
 */
#pragma diag_push
#pragma diag_suppress 48
#include <ti/mathlib/mathlib.h>
#pragma diag_pop

#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief
     *  RangeProcDSP DPU Object
     *
     * @details
     *  The structure is used to hold RangeProcDSP DPU object
     *
     *  \ingroup DPU_RANGEPROC_INTERNAL_DATA_STRUCTURE
     */
    typedef struct rangeProcDSPObj_t
    {
        /*! @brief     Data path common parameters */
        rangeProc_dpParams DPParams;

        /*! @brief      DC range signature calibration counter */
        uint16_t dcRangeSigCalibCntr;

        /*! @brief      Chirp counter modulo number of chirps per frame */
        uint16_t chirpCount;

        /*! @brief     ADC data buffer RX channel offset - fixed for all channels */
        uint16_t rxChanOffset;

        /*! @brief     EDMA Handle */
        EDMA_Handle edmaHandle;

        /*! @brief     Calibrate DC (zero) range signature Configuration */
        DPU_RangeProc_CalibDcRangeSigCfg calibDcRangeSigCfg;

        /*!  @brief     Interference localization and mitigation thresholds. */
        DPU_RangeProc_IntfMitgCfg intfMitgCfg;

        /*! @brief     DMA channel trigger after HWA processing is done */
        uint8_t calibDcNumLog2AvgChirps;

        /*! @brief     Pointer to ADC buffer - this is the only format supported */
        cmplx16ImRe_t *ADCdataBuf;

        /*! @brief     Pointer to Radar Cube buffer - this is the only format supported */
        cmplx16ImRe_t *radarCubebuf;

        /*! @brief      Window coefficients for 1D FFT */
        int16_t *window;

        /*! @brief      Twiddle table for 1D FFT */
        cmplx16ImRe_t *twiddle16x16;

        /*! @brief      ADCBUF input samples in scratch memory */
        cmplx16ImRe_t *adcDataIn;

        /*! @brief      FFT1D out buffer in scratch memory */
        cmplx16ImRe_t *fftOut1D;

        /*! @brief     Pointer to Calibrate DC Range signature buffer */
        cmplx32ImRe_t *dcRangeSigMean;

        /*! @brief     DC range calibration scratch buffer size */
        uint32_t dcRangeSigMeanBufSize;

        /*! @brief     Number of samples per chirp */
        uint32_t numSamplePerChirp;

        /*! @brief     Number of samples per Tx */
        uint32_t numSamplePerTx;

        /*! @brief      Data In EDMA channel id */
        uint8_t dataInChan[2];

        /*! @brief      Data Out EDMA channel id */
        uint8_t dataOutChan[2];

        /*! @brief     rangeProc DPU is in processing state */
        bool inProgress;

        /*! @brief     Total number of rangeProc DPU processing */
        uint32_t numProcess;

        /*! @brief      interference detection array. */
        uint8_t *interfDetectArr;

        /*! @brief      interference last good sample location. */
        int16_t *lastGoodSampleLoc;

        /*! @brief      interference newest good sample location. */
        int16_t *newestGoodSampleLoc;

    } rangeProcDSPObj;

#ifdef __cplusplus
}
#endif

#endif
