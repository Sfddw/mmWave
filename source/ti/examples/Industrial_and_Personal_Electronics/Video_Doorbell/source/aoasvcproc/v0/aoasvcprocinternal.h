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
#ifndef AOASVCPROC_INTERNAL_H
#define AOASVCPROC_INTERNAL_H

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

/* mmWave SDK Driver/Common Include Files */
#include <drivers/hwa.h>

/* DPIF Components Include Files */
#include <dpif/dpif_detmatrix.h>
#include <dpif/dpif_radarcube.h>

/* mmWave SDK Data Path Include Files */
#include <dpif/dp_error.h>
#include <aoasvcproc/v0/aoasvcproc.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /**
     * @brief
     *  HWA loop parameters
     *
     *  \ingroup DPU_AOASVCPROC_INTERNAL_DATA_STRUCTURE
     */
    typedef struct DPU_AoasvcProc_hwaLoopCfg_t
    {
        /*! @brief  HWA number of loops */
        uint16_t hwaNumLoops;

        /*! @brief  HWA start paramset index */
        uint8_t hwaParamStartIdx;

        /*! @brief  HWA stop paramset index */
        uint8_t hwaParamStopIdx;
    } DPU_AoasvcProc_hwaLoopCfg;

    typedef struct DPU_AoasvcProc_HwaParamCfg_t
    {
        /*! @brief  HWA start paramset index */
        uint8_t hwaParamStartIdx;

        /*! @brief  HWA stop paramset index */
        uint8_t hwaParamStopIdx;
    } DPU_AoasvcProc_HwaParamCfg;

    /**
     * @brief
     *  dopplerProc DPU internal data Object
     *
     * @details
     *  The structure is used to hold dopplerProc internal data object
     *
     *  \ingroup DPU_DOPPLERPROC_INTERNAL_DATA_STRUCTURE
     */
    typedef struct DPU_AoasvcProc_Obj_t
    {
        /*! @brief HWA Handle */
        HWA_Handle hwaHandle;

        /*! @brief  EDMA driver handle. */
        EDMA_Handle edmaHandle;
        uint32_t    edmaInstanceId;

        /*! @brief  EDMA configuration for Input data (Radar cube -> HWA memory). */
        DPEDMA_ChanCfg edmaIn[2];

        /*! @brief  EDMA configuration for data output from HWA - Detection matrix */
        DPEDMA_ChanCfg edmaOut[2];

        /*! @brief  EDMA configuration for steering vectors transfer to HWA */
        DPEDMA_ChanCfg edmaInSteerVec;

        /*! @brief HWA Processing Done semaphore Handle */
        SemaphoreP_Object hwaDoneSemaHandle;

        /*! @brief EDMA Done semaphore Handle */
        SemaphoreP_Object edmaDoneSemaHandle;

        /*! @brief  Radar Cube 0-major, 1-minor */
        DPIF_RadarCube radarCube[2];

        /*! @brief  HWA memory bank addresses */
        uint32_t hwaMemBankAddr[DPU_AOASVCPROC_NUM_HWA_MEMBANKS];

        /*! @brief Flag to indicate if DPU is in processing state */
        bool inProgress;

        /*! @brief  HWA start paramset index */
        uint8_t hwaParamStartIdx;

        /*! @brief  HWA stop paramset index */
        uint8_t hwaParamStopIdx;

        DPU_AoasvcProc_HwaParamCfg dopplerHwaParamCfg;

        DPU_AoasvcProc_HwaParamCfg steerVecHwaParamCfg;

        /*! @brief  Summation division shift for Doppler FFT non-coherent integration */
        uint8_t dopFftSumDiv;

        /*! @brief   Range loop type: 0 - HWA internal loop, 1- Loop controlled by CPU */
        uint16_t aoasvcRangeLoopType;

        /*! @brief   Number of Doppler bins */
        uint16_t numDopplerBins;

        /*! @brief   Number of virtual antennas */
        uint16_t numVirtualAntennas;

        float   rangeStep;
        float   azimStart;
        float   azimStep;
        float   elevStart;
        float   elevStep;
        int16_t numAzimVec;
        int16_t numElevVec;
        bool    enableSteeringVectorCorrection;
        bool    enableAngleInterpolation;

    } DPU_AoasvcProc_Obj;


#ifdef __cplusplus
}
#endif

#endif
