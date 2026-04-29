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

#ifndef RANGE__COMP
#define RANGE__COMP
/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <assert.h>
#include <dpif/dpif_pointcloud.h>

#define RANGE_FFT_ANTI_ALIAS_SAFETY_FACTOR 0.9

/*!
 *  @brief    Holds the parameters that describe the SNR compensation over range and angle for point detection
 *
 *  \ingroup DPU_CFARPROC_EXTERNAL_DATA_STRUCTURE
 *
 */
typedef struct CFAR_DET_HWA_RangeComp_Config_t
{
    /*! @brief  1-enabled 0-disabled */
    uint8_t enabled;

    /*! @brief  Range Index for distance corresponding to the SNR in detectionSNR */
    float detectionRangeIdx;

    /*! @brief  SNR corresponding to the distance in detectionRange */
    float detectionSNR;

    /*! @brief  Range Index for distance corresponding to the SNR in detectionSNR */
    float minCompRange;

    /*! @brief  SNR corresponding to the distance in detectionRange */
    float maxCompRange;

    /*! @brief  Range Index for distance corresponding to the SNR in detectionSNR */
    float minCompAngle1;

    /*! @brief  SNR corresponding to the distance in detectionRange */
    float maxCompAngle1;

    /*! @brief  Range Index for distance corresponding to the SNR in detectionSNR */
    float minCompAngle2;

    /*! @brief  SNR corresponding to the distance in detectionRange */
    float maxCompAngle2;

    /*! @brief  SNR difference between first and second compensation angles */
    float snrDropfromAngle1ToAngle2;

    /*! @brief  Minimum SNR value before we saturate in the range vs SNR graph */
    float min_saturation_y_val;

    /*! @brief  Maximum SNR value before we saturate in the range vs SNR graph */
    float max_saturation_y_val;


} CFAR_DET_HWA_RangeComp_Config;

/*
 * Function to compute whether candidate point has enough SNR to become a point in the point cloud.
 *
 * Inputs :
 * inputRange - the range of the point detected
 * secondaryCompSNRDrop - subtraction factor to be included if necessary
 *
 * Output :
 * The SNR needed to allocate a point at this range.
 */
float CFAR_DET_HWA_RangeComp_SNRNeededToKeepPoint(CFAR_DET_HWA_RangeComp_Config *rangeCompCfg, float inputRangeIdx, float secondaryCompSNRDrop);
#endif
