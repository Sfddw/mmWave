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

#ifndef RADARDEMO_AOAESTDML_H
#define RADARDEMO_AOAESTDML_H

#include <source/ti/common/swpform.h>
#include <modules/utilities/radarOsal_malloc.h>
#include <modules/DoA/common/api/RADARDEMO_aoaEst_commonDef.h>


/**
 *  \enum
 *   {
 *  RADARDEMO_AOADML_NO_ERROR = 0,
 *  RADARDEMO_AOADML_ANTSPACE_NOTSUPPORTED,
 *  RADARDEMO_AOADML_NUMANT_NOTSUPPORTED,
 *  RADARDEMO_AOADML_FAIL_ALLOCATE_HANDLE,
 *  RADARDEMO_AOADML_FAIL_ALLOCATE_LOCALINSTMEM,
 *  RADARDEMO_AOADML_INOUTPTR_NOTCORRECT,
 *   }   RADARDEMO_aoAEstDML_errorCode;
 *
 *  \brief   Error code for DML AoA estimation module.
 *
 *
 */

typedef enum
{
    RADARDEMO_AOADML_NO_ERROR = 0, /**< no error */
    RADARDEMO_AOADML_ANTSPACE_NOTSUPPORTED, /**< normalized antenna spacing non supported */
    RADARDEMO_AOADML_NUMANT_NOTSUPPORTED, /**< number of antennas not supported */
    RADARDEMO_AOADML_FAIL_ALLOCATE_HANDLE, /**< RADARDEMO_aoAEstDML_create failed to allocate handle */
    RADARDEMO_AOADML_FAIL_ALLOCATE_LOCALINSTMEM, /**< RADARDEMO_aoAEstDML_create failed to allocate memory for buffers in local instance  */
    RADARDEMO_AOADML_INOUTPTR_NOTCORRECT /**< input and/or output buffer for RADARDEMO_aoAEstDML_run are either NULL, or not aligned properly  */
} RADARDEMO_aoAEstDML_errorCode;


/**
 *  \struct   _RADARDEMO_aoAEstDML_config_
 *   {
 *  uint8_t        antSpacing;
 *  uint32_t      nRxAnt;
 *  uint32_t      estResolution;
 *  uint32_t      estRange;
 *  uint8_t       enableMultiStageSearch;
 *   }   RADARDEMO_aoAEstDML_config;
 *
 *  \brief   Structure element of the list of descriptors for RADARDEMO_aoAEstDML configuration.
 *
 *
 */

typedef struct _RADARDEMO_aoAEstDML_config_
{
    uint8_t *antSpacing; /**< antenna spacing in unit of lambda/2, size of nRxAnt, only support uniform linear array*/
    uint32_t nRxAnt; /**< number of receive antennas, only support 4 and 8 antennas now!!!.*/
    float    estResolution; /**< Estimation resolution in degree.*/
    float    estRange; /**< Range of the estimation, from -estRange to +estRange degrees*/
    uint8_t  enableMultiStageSearch; /**< Flag to indicate multi-step search is enabled. if 1 enabled, 0 disabled. */
    float    minimumOutputConf; /**< Minimum confidence range (in degree) for the output estimation. Estimates with bigger confidence range will not be reported.*/
    float    angleEstBound; /**< the boundary of the estimates. Angle estimates outside [-angleEstBound angleEstBound] will be filtered out.*/
} RADARDEMO_aoAEstDML_config;


/*!
   \fn     RADARDEMO_aoaEstimationDML_create

   \brief   Create and initialize RADARDEMO_aoaEstimationDML module.

   \param[in]    moduleConfig

   \param[out]    errorCode
               Output error code.

   \ret     void pointer to the module handle

   \pre       none

   \post      none


 */

extern void *RADARDEMO_aoaEstimationDML_create(
    IN RADARDEMO_aoAEstDML_config     *moduleConfig,
    OUT RADARDEMO_aoAEstDML_errorCode *errorCode);

/*!
   \fn     RADARDEMO_aoaEstimationDML_delete

   \brief   Delete RADARDEMO_aoaEstimationDML module.

   \param[in]    handle
               Module handle.

   \pre       none

   \post      none


 */

extern void RADARDEMO_aoaEstimationDML_delete(
    IN void *handle);


/*!
   \fn     RADARDEMO_aoaEstimationDML_run

   \brief   Estimate the angle of arrival of each detected object using DML.

   \param[in]    handle
               Module handle.

   \param[in]    input
               Input antenna signal and noise power for the detected object.

   \param[out]    estOutput
               Pointer to the estimation output.
   \ret  error code

   \pre       none

   \post      none


 */

extern RADARDEMO_aoAEstDML_errorCode RADARDEMO_aoaEstimationDML_run(
    IN void                     *handle,
    IN RADARDEMO_aoAEst_input   *input,
    OUT RADARDEMO_aoAEst_output *estOutput);
#endif // RADARDEMO_AOAESTDML_H
