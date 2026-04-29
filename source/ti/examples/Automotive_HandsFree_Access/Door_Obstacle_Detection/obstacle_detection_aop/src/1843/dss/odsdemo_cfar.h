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

#ifndef ODSDEMO_CFAR
#define ODSDEMO_CFAR

#include "./common/odsdemo_common.h"

#define CFAR_WIN_SIZE                            (ODSDEMO_MAX_EXPANSION_SIZE * 2 + 1)
#define ODSDEMO_DETECTIONCFAR_TYPE_NOT_SUPPORTED 0
#define ODSDEMO_DETECTIONCFAR_UNION              1
#define ODSDEMO_DETECTIONCFAR_INTERSECTION       2

#define ODSDEMO_DETECTIONCFAR_NOISECALC_MEAN       0
#define ODSDEMO_DETECTIONCFAR_NOISECALC_LEFTORMEAN 1
#define ODSDEMO_DETECTIONCFAR_NOISECALC_MIN        2


typedef enum
{
    CFAR_OK = 0, /**< To be added */
    CFAR_ERROR_MAX_DETECTION_EXCEEDED /**< To be added */
} ODSDemo_cfarErrorCodes;


typedef struct
{
    uint16_t numObjDetected; /**< number of objectes detected*/
    uint16_t rangeInd[ODSDEMO_MAX_OBJECTS]; /**< range index pointer*/
    // uint16_t dopplerInd[ODSDEMO_MAX_OBJECTS]; /**< Doppler index pointer*/
    float rangeEst[ODSDEMO_MAX_OBJECTS]; /**< range estimation pointer*/
    // float    dopplerEst[ODSDEMO_MAX_OBJECTS]; /**< Doppler estimation pointer*/
    float    snrEst[ODSDEMO_MAX_OBJECTS]; /**< linear snr estimation pointer*/
    float    noise[ODSDEMO_MAX_OBJECTS]; /**< Total noise estimation*/
    uint16_t aInd[ODSDEMO_MAX_OBJECTS]; /**< angle index pointer*/
    uint16_t eInd[ODSDEMO_MAX_OBJECTS]; /**< angle index pointer*/
    // float       *rangeVar;           /**< Variance for range estimation*/
    // float       *dopplerVar;         /**< Variance for Doppler estimation*/
} ODSDEMO_detectionCFAR_output;


ODSDemo_cfarErrorCodes ODSDemo_detectionCFAR(float                        *aHeatmap,
                                             float                        *eHeatmap,
                                             float                        *zeroDoppler,
                                             uint16_t                     *aHeatmapMaxIndex,
                                             uint16_t                     *eHeatmapMaxIndex,
                                             ODSDEMO_detectionCFAR_output *cfarOut);

void ODSDemo_detectionCFAR_cfar1D(float           *heatmap,
                                  uint16_t         heapmap_width,
                                  uint16_t        *heatmapMaxIndex,
                                  float           *zeroDoppler,
                                  MmwDemo_CfarCfg *cfarCfg,
                                  float           *sigPwr,
                                  float           *noisePwr,
                                  bool            *peakFlag);

#endif // ODSDEMO_CFAR
