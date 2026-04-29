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

#ifndef ODSDEMO_COMMON
#define ODSDEMO_COMMON

//#include "swpform.h"
#ifdef _TMS320C6X
#include "c6x.h"
#endif

//#define ODSDEMO_MAX_RANGE_CM           200.0 /* 2 meters in cm */
#define ODSDEMO_MAX_ANGLE_RANGE 90.0 /* half of field of view in degrees */
#define ODSDEMO_RANGE_RES_CM    4.327 /* range resolution in cm */
#define ODSDEMO_RANGE_RES       (ODSDEMO_RANGE_RES_CM / 100.0) /* range res in m */
#define ODSDEMO_ANGLE_RES       3.0 /* angle resolution in degrees */

#define ODSDEMO_MAX_RANGE_BINS     256 //((uint16_t)(ODSDEMO_MAX_RANGE_CM / ODSDEMO_RANGE_RES_CM))
#define ODSDEMO_AZIMUTH_BINS       ((uint16_t)(2 * ODSDEMO_MAX_ANGLE_RANGE / ODSDEMO_ANGLE_RES))
#define ODSDEMO_ELEVATION_BINS     ((uint16_t)(2 * ODSDEMO_MAX_ANGLE_RANGE / ODSDEMO_ANGLE_RES))
#define ODSDEMO_MAX_FFT2D_SIZE     64 /* chirps per frame */
#define ODSDEMO_MAX_EXPANSION_SIZE 16 /* cFar based */
#define ODSDEMO_MAX_RX_ANT         12
#define ODSDEMO_PHY_RX_ANT         4

#ifdef ODS_3TX
#define ODSDEMO_NUM_ADOA_ANT 8 /* for 3x6 1843 ODS-like antennas */
#define ODSDEMO_NUM_EDOA_ANT 4 /* heatmap gen expects 4 or 8 antennas */
#elif ODS_1843_EVM
#define ODSDEMO_NUM_ADOA_ANT 8 /* for 1843 EVM */
#define ODSDEMO_NUM_EDOA_ANT 4
#else
#define ODSDEMO_NUM_ADOA_ANT 4 /* for 1843 AoP */
#define ODSDEMO_NUM_EDOA_ANT 4
#endif

#define ODSDEMO_MAX_OBJECTS          50
#define ODSDEMO_DOA2D_FFTSIZE        64
#define ODSDEMO_DOA2D_HALFFFTSIZE    (ODSDEMO_DOA2D_FFTSIZE >> 1)
#define ODSDEMO_DOA2D_HALFFFTSIZEINV 2.0f / (float)(ODSDEMO_DOA2D_FFTSIZE)

//#define ODSDEMO_RANGE_AZ_HEATMAP_BUF_SIZE  (ODSDEMO_MAX_RANGE_BINS * ODSDEMO_AZIMUTH_BINS)
//#define ODSDEMO_RANGE_EL_HEATMAP_BUF_SIZE  (ODSDEMO_MAX_RANGE_BINS * ODSDEMO_ELEVATION_BINS)


#define ODSDEMO_DBSCAN_MAXACCFRAME    10
#define ODSDEMO_DBSCAN_MAXINPUTPOINTS (ODSDEMO_MAX_OBJECTS << 2)
#define ODSDEMO_DBSCAN_MAXNUMCLUSTER  20


// SteeringVec Size (bytes): (nRxAnt-1) * steeringVecSize * sizeof(cplxf_t); For Ant0, since steering vector is = 1, it is not saved.
// steeringVecSize =   (uint32_t) ((2.f * estAngleRange) / estAngleResolution) + 0.5f);
// For estAngleRange = 60 (-60, 60) and 64 nAzimuthBins (angles), the resolution = 120/64 = 1.875
// steeringVecSize = 64

#define ODSDEMO_STEERINGVEC_L1_BUF_SIZE (ODSDEMO_AZIMUTH_BINS * ODSDEMO_MAX_RX_ANT)
#define ODSDEMO_SCRATCH_L1_BUF_SIZE     360 * 4 // for nRxAnt=8 for uint32_t

// size = [(nRxAnt * ( 1 + nRxAnt))/2] * sizeof(cplxf_t)
// upper triangle of nRxAnt x nRxAnt Hermitian matrix
#define ODSDEMO_INVRNMATRIX_BUF_SIZE 36 // for nRxAnt=8 for cplxf_t


// This type defines the demo's configurable parameters.
typedef struct
{
    float    gamma;
    uint32_t windowLen;
} ODSDEMO_Parms;

#endif // ODSDEMO_COMMON
