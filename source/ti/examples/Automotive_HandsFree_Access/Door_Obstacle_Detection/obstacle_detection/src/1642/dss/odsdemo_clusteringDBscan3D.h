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

#ifndef _ODSDEMO_DBSCAN3D_H_
#define _ODSDEMO_DBSCAN3D_H_

#include <radar_c674x.h>
#include <swpform.h>
#include <math.h>
#include <swpform.h>
#ifdef _TMS320C6X
#include "c6x.h"
#endif
//#include <odsdemo_clusteringDBscan3D_priv.h>

//#define DBSCAN_ERROR_CODE_OFFSET 100

//! \brief   error code for ODSDemo_clusteringDBscan.
//!
typedef enum
{
    DBSCAN_OK = 0, /**< To be added */
    DBSCAN_ERROR_CLUSTER_LIMIT_REACHED /**< To be added */
} ODSDemo_clusteringDBscanErrorCodes;

typedef struct
{
    int16_t x;
    int16_t y;
    int16_t z;
} ODSDemo_clusteringDBscan3DPoint3dfxdp;

//! \brief   Structure element of the list of descriptors for ODSDemo_clusteringDBscan3D input.
//!
typedef struct
{
    uint16_t                               numPoints; /**< Number of point for clustering */
    ODSDemo_clusteringDBscan3DPoint3dfxdp *pointArray; /**< gr location info for each detected point, points are store in x0, y0, x1, y1 fashion */
    int16_t                               *speed;
} ODSDemo_clusteringDBscanInput;

//! \brief   Structure for each cluster information report .
//!
typedef struct
{
    uint16_t numPoints; /**< number of points in this cluster */
    int16_t  xCenter; /**< the clustering center on x direction */
    int16_t  yCenter; /**< the clustering center on y direction */
    int16_t  zCenter; /**< the clustering center on z direction */
    int16_t  xSize; /**< the clustering size on x direction */
    int16_t  ySize; /**< the clustering size on y direction */
    int16_t  zSize; /**< the clustering size on z direction */
    int16_t  avgVel; /**< the min velocity within this cluster */
    // float       centerRangeVar;        /**< variance of the range estimation */
    // float       centerAngleVar;        /**< variance of the angle estimation */
    // float       centerDopplerVar;      /**< variance of the doppler estimation */
} ODSDemo_clusteringDBscanReport;

//! \brief   Structure of clustering output.
//!
typedef struct
{
    uint16_t                       *IndexArray; /**< Clustering result index array */
    uint16_t                        numCluster; /**< number of cluster detected */
    ODSDemo_clusteringDBscanReport *report; /**< information report for each cluster*/
} ODSDemo_clusteringDBscanOutput;


/*!
   \fn     ODSDemo_clusteringDBscan3D

   \brief   Run ODSDemo_clusteringDBscan3D module.

   \param[in]    input
               Pointer to input data to ODSDemo_clusteringDBscan3D module.

   \param[out]    output
               Pointer to output data from ODSDemo_clusteringDBscan3D module.

   \ret     Error code.

   \pre       none

   \post      none


 */
extern ODSDemo_clusteringDBscanErrorCodes ODSDemo_clusteringDBscan3D(ODSDemo_clusteringDBscanInput *input, ODSDemo_clusteringDBscanOutput *output);


#endif //_ODSDEMO_DBSCAN3D_H_
