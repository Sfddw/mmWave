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

#ifndef _ODSDEMO_DBSCAN3D_PRIV_H_
#define _ODSDEMO_DBSCAN3D_PRIV_H_

#include <math.h>
#include <swpform.h>
#include <odsdemo_clusteringDBscan3D.h>
#include <radar_c674x.h>
#ifdef _TMS320C6X
#include "c6x.h"
#endif

#define DBSCAN3D_FIXEDWEIGHTSHIFT (3) // ASSUMPTION: weight is smaller than 8!!!!
#define DBSCAN3D_PIOVER180        (3.141592653589793 / 180.0) //!< define the pi/180

typedef enum
{
    POINT_UNKNOWN = 0, /**< To be added */
    POINT_VISITED_ALREADY /**< To be added */
} RADARDEMO_clusteringDBscan3DPointState;

extern uint16_t ODSDemo_clusteringDBscan3D_findNeighbors2Fixed(
    IN ODSDemo_clusteringDBscan3DPoint3dfxdp *RESTRICT pointArray,
    IN int16_t *RESTRICT                               speedArray,
    IN uint16_t                                        point,
    IN uint16_t *RESTRICT                              neigh,
    IN uint16_t                                        numPoints,
    IN int32_t                                         epsilon2,
    IN float                                           weight,
    IN int32_t                                         vFactor,
    IN char *RESTRICT                                  visited,
    OUT uint16_t                                      *newCount);

extern void ODSDemo_clusteringDBscan3D_calcInfoFixed(
    IN ODSDemo_clusteringDBscan3DPoint3dfxdp *pointArray,
    IN int16_t                               *speedArray,
    // IN float  *SNRArray,
    // IN float  *aoaVar,
    IN uint16_t                        *neighStart,
    IN uint16_t                        *neighLast,
    OUT ODSDemo_clusteringDBscanReport *report);


#endif //_ODSDEMO_DBSCAN3D_PRIV_H_
