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

#ifndef ZONEOCCUPANCY_H_
#define ZONEOCCUPANCY_H_

//#include <common/sys_common_xwrLx4xx.h>
#include <datapath/dpif/dpif_pointcloud.h>
#include "trackerproc.h"

#define MMWDEMO_OUTPUT_MSG_OCCUPANCY_STATE_MACHINE 1030

#define MMWDEMO_MAX_ZONES 2

/*!
 * @brief
 * Structure holds info on occupancy zones
 *
 * @details
 *  The structure holds occupancy zone configuration.
 */

typedef struct MmwDemo_output_message_occStateMach_t
{
    uint32_t zoneStatusOutput;
} MmwDemo_output_message_occStateMach;

typedef struct MmwDemo_ZoneCfg_t
{
    float           xMin;

    float           xMax;

    float           yMin;

    float           yMax;

    float           zMin;

    float           zMax;

    uint8_t         numPoints;

    float           avgSNR;

    bool            isOccupied;

    uint8_t         entryFrameCount;

    uint8_t         exitFrameCount;

} MmwDemo_ZoneCfg;

/*!
 * @brief
 * Structure holds info on occupancy state machine
 *
 * @details
 *  The structure holds occupancy state machine configuration.
 */
typedef struct MmwDemo_OccStateMachCfg_t
{

    uint8_t         enabled;

    uint8_t         numZones;

    uint8_t         pointsEntryThreshold;

    uint8_t         snrEntryThreshold;

    uint8_t         frameEntryThreshold;

    uint8_t         pointsMaintainThreshold;

    uint8_t         snrMaintainThreshold;

    uint8_t         pointsExitThreshold;

    uint8_t         frameExitThreshold;

    MmwDemo_ZoneCfg zones[MMWDEMO_MAX_ZONES];

} MmwDemo_OccStateMachCfg;


// Function prototypes
int32_t ZoneOcc_updateStateMachine(MmwDemo_OccStateMachCfg *occStateMachCfg, uint32_t numPoints, DPIF_PointCloudCartesianExt *objOut, uint32_t numTargets, trackerProc_Target *tList);
uint32_t ZoneOcc_getOutput(MmwDemo_OccStateMachCfg *occStateMachCfg);

#endif /* ZONEOCCUPANCY_H_ */
