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

#include <xdc/runtime/System.h>
#include "zoneoccupancy.h"
#include "pcount3d_mss.h"
#include <stdio.h>
#include <math.h>


static bool ZoneOcc_isPointInZone(DPIF_PointCloudSpherical point, MmwDemo_ZoneCfg zone)
{
    if ((point.range * sin(point.azimuthAngle)) * (point.range * cos(point.elevAngle)) >= zone.xMin && (point.range * sin(point.azimuthAngle)) * (point.range * cos(point.elevAngle)) <= zone.xMax)
    {
        if ((point.range * cos(point.azimuthAngle)) * (point.range * cos(point.elevAngle)) >= zone.yMin && (point.range * cos(point.azimuthAngle)) * (point.range * cos(point.elevAngle)) <= zone.yMax)
        {
            if (point.range * sin(point.elevAngle) >= zone.zMin && point.range * sin(point.elevAngle) <= zone.zMax)
            {
                return true;
            }
        }
    }
    return false;
}

static bool ZoneOcc_isTrackInZone(trackerProc_Target point, MmwDemo_ZoneCfg zone)
{
    if (point.posX >= zone.xMin && point.posX <= zone.xMax)
    {
        if (point.posY >= zone.yMin && point.posY <= zone.yMax)
        {
            if (point.posZ >= zone.zMin && point.posZ <= zone.zMax)
            {
                return true;
            }
        }
    }
    return false;
}


int32_t ZoneOcc_updateStateMachine(MmwDemo_OccStateMachCfg *occStateMachCfg, uint16_t numPoints, DPIF_PointCloudSpherical *objOut, DPIF_PointCloudSideInfo *objOutSideInfo, uint32_t numTargets, trackerProc_Target *tList)
{
    static uint16_t pointIdx;
    static uint8_t  zoneIdx;
    static uint8_t  trackIdx;

    if (occStateMachCfg == NULL || objOut == NULL || objOutSideInfo == NULL)
    {
        return -1;
    }

    for (zoneIdx = 0; zoneIdx < occStateMachCfg->numZones; zoneIdx++)
    {
        occStateMachCfg->zones[zoneIdx].numPoints = 0;
        occStateMachCfg->zones[zoneIdx].avgSNR    = 0;
    }

    // Check every point for what zone they may fall into
    for (pointIdx = 0; pointIdx < numPoints; pointIdx++)
    {
        // Check each zone for whether the zone contains the point
        for (zoneIdx = 0; zoneIdx < occStateMachCfg->numZones; zoneIdx++)
        {
            if (ZoneOcc_isPointInZone(objOut[pointIdx], occStateMachCfg->zones[zoneIdx]))
            {
                // Calculate new average SNR
                // NewAvg = (OldAvg * OldNumPoints + NewSNR)/NewNumPoints
                occStateMachCfg->zones[zoneIdx].avgSNR = (occStateMachCfg->zones[zoneIdx].avgSNR * occStateMachCfg->zones[zoneIdx].numPoints + objOutSideInfo[pointIdx].snr) / (occStateMachCfg->zones[zoneIdx].numPoints + 1);
                occStateMachCfg->zones[zoneIdx].numPoints++;
                break;
            }
        }
    }

    // Check every track for what zone they may fall into
    for (trackIdx = 0; trackIdx < numTargets; trackIdx++)
    {
        // Check each zone for whether the zone contains the track
        for (zoneIdx = 0; zoneIdx < occStateMachCfg->numZones; zoneIdx++)
        {
            if (ZoneOcc_isTrackInZone(tList[trackIdx], occStateMachCfg->zones[zoneIdx]))
            {
                // Set to occupied when track is in zone
                occStateMachCfg->zones[zoneIdx].isOccupied = true;
                break;
            }
        }
    }
    // Move between states based on avg snr and num points in each zone
    for (zoneIdx = 0; zoneIdx < occStateMachCfg->numZones; zoneIdx++)
    {
        // Zone not currently in occupied state
        if (occStateMachCfg->zones[zoneIdx].isOccupied == false)
        {
            if ((occStateMachCfg->zones[zoneIdx].numPoints >= occStateMachCfg->pointsEntryThreshold) && (occStateMachCfg->zones[zoneIdx].avgSNR >= occStateMachCfg->snrEntryThreshold))
            {
                occStateMachCfg->zones[zoneIdx].entryFrameCount++;
            }
            else
            {
                occStateMachCfg->zones[zoneIdx].entryFrameCount = 0;
            }

            if (occStateMachCfg->zones[zoneIdx].entryFrameCount >= occStateMachCfg->frameEntryThreshold)
            {
                occStateMachCfg->zones[zoneIdx].isOccupied     = true;
                occStateMachCfg->zones[zoneIdx].exitFrameCount = 0;
            }
        }
        // Zone is currently in occupied state
        else
        {
            // Maintain occupied state and reset the counter
            if ((occStateMachCfg->zones[zoneIdx].numPoints >= occStateMachCfg->pointsMaintainThreshold) && (occStateMachCfg->zones[zoneIdx].avgSNR >= occStateMachCfg->snrMaintainThreshold))
            {
                occStateMachCfg->zones[zoneIdx].exitFrameCount = 0;
            }
            // Number of points is less than number to forget
            else if (occStateMachCfg->zones[zoneIdx].numPoints <= occStateMachCfg->pointsExitThreshold)
            {
                // Frame timer has expired, enter unoccupied state
                if (occStateMachCfg->zones[zoneIdx].exitFrameCount >= occStateMachCfg->frameExitThreshold)
                {
                    occStateMachCfg->zones[zoneIdx].isOccupied     = false;
                    occStateMachCfg->zones[zoneIdx].exitFrameCount = 0;
                }
                // Increment the timer
                else
                {
                    occStateMachCfg->zones[zoneIdx].exitFrameCount++;
                }
            }
            else
            {
                // Avoid decrementing the counter to a negative number
                if (occStateMachCfg->zones[zoneIdx].exitFrameCount > 0)
                {
                    occStateMachCfg->zones[zoneIdx].exitFrameCount--;
                }
            }
        }
    }
    return 0;
}

uint32_t ZoneOcc_getOutput(MmwDemo_OccStateMachCfg *occStateMachCfg)
{
    uint32_t zoneIdx       = 0;
    uint32_t occStatusMask = 0;

    if (occStateMachCfg == NULL)
    {
        System_printf("We are null\n");
        return 0;
    }
    for (zoneIdx = 0; zoneIdx < occStateMachCfg->numZones; zoneIdx++)
    {
        occStatusMask |= occStateMachCfg->zones[zoneIdx].isOccupied << zoneIdx;
    }
    return occStatusMask;
}
