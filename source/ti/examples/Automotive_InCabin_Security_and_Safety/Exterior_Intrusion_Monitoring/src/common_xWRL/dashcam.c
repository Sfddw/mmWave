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

#include "./source/motion_detect.h"

void dashcam_process(dashcamCliInputCfg* dashcamCliCfg, DPC_ObjectDetection_ExecuteResult* result)
{

    result->dashcamOutParams.tracksActive = 0;
    result->dashcamOutParams.tracksTriggeringCam = 0;
    result->dashcamOutParams.tracksWithinMonRange = 0;
    result->dashcamOutParams.tracksWithinTriggerRange = 0;

    // initialize dashcam values from CLI command
    int yVelRunningSumMax    = dashcamCliCfg->velRunningSumMax; // size of velocity buffer. this is summed to determine if the track is approaching the vehicle or not
    if (yVelRunningSumMax < 1){
        yVelRunningSumMax = 1;
    }

    // track ID
    int tid;

    float monRange       = dashcamCliCfg->monitorRange;        // range monitored with the radar: anything outside of this won't trigger cam
    float triggerRange   = dashcamCliCfg->instantTriggerRange; // range at which a track will instantly trigger the camera, regardless of velocity
    float velThreshold   = dashcamCliCfg->velocityThreshold;   // minimum velocity (m/s) that will still be counted as "movement towards vehicle" for cam trigger
    float velSensitivity = dashcamCliCfg->velocitySensitivity; // scalar multiple that velocity sum will be decreased by when movement towards vehicle has been detected.

    // Loop through all targets previously output by tracker
    for (int i = 0; i < result->trackerOutParams.numTargets; i++)
    {

      //Index the current track info off of the tid and not the array index
      tid = result->trackerOutParams.tList[i].tid;
      /*
       * Bit shift to denote which tracks are active:
       * example: 00000001 = track 1 is active
       * example: 00000010 = track 2 is active
       * example: 00000100 = track 3 is active
       * and so on...
       */
      result->dashcamOutParams.tracksActive |= (1<<(tid));

      // If our track is within the monitoring range...
      if (result->trackerOutParams.tList[i].posY < monRange){
          /*
           * Bit shift to denote which tracks are within monitoring range:
           * example: 00000001 = track 1 is within monitoring range
           * example: 00000010 = track 2 is within monitoring range
           * example: 00000100 = track 3 is within monitoring range
           * and so on...
           */
          result->dashcamOutParams.tracksWithinMonRange |=  (1<<(tid));

          // if our track is moving towards the vehicle in the y direction
          if (result->trackerOutParams.tList[i].velY < -velThreshold){

              /*
               * Possible algorithm improvement: trigger the cam if track moves
               * not consistently in the x direction with minimal y direction movement
               * radially towards the device
              */

              // Subtract one from velocity buffer if sum is not over the limit
              if(result->dashcamBufferParams.yVelRunningSums[tid] < -yVelRunningSumMax){
                  result->dashcamBufferParams.yVelRunningSums[tid] = -yVelRunningSumMax;
              }
              else{
                  result->dashcamBufferParams.yVelRunningSums[tid] -= (1*velSensitivity);
              }

              // If our track has been moving consistently towards vehicle (vVelRunningSums is negative)
              if(result->dashcamBufferParams.yVelRunningSums[tid] < 0){

                  /*
                   * Bit shift to denote which tracks are triggering the cam:
                   * example: 00000001 = track 1 is triggering cam
                   * example: 00000010 = track 2 is triggering cam
                   * and so on...
                   */

                  result->dashcamOutParams.tracksTriggeringCam |= (1<<(tid));
              }
          }
          else{
              // Track is not moving towards vehicle. add one to buffer
              if(result->dashcamBufferParams.yVelRunningSums[tid] > yVelRunningSumMax){
                  result->dashcamBufferParams.yVelRunningSums[tid] = yVelRunningSumMax;
              }
              else{
                  result->dashcamBufferParams.yVelRunningSums[tid] +=2;
              }
          }
      }

      // If our track is within the instant trigger range...
      if (result->trackerOutParams.tList[i].posY < triggerRange){
          /*
           * Bit shift to denote which tracks are within instant trigger range:
           * example: 00000001 = track 1 is within instant trigger range
           * example: 00000010 = track 2 is within instant trigger range
           * example: 00000100 = track 3 is within instant trigger range
           * and so on...
           */

          result->dashcamOutParams.tracksWithinTriggerRange |= (1<<(tid));
      }
    }
}
