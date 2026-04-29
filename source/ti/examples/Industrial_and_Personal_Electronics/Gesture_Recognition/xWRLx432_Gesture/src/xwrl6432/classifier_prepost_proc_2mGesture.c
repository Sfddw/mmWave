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

/* File which has functions of classifier pre-proc and post proc defined for K2O demo */

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <assert.h>

#include "gesture_recognition.h"
#include "classifier_prepost_proc.h"
#ifdef GESTURE2M_DEMO
float                  meanFeat[5] = { 0.786907054, -0.430818488, -0.656754215, 7.865921774, 31.1796105 }; // Mean to be used by classifier - fixed distance
float                  stdFeat[5]  = { 2.629609589, 2.297838546, 2.410174313, 10.22758832, 1.240490348 }; // Standard deviation to be used by classifier - fixed distance
extern MmwDemo_MSS_MCB gMmwMssMCB;
extern uint32_t        gMmwDemoFrameCntGesture;

/**
 *  @b Description
 *  @n
 *        Function pre-processing the data for classifier
 */
void classifier_pre_proc()
{
    uint16_t i;
    if (gMmwDemoFrameCntGesture < CLASSIFIER_NUM_FRAMES)
    {
        gMmwMssMCB.classifierInput[gMmwDemoFrameCntGesture * CLASSIFIER_NUM_FEATURES]     = (gMmwMssMCB.featOutput->dopplerAvg - meanFeat[0]) / stdFeat[0];
        gMmwMssMCB.classifierInput[gMmwDemoFrameCntGesture * CLASSIFIER_NUM_FEATURES + 1] = (gMmwMssMCB.featOutput->azimWtMean - meanFeat[1]) / stdFeat[1];
        gMmwMssMCB.classifierInput[gMmwDemoFrameCntGesture * CLASSIFIER_NUM_FEATURES + 2] = (gMmwMssMCB.featOutput->elevWtMean - meanFeat[2]) / stdFeat[2];
        gMmwMssMCB.classifierInput[gMmwDemoFrameCntGesture * CLASSIFIER_NUM_FEATURES + 3] = (gMmwMssMCB.featOutput->numPoints - meanFeat[3]) / stdFeat[3];
        gMmwMssMCB.classifierInput[gMmwDemoFrameCntGesture * CLASSIFIER_NUM_FEATURES + 4] = (gMmwMssMCB.featOutput->rangeAvg - meanFeat[4]) / stdFeat[4];
    }
    else
    {
        for (i = 0; i < CLASSIFIER_NUM_FRAMES * CLASSIFIER_NUM_FEATURES - CLASSIFIER_NUM_FEATURES; ++i)
        {
            gMmwMssMCB.classifierInput[i] = gMmwMssMCB.classifierInput[i + CLASSIFIER_NUM_FEATURES];
        }
        gMmwMssMCB.classifierInput[CLASSIFIER_NUM_FRAMES * CLASSIFIER_NUM_FEATURES - CLASSIFIER_NUM_FEATURES]     = (gMmwMssMCB.featOutput->dopplerAvg - meanFeat[0]) / stdFeat[0];
        gMmwMssMCB.classifierInput[CLASSIFIER_NUM_FRAMES * CLASSIFIER_NUM_FEATURES - CLASSIFIER_NUM_FEATURES + 1] = (gMmwMssMCB.featOutput->azimWtMean - meanFeat[1]) / stdFeat[1];
        gMmwMssMCB.classifierInput[CLASSIFIER_NUM_FRAMES * CLASSIFIER_NUM_FEATURES - CLASSIFIER_NUM_FEATURES + 2] = (gMmwMssMCB.featOutput->elevWtMean - meanFeat[2]) / stdFeat[2];
        gMmwMssMCB.classifierInput[CLASSIFIER_NUM_FRAMES * CLASSIFIER_NUM_FEATURES - CLASSIFIER_NUM_FEATURES + 3] = (gMmwMssMCB.featOutput->numPoints - meanFeat[3]) / stdFeat[3];
        gMmwMssMCB.classifierInput[CLASSIFIER_NUM_FRAMES * CLASSIFIER_NUM_FEATURES - CLASSIFIER_NUM_FEATURES + 4] = (gMmwMssMCB.featOutput->rangeAvg - meanFeat[4]) / stdFeat[4];
    }
}

/**
 *  @b Description
 *  @n
 *        Function for post-processing the data from classifier
 */
void classifier_post_proc()
{
    uint8_t i, j, confSum;

    // Shift the existing values
    for (i = 0; i < (NUM_FRAMES_POSTPROC - 1) * CLASSIFIER_NUM_CLASSES; i++)
    {
        gMmwMssMCB.classifierMatrix[i] = gMmwMssMCB.classifierMatrix[i + CLASSIFIER_NUM_CLASSES];
    }

    // Add the values for the current frame
    for (i = 0; i < CLASSIFIER_NUM_CLASSES; i++)
    {
        if (gMmwMssMCB.classifierProbability[i] >= GESTURE_PROBABILITY_THRESHOLDS[i])
        {
            gMmwMssMCB.classifierMatrix[(NUM_FRAMES_POSTPROC - 1) * CLASSIFIER_NUM_CLASSES + i] = 1;
        }
        else
        {
            gMmwMssMCB.classifierMatrix[(NUM_FRAMES_POSTPROC - 1) * CLASSIFIER_NUM_CLASSES + i] = 0;
        }
    }

    // Set the deault to be no gesture
    gMmwMssMCB.classifierOutput[0] = 0;

    // Loop to find if a gesture occured based on count values programmed
    for (i = 0; i < CLASSIFIER_NUM_CLASSES; i++)
    {
        confSum = 0;

        for (j = 0; j < NUM_FRAMES_POSTPROC; j++)
        {
            confSum += gMmwMssMCB.classifierMatrix[j * CLASSIFIER_NUM_CLASSES + i];
        }

        // Sum must be larger than count threshold to be considered a gesture
        if (confSum > GESTURE_COUNT_THRESHOLDS[i])
        {
            gMmwMssMCB.classifierOutput[0] = i;
            memset(gMmwMssMCB.classifierMatrix, 0, sizeof(uint8_t) * NUM_FRAMES_POSTPROC * CLASSIFIER_NUM_CLASSES);
        }
    }
}

#endif
