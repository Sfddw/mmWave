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

/* Header file with #defines specific to near range gesture demo with minor changes in pre-proc and post-proc steps */

#ifndef CLASSIFIERPREPOSTPROC_H
#define CLASSIFIERPREPOSTPROC_H

/* Number of classes in the demo */
#define CLASSIFIER_NUM_CLASSES 7

/* Number of features used for classfication */
#define CLASSIFIER_NUM_FEATURES 5

/* Number of frames after classification happens/ number of frames taken together for classification */
#define CLASSIFIER_NUM_FRAMES 15

/* Number of frames to be considered in post-processing */
#define NUM_FRAMES_POSTPROC 10

/* The below values are the probability thresholds for a gesture to be detected */
static float GESTURE_PROBABILITY_THRESHOLDS[CLASSIFIER_NUM_CLASSES] = {
    0.99, // Threshold for No Gesture
    0.75,
    0.75,
    0.8,
    0.8,
    0.75,
    0.75
};

/* The below values are the count thresholds for a gesture to be detected */
static uint8_t GESTURE_COUNT_THRESHOLDS[CLASSIFIER_NUM_CLASSES] = {
    10, // Threshold for No Gesture
    6,
    6,
    6,
    6,
    6,
    6
};

/**
 *  @b Description
 *  @n
 *        Function pre-processing the data for classifier
 */
void classifier_pre_proc();

/**
 *  @b Description
 *  @n
 *        Function for post-processing the data from classifier
 */
void classifier_post_proc();

#endif
