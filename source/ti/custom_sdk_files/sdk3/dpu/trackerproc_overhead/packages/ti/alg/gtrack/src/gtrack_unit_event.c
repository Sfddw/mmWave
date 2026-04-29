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

#include <ti/alg/gtrack/gtrack.h>
#include <ti/alg/gtrack/include/gtrack_int.h>

/**
 *  @b Description
 *  @n
 *		GTRACK Module calls this function to run GTRACK unit level state machine
 *
 *  @param[in]  handle
 *		This is handle to GTARCK unit
 *  @param[in]  num
 *		This is number of associated measurements
 *  @param[in]  numReliable
 *		This is number of reliable (dynamic AND unique) measurements
 *  @param[in]  numDynamic
 *		This is number of dynamic measurements
 *
 *  \ingroup GTRACK_ALG_UNIT_FUNCTION
 *
 *  @retval
 *      None
 */
void gtrack_unitEvent(void *handle, uint16_t num, uint16_t numReliable, uint16_t numDynamic)
{
    GtrackUnitInstance       *inst;
    GTRACK_cartesian_position posW;
    uint16_t                  thre;
    uint16_t                  numBoxes;
    bool                      isInsideBoundary = false;
    bool                      isInsideStatic   = false;
    bool                      hit              = false;

    // Added logic to reset sleep2free counter
    float    alphaFineMotionDet       = 0.05f;
    uint16_t numStaticPtsHistoryThres = 3;
    uint16_t numStaticPts;
    numStaticPts = num - numDynamic;


    inst = (GtrackUnitInstance *)handle;

    if (inst->transormParams->transformationRequired)
    {
        gtrack_censor2world((GTRACK_cartesian_position *)inst->S_hat, inst->transormParams, &posW);
    }
    else
    {
        memcpy(&posW, &inst->S_hat, sizeof(GTRACK_cartesian_position));
    }

    for (numBoxes = 0; numBoxes < inst->sceneryParams->numBoundaryBoxes; numBoxes++)
    {
        if (gtrack_isPointInsideBox(&posW, &inst->sceneryParams->boundaryBox[numBoxes]))
        {
            isInsideBoundary = true;
            break;
        }
    }
    if (isInsideBoundary)
        inst->outside2freeCount = 0;
    else
    {
        inst->outside2freeCount++;
        if (inst->outside2freeCount >= inst->stateParams->exit2freeThre)
        {
            inst->state = TRACK_STATE_FREE;
#ifdef GTRACK_LOG_ENABLED
            if (inst->verbose & VERBOSE_STATE_INFO)
                gtrack_log(GTRACK_VERBOSE_DEBUG, "%llu: uid[%d] OUTSIDE => FREE\n", inst->heartBeatCount, inst->uid);
#endif
        }
    }

    switch (inst->state)
    {
        case TRACK_STATE_DETECTION:
            if (numReliable > 3)
            {
                /* Hit Event */
                inst->detect2freeCount = 0;
                inst->detect2activeCount++;
                if (inst->detect2activeCount > inst->stateParams->det2actThre)
                {
                    inst->state = TRACK_STATE_ACTIVE;
#ifdef GTRACK_LOG_ENABLED
                    if (inst->verbose & VERBOSE_STATE_INFO)
                        gtrack_log(GTRACK_VERBOSE_DEBUG, "%llu: uid[%d] DET=>ACTIVE\n", inst->heartBeatCount, inst->uid);
#endif
                }
            }
            else
            {
                if (numReliable == 0)
                {
                    /* Miss */
                    inst->detect2freeCount++;
                    if (inst->detect2activeCount > 0)
                        inst->detect2activeCount--;

                    if (inst->detect2freeCount > inst->stateParams->det2freeThre)
                    {
                        inst->state = TRACK_STATE_FREE;
#ifdef GTRACK_LOG_ENABLED
                        if (inst->verbose & VERBOSE_STATE_INFO)
                            gtrack_log(GTRACK_VERBOSE_DEBUG, "%llu: uid[%d] DET (%d > %d) => FREE\n", inst->heartBeatCount, inst->uid, inst->detect2freeCount, inst->stateParams->det2freeThre);
#endif
                    }
                }
                else
                    inst->detect2freeCount = 0;
            }
            break;

        case TRACK_STATE_ACTIVE:

            for (numBoxes = 0; numBoxes < inst->sceneryParams->numStaticBoxes; numBoxes++)
            {
                if (gtrack_isPointInsideBox(&posW, &inst->sceneryParams->staticBox[numBoxes]))
                {
                    isInsideStatic = true;
                    break;
                }
            }

            if (inst->stateParams->sleep2freeThre != 0)
            {
                if (inst->isTargetStatic)
                {
                    inst->sleep2freeCount++;

                    inst->numStaticPtsHistory = (uint16_t)((1 - alphaFineMotionDet) * inst->numStaticPtsHistory + (alphaFineMotionDet)*numStaticPts * 15);
                    if (inst->numStaticPtsHistory > numStaticPtsHistoryThres)
                        inst->sleep2freeCount = 0;

                    if (isInsideStatic)
                        thre = inst->stateParams->sleep2freeThre;
                    else
                        thre = inst->stateParams->exit2freeThre;

                    if (inst->confidenceLevel < inst->confidenceLevelThreshold)
                        thre = inst->stateParams->exit2freeThre;

                    if (inst->sleep2freeCount > thre)
                    {
                        inst->state = TRACK_STATE_FREE;
#ifdef GTRACK_LOG_ENABLED
                        if (inst->verbose & VERBOSE_STATE_INFO)
                            gtrack_log(GTRACK_VERBOSE_DEBUG, "%llu: uid[%d] ACTIVE (SLEEP %d > %d) => FREE\n", inst->heartBeatCount, inst->uid, inst->sleep2freeCount, thre);
#endif
                        break;
                    }
                }
                else
                    inst->sleep2freeCount = 0;
            }
            /* Hit or Miss? */
            if (inst->isTargetStatic)
            {
                /* For static target, any point (dynamic or static) is a hit */
                if (num)
                {
                    hit = true;
                }
            }
            else
            {
                /* For dynamic target, we need dynamic points */
                if (numDynamic)
                {
                    hit = true;
                }
            }

            if (hit == true)
            {
                /* Hit Event */
                inst->active2freeCount = 0;
            }
            else
            {
                /* Miss */
                inst->active2freeCount++;

                /* Set threshold based on whether target is static, or is in exit zone */
                if (isInsideStatic)
                {
                    if (inst->isTargetStatic)
                        /* If target is static and inside the static box */
                        thre = inst->stateParams->static2freeThre;
                    else
                        /* Normal moving target */
                        thre = inst->stateParams->active2freeThre;
                }
                else
                    /* Exit zone threshold */
                    thre = inst->stateParams->exit2freeThre;

                if (inst->active2freeCount > thre)
                {
                    inst->state = TRACK_STATE_FREE;
#ifdef GTRACK_LOG_ENABLED
                    if (inst->verbose & VERBOSE_STATE_INFO)
                        gtrack_log(GTRACK_VERBOSE_DEBUG, "%llu: uid[%d] ACTIVE (%d > %d) => FREE\n", inst->heartBeatCount, inst->uid, inst->active2freeCount, thre);
#endif
                }
            }
            break;

        default:
            break;
    }
}
