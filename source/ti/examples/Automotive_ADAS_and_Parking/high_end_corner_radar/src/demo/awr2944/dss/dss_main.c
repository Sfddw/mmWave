/**
 *   @file  dss_main.c
 *
 *   @brief
 *      This is the main file which implements the millimeter wave Demo
 *
 *  \par
 *  NOTE:
 *      (C) Copyright 2020 - 2024 Texas Instruments, Inc.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *    Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 *    Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the
 *    distribution.
 *
 *    Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 *  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 *  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/**************************************************************************
 *************************** Include Files ********************************
 **************************************************************************/

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

/* MCU PLUS SDK Include Files */
#include <kernel/dpl/CycleCounterP.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/TaskP.h>
#include <kernel/dpl/TimerP.h>
#include "FreeRTOS.h"
#include "task.h"

/* Sysconfig include files*/
#include "dssgenerated/ti_drivers_config.h"
#include "dssgenerated/ti_board_config.h"
#include "dssgenerated/ti_drivers_open_close.h"
#include "dssgenerated/ti_board_open_close.h"

/* mmWave SDK Include Files: */
#include <ti/common/syscommon.h>
#include <ti/common/mmwavesdk_version.h>
#include <ti/utils/mathutils/mathutils.h>

/* Demo Include Files */
#include "../../datapath/dpc/objdethwaDDMA/objectdetection.h"
#include "../common/mmw_config.h"
#include "mmw_dss.h"
#include "../common/mmw_common.h"

#ifndef MMWAVELINK_ON_MSS
#include "../../utils/mmwdemo_rfparser.h"
#include "../../utils/mmwdemo_adcconfig.h"
#include "../../utils/mmwdemo_monitor.h"
#include "../common/chirp_design_HECR.h"
#include "../common/mmw_link_mon.h"
#endif

#ifdef DSS_ECC_ESM_ENABLE
#include <sdl/dpl/sdl_dpl.h>
#include <kernel/dpl/TimerP.h>
#include <kernel/dpl/DebugP.h>
#include <sdl/sdl_ecc.h>
#include "../common/dpl_interface.h"
#include <sdl/include/sdl_types.h>
#include <sdl/include/awr294x/sdlr_dss_ecc_agg.h>
#endif

#ifdef SOC_AWR2944
#define DSS_L3_U_SIZE (0x280000U)
#else
#define DSS_L3_U_SIZE (0x200000U)
#endif

/*Size of calibration data*/
#define CALIB_DATA_SIZE (1280U)

/**
 * @brief Task Priority settings:
 */
#define MMWDEMO_DPC_OBJDET_DPM_TASK_PRIORITY 5

/*! L3 RAM buffer for object detection DPC */
#define DSS_L3_PROC_CHAIN (DSS_L3_U_SIZE - SYS_COMMON_HSRAM_SIZE - CALIB_DATA_SIZE)
uint8_t *gMmwL3 = (uint8_t *)((uint32_t)0x88000000);

/*! L2 RAM buffer for object detection DPC */
#define MMWDEMO_OBJDET_L2RAM_SIZE (86U * 1024U) // 96U*1024U - 90U * 1024U
uint8_t gDPC_ObjDetL2Heap[MMWDEMO_OBJDET_L2RAM_SIZE];

/* EDMA 4K silicon bug related : Align heap to 4K address boundary so that
 * non heap related changes (such as program code) does not alter the 4K related
 * behavior */
#pragma DATA_ALIGN(gDPC_ObjDetL2Heap, 4096U);
#pragma DATA_SECTION(gDPC_ObjDetL2Heap, ".dpc_l2Heap");

/*! HSRAM for processing results */
#pragma DATA_SECTION(gHSRAM, ".demoSharedMem");
#pragma DATA_ALIGN(gHSRAM, 64U);

MmwDemo_calibData gCalibDataStoragetoMss __attribute__((aligned(8), section(".calibSharedMem")));

/**
 * @brief
 *  Global Variable for HSRAM buffer used to share results to remote
 */
MmwDemo_HSRAM gHSRAM;

/* Task declarations */
#define MMWDEMO_DSS_INIT_TASK_PRI        (1U)
#define MMWDEMO_DSS_INIT_TASK_STACK_SIZE (1 * 1024u)
#define MMWDEMO_DPM_TASK_PRI             (5U)
#define MMWDEMO_DPM_TASK_STACK_SIZE      (1 * 1024u)

/* Stack for tasks */
StackType_t gMmwDemo_dssInitTaskStack[MMWDEMO_DSS_INIT_TASK_STACK_SIZE] __attribute__((aligned(64)));
StackType_t gMmwDemo_dpmTaskStack[MMWDEMO_DPM_TASK_STACK_SIZE] __attribute__((aligned(64)));

/**************************************************************************
 *************************** Global Definitions ***************************
 **************************************************************************/

/**
 * @brief
 *  Global Variable for tracking information required by the mmw Demo
 */
#ifndef MMWAVELINK_ON_MSS
#pragma DATA_SECTION(gMmw_MCB, ".dssMCB");
#endif
MmwDemo_DSS_MCB gMmw_MCB;

/**
 * @brief
 *  Global Variable for DPM result buffer
 */
DPM_Buffer resultBuffer;


#ifndef MMWAVELINK_ON_MSS
extern int32_t MmwDemo_initLink(void);

extern int32_t MmwDemo_openSensor(bool isFirstTimeOpen);
extern int32_t MmwDemo_configSensor(void);
extern int32_t MmwDemo_startSensor(void);

extern int32_t MmwDemo_loadDatapathConfig(void);
#endif

/**
 * @brief
 *  Global Variable for DPC result buffer
 */
extern DPC_ObjectDetection_ExecuteResult *gExecuteResults;

/*! @brief   Semaphore Object to handle Calibration Restore */
SemaphoreP_Object gCalibRestoreSemHandle;

/*! @brief   Semaphore Object to handle Calibration Save Acknowledgement */
SemaphoreP_Object gCalibSaveAckSemHandle;

/*! @brief   Semaphore Object to handle DPC state */
SemaphoreP_Object gDPCStateSemHandle;

uint32_t gDPCState;

uint8_t gMsgBuf[DPM_BUFFER_MAX_SIZE] = { 0 };

extern uint16_t gRemoteCoreEndPt[CSL_CORE_ID_MAX];

/**************************************************************************
 ******************* Millimeter Wave Demo Functions Prototype *******************
 **************************************************************************/
static void MmwDemo_dssInitTask(void *args);
static void MmwDemo_DPC_ObjectDetection_reportFxn(
    void    *data,
    uint16_t dataLen);

static void MmwDemo_updateObjectDetStats(
    DPC_ObjectDetection_Stats    *currDpcStats,
    MmwDemo_output_message_stats *outputMsgStats);

static int32_t MmwDemo_copyResultToHSRAM(
    MmwDemo_HSRAM                     *ptrHsramBuffer,
    DPC_ObjectDetection_ExecuteResult *result,
    MmwDemo_output_message_stats      *outStats);

#ifndef MMWAVELINK_ON_MSS
static void MmwDemo_DPC_ObjectDetection_dpmTask(void *args);
#endif

#ifdef LVDS_STREAM
static void MmwDemo_checkEdmaErrors(void);
#endif

/*! \brief Frame Start Hardware Interrupt Object */
HwiP_Object MMwDemo_FrameStartHwiObject;

/**************************************************************************
 ************************* Millimeter Wave Demo Functions **********************
 **************************************************************************/
#ifdef LVDS_STREAM
#if HECR_LVDS_IS_SW_ENABLED
/**
 *  @b Description
 *  @n
 *      Transmit user data over LVDS interface.
 *
 *  @param[in]  subFrameIndx Sub-frame index
 *  @param[in]  dpcResults   pointer to DPC result
 *
 */
void MmwDemo_transferLVDSUserData(uint8_t                            subFrameIndx,
                                  DPC_ObjectDetection_ExecuteResult *dpcResults)
{
    int32_t                    errCode;
    DPC_ObjectDetection_Stats *stats;
    pointCloudRadialCompact   *objOut;
    DPIF_PointCloudSideInfo   *objOutSideInfo;

    stats          = (DPC_ObjectDetection_Stats *)dpcResults->stats;
    objOut         = (pointCloudRadialCompact *)dpcResults->pointCloudRadialCompactList;
    objOutSideInfo = (DPIF_PointCloudSideInfo *)dpcResults->objOutSideInfo;

    /* Delete previous SW session if it exists. SW session is being
       reconfigured every frame because number of detected objects
       may change from frame to frame which implies that the size of
       the streamed data may change. */
    if (gMmw_MCB.lvdsStream.swSessionHandle != NULL)
    {
        MmwDemo_LVDSStreamDeleteSwSession();
    }

    /* Configure SW session for this subframe */
    if (MmwDemo_LVDSStreamSwConfig(dpcResults->numObjOut,
                                   objOut,
                                   objOutSideInfo) < 0)
    {
        DebugP_log("Failed LVDS stream SW configuration for sub-frame %d\n", subFrameIndx);
        MmwDemo_debugAssert(0);
        return;
    }

    /* Populate user data header that will be streamed out*/
    gMmw_MCB.lvdsStream.userDataHeader->frameNum    = stats->frameStartIntCounter;
    gMmw_MCB.lvdsStream.userDataHeader->detObjNum   = dpcResults->numObjOut;
    gMmw_MCB.lvdsStream.userDataHeader->subFrameNum = (uint16_t)dpcResults->subFrameIdx;

    /* If SW LVDS stream is enabled, start the session here. User data will immediately
       start to stream over LVDS.*/
    if (CBUFF_activateSession(gMmw_MCB.lvdsStream.swSessionHandle, &errCode) < 0)
    {
        DebugP_log("Failed to activate CBUFF session for LVDS stream SW. errCode=%d\n", errCode);
        MmwDemo_debugAssert(0);
        return;
    }
}
#endif

/**
 *  @b Description
 *  @n
 *      Checks for EDMA errors, used on devices where error interrupts are not connected
 *      to the CPU. Current use case is for LVDS, note it is not very useful to
 *      check for edma errors within the CBUFF session completion interrupts
 *      because they will not happen if edma had errors. So this API should be
 *      called at opportune places in the application code, typically at some time
 *      later than the triggering of the session when it is roughly expected that
 *      the session would have completed by that time.
 */
static void MmwDemo_checkEdmaErrors(void)
{
    bool     isAnyError = false;
    uint32_t baseAddr   = 0U;

    baseAddr = EDMA_getBaseAddr(gMmw_MCB.edmaHandle);
    DebugP_assert(baseAddr != 0);

    isAnyError = ((EDMA_getErrIntrStatus(baseAddr) != 0U) ||
                  (EDMA_errIntrHighStatusGet(baseAddr) != 0U));

    if (isAnyError == true)
    {
        DebugP_log("EDMA channel controller has errors, see gMmw_MCB.EDMA_errorInfo\n");
        MmwDemo_debugAssert(0);
    }
}
#endif

/**
 *  @b Description
 *  @n
 *      DPM Registered Report Handler. The DPM Module uses this registered function to notify
 *      the application about DPM reports.
 *
 *  @param[in]  reportType
 *      Report Type
 *  @param[in]  instanceId
 *      Instance Identifier which generated the report
 *  @param[in]  errCode
 *      Error code if any.
 *  @param[in] arg0
 *      Argument 0 interpreted with the report type
 *  @param[in] arg1
 *      Argument 1 interpreted with the report type
 *
 *  @retval
 *      Not Applicable.
 */
static void MmwDemo_DPC_ObjectDetection_reportFxn(void *data, uint16_t dataLen)
{
#ifndef MMWAVELINK_ON_MSS
    uint32_t msg = *((uint32_t *)data);
    if (dataLen == sizeof(MMWave_CalibrationData))
    {
        gMmw_MCB.cfg.calibrationDataCfg = *((MMWave_CalibrationData *)data);
        SemaphoreP_post(&gCalibRestoreSemHandle);
    }
    else if (msg == MMWDEMO_CALIBSAVEACK)
    {
        SemaphoreP_post(&gCalibSaveAckSemHandle);
    }
#endif

    memcpy((void *)gMsgBuf, (void *)data, dataLen);
    SemaphoreP_post(&gDPCStateSemHandle);
}

#ifdef MMWAVELINK_ON_MSS
/**
 *  @b Description
 *  @n
 *      DPC Execution Finite State Machine (FSM).
 *      Following DPC States are valid and handled in this function:
 *      1. MMWDEMO_DPC_COMMONCFG:
 *          a. DPC waits for the commong cfg to be available from MSS.
 *          b. Store the commonCfg in DPC Object.
 *          c. Update the DPC State, and sends the ack back to MSS.
 *      2. MMWDEMO_DPC_CFG:
 *          a. DPC waits for the preStart cfg to be available from MSS.
 *          b. Configure the DPUs amd start the DPC.
 *          c. Update the DPC State, and sends the ack back to MSS.
 *      3. MMWDEMO_DPC_EXECUTE:
 *          a. DPU process functions are executed in this state.
 *          b. MSS is notified after the results of each frame/subrame are ready.
 *
 *  @retval
 *      Not Applicable.
 */
void MmwDemo_DPC_ObjectDetection(void)
{
    int32_t                            retVal;
    uint32_t                           msg = 0;
    DPC_ObjectDetection_ExecuteResult *result;
    volatile uint32_t                  startTime;

    while (1)
    {
        switch (gDPCState)
        {
            case MMWDEMO_DPC_COMMONCFG:
            {
                /* Wait for the common cfg to be available. */
                SemaphoreP_pend(&gDPCStateSemHandle, SystemP_WAIT_FOREVER);
                retVal = DPC_ObjectDetection_ioctl(gMmw_MCB.dataPathObj.objDetDpcHandle,
                                                   DPC_OBJDET_IOCTL__STATIC_PRE_START_COMMON_CFG,
                                                   gMsgBuf,
                                                   sizeof(DPC_ObjectDetection_PreStartCommonCfg));
                if (retVal < 0)
                {
                    DebugP_log("DPC Error:%d\n", retVal);
                    DebugP_assert(0);
                }

                /* Update the sensor state */
                gDPCState = MMWDEMO_DPC_CFG;

                /* Send the acknowledgement */
                msg    = MMWDEMO_DPC_COMMONCFG;
                retVal = DPM_send(gMmw_MCB.dataPathObj.objDetDpmHandle, (void *)(&msg), sizeof(uint32_t), CSL_CORE_ID_R5FSS0_0);
                DebugP_assert(0U == retVal);
                break;
            }

            case MMWDEMO_DPC_CFG:
            {
                /* Wait for the preStart Cfg to be available */
                SemaphoreP_pend(&gDPCStateSemHandle, SystemP_WAIT_FOREVER);
                retVal = DPC_ObjectDetection_ioctl(gMmw_MCB.dataPathObj.objDetDpcHandle,
                                                   DPC_OBJDET_IOCTL__STATIC_PRE_START_CFG,
                                                   gMsgBuf,
                                                   sizeof(DPC_ObjectDetection_PreStartCfg));
                if (retVal < 0)
                {
                    DebugP_log("DPC Error:%d\n", retVal);
                    DebugP_assert(0);
                }

                /* config done, start the DPC */
                retVal = DPC_ObjectDetection_start(gMmw_MCB.dataPathObj.objDetDpcHandle);
                if (retVal < 0)
                {
                    DebugP_log("DPC Error:%d\n", retVal);
                    DebugP_assert(0);
                }

                /* Update the sensor state */
                gDPCState = MMWDEMO_DPC_EXECUTE;

                /* Send the acknowledgement */
                msg = MMWDEMO_DPC_CFG;
                // retVal = DPM_send(gMmw_MCB.dataPathObj.objDetDpmHandle, (void*)(gMsgBuf), sizeof(DPC_ObjectDetection_PreStartCfg), CSL_CORE_ID_R5FSS0_0);
                retVal = DPM_send(gMmw_MCB.dataPathObj.objDetDpmHandle, (void *)(&msg), sizeof(uint32_t), CSL_CORE_ID_R5FSS0_0);
                DebugP_assert(0U == retVal);
                break;
            }

            case MMWDEMO_DPC_EXECUTE:
                /* Process the ADC Data and get the detected objects. */
                retVal = DPC_ObjectDetection_execute(gMmw_MCB.dataPathObj.objDetDpcHandle, &resultBuffer);
                if (retVal < 0)
                {
                    DebugP_log("DPC Error:%d\n", retVal);
                    DebugP_assert(0);
                }

                result = (DPC_ObjectDetection_ExecuteResult *)resultBuffer.ptrBuffer[0];

                /* Get the time stamp before copy data to HSRAM */
                startTime = CycleCounterP_getCount32();

                /* Update processing stats and added it to buffer 1*/
                MmwDemo_updateObjectDetStats(result->stats,
                                             &gMmw_MCB.dataPathObj.subFrameStats[result->subFrameIdx]);

                /* Cache invalidation for gHSRAM needed to avoid incoherency issues between DSS and MSS */
                CacheP_inv(&gHSRAM, SYS_COMMON_HSRAM_SIZE, CacheP_TYPE_ALL);

                /* Copy result data to HSRAM */
                if ((retVal = MmwDemo_copyResultToHSRAM(&gHSRAM, result, &gMmw_MCB.dataPathObj.subFrameStats[result->subFrameIdx])) >= 0)
                {
                    /* Update interframe margin with HSRAM copy time */
                    gHSRAM.outStats.interFrameProcessingMargin -= ((CycleCounterP_getCount32() - startTime) / DSP_CLOCK_MHZ);

                    /* Update DPM buffer */
                    resultBuffer.ptrBuffer[0] = (uint8_t *)&gHSRAM.result;
                    resultBuffer.ptrBuffer[1] = (uint8_t *)&gHSRAM.outStats;
                    resultBuffer.size[1]      = sizeof(MmwDemo_output_message_stats);

                    /* Notify the MSS that datapath processing is completed for a frame */
                    msg    = MMWDEMO_DPC_RESULT;
                    retVal = DPM_send(gMmw_MCB.dataPathObj.objDetDpmHandle, (void *)(&resultBuffer), sizeof(DPM_Buffer), CSL_CORE_ID_R5FSS0_0);
                    DebugP_assert(0U == retVal);
                }
                else
                {
                    DebugP_assert(0);
                }

                break;
            default:
                DebugP_assert(0);
        }
    }
}

#else

/**
 *  @b Description
 *  @n
 *      DPM Execution Task. DPM execute results are processed here:
 *      a) Update states based on timestamp from DPC.
 *      b) Copy results to shared memory to be shared with MSS.
 *      c) Send Results to MSS by calling DPM_sendResult()
 *
 *  @retval
 *      Not Applicable.
 */
static void MmwDemo_DPC_ObjectDetection_dpmTask(void *args)
{
    int32_t                            retVal;
    DPC_ObjectDetection_ExecuteResult *result;
    volatile uint32_t                  startTime;

    while (1)
    {
        retVal = DPC_ObjectDetection_execute(gMmw_MCB.dataPathObj.objDetDpcHandle, &resultBuffer);
        if (retVal < 0)
        {
            DebugP_log("DPC Error:%d\n", retVal);
            DebugP_assert(0);
        }

        result = (DPC_ObjectDetection_ExecuteResult *)resultBuffer.ptrBuffer[0];

        /* Get the time stamp before copy data to HSRAM */
        startTime = CycleCounterP_getCount32();

        /* Update processing stats and added it to buffer 1*/
        MmwDemo_updateObjectDetStats(result->stats,
                                     &gMmw_MCB.dataPathObj.subFrameStats[result->subFrameIdx]);

        /* Cache invalidation for gHSRAM needed to avoid incoherency issues between DSS and MSS */
        CacheP_inv(&gHSRAM, SYS_COMMON_HSRAM_SIZE, CacheP_TYPE_ALL);

        /* Copy result data to HSRAM */
        if ((retVal = MmwDemo_copyResultToHSRAM(&gHSRAM, result, &gMmw_MCB.dataPathObj.subFrameStats[result->subFrameIdx])) >= 0)
        {
            /* Update interframe margin with HSRAM copy time */
            gHSRAM.outStats.interFrameProcessingMargin -= ((CycleCounterP_getCount32() - startTime) / DSP_CLOCK_MHZ);

            /* Update DPM buffer */
            resultBuffer.ptrBuffer[0] = (uint8_t *)&gHSRAM.result;
            resultBuffer.ptrBuffer[1] = (uint8_t *)&gHSRAM.outStats;
            resultBuffer.size[1]      = sizeof(MmwDemo_output_message_stats);

#ifdef LVDS_STREAM
            if (gMmw_MCB.subFrameCfg[result->subFrameIdx].lvdsStreamCfg.dataFmt != MMW_DEMO_LVDS_STREAM_CFG_DATAFMT_DISABLED)
            {
                /* check Edma errors (which are considered fatal) for the current sub-frame's
                 * h/w session that is expected to be completed by now */
                MmwDemo_checkEdmaErrors();

                /* Pend for completion of h/w session, generally this will not wait
                 * because of time spent doing inter-frame processing is expected to
                 * be bigger than the transmission of the h/w session */
                SemaphoreP_pend(&gMmw_MCB.lvdsStream.hwFrameDoneSemHandle, SystemP_WAIT_FOREVER);
            }

#if HECR_LVDS_IS_SW_ENABLED
            /* Transfer data on LVDS if s/w session is enabled for the current sub-frame */
            if (gMmw_MCB.subFrameCfg[result->subFrameIdx].lvdsStreamCfg.isSwEnabled == 1)
            {
                MmwDemo_transferLVDSUserData(result->subFrameIdx, result);
            }
#endif
#endif
            /* Notify the MSS that datapath processing is completed for a frame */
            retVal = DPM_send(gMmw_MCB.dataPathObj.objDetDpmHandle, (void *)(&resultBuffer), sizeof(DPM_Buffer), CSL_CORE_ID_R5FSS0_0);
            DebugP_assert(0U == retVal);
        }
        else
        {
            DebugP_assert(0);
        }
    }
}
#endif

/**
 *  @b Description
 *  @n
 *      Update stats based on the stats from DPC
 *
 *  @param[in]  currDpcStats        Pointer to DPC status
 *  @param[in]  outputMsgStats      Pointer to Output message stats
 *
 *  @retval
 *      Not Applicable.
 */
void MmwDemo_updateObjectDetStats(
    DPC_ObjectDetection_Stats    *currDpcStats,
    MmwDemo_output_message_stats *outputMsgStats)
{
    static uint32_t prevInterFrameEndTimeStamp = 0U;

    /* Calculate interframe proc time */
    outputMsgStats->interFrameProcessingTime =
        (currDpcStats->interFrameEndTimeStamp - currDpcStats->interFrameStartTimeStamp) / DSP_CLOCK_MHZ; /* In micro seconds */

    outputMsgStats->interChirpProcessingMargin = currDpcStats->interChirpProcessingMargin / DSP_CLOCK_MHZ;

    /* Calculate interFrame processing Margin for previous frame, but saved to current frame */
    outputMsgStats->interFrameProcessingMargin =
        (currDpcStats->frameStartTimeStamp - prevInterFrameEndTimeStamp - currDpcStats->subFramePreparationCycles) / DSP_CLOCK_MHZ;

    prevInterFrameEndTimeStamp = currDpcStats->interFrameEndTimeStamp;
}


/**
 *  @b Description
 *  @n
 *      Copy DPC results and output stats to HSRAM to share with MSS
 *
 *  @param[in]  ptrHsramBuffer      Pointer to HSRAM buffer memory
 *  @param[in]  result              Pointer to DPC results
 *  @param[in]  outStats            Pointer to Output message stats
 *
 *  @retval
 *      Not Applicable.
 */
static int32_t MmwDemo_copyResultToHSRAM(
    MmwDemo_HSRAM                     *ptrHsramBuffer,
    DPC_ObjectDetection_ExecuteResult *result,
    MmwDemo_output_message_stats      *outStats)
{
    uint8_t *ptrCurrBuffer;
    uint32_t totalHsramSize;
    uint32_t itemPayloadLen;

    /* Save result in HSRAM */
    if (ptrHsramBuffer == NULL)
    {
        return -1;
    }

    /* Save result in HSRAM */
    if (result != NULL)
    {
        itemPayloadLen = sizeof(DPC_ObjectDetection_ExecuteResult);
        memcpy((void *)&ptrHsramBuffer->result, (void *)result, itemPayloadLen);
    }
    else
    {
        return -1;
    }

    /* Save output Stats in HSRAM */
    if (outStats != NULL)
    {
        itemPayloadLen = sizeof(MmwDemo_output_message_stats);
        memcpy((void *)&ptrHsramBuffer->outStats, (void *)outStats, itemPayloadLen);
    }

    /* Set payload pointer to HSM buffer */
    ptrCurrBuffer  = &ptrHsramBuffer->payload[0];
    totalHsramSize = MMWDEMO_HSRAM_PAYLOAD_SIZE;

    /* Save ObjOut in HSRAM */
    if (result->objOut != NULL)
    {
        itemPayloadLen = sizeof(DPIF_PointCloudCartesian) * result->numObjOut;
        if ((totalHsramSize - itemPayloadLen) > 0)
        {
            memcpy(ptrCurrBuffer, (void *)result->objOut, itemPayloadLen);

            ptrHsramBuffer->result.objOut = (DPIF_PointCloudCartesian *)ptrCurrBuffer;
            ptrCurrBuffer += itemPayloadLen;
            totalHsramSize -= itemPayloadLen;
        }
        else
        {
            return -1;
        }
    }

    /* Save DPC_ObjectDetection_Stats in HSRAM */
    if (result->stats != NULL)
    {
        itemPayloadLen = sizeof(DPC_ObjectDetection_Stats);
        if ((totalHsramSize - itemPayloadLen) > 0)
        {
            memcpy(ptrCurrBuffer, (void *)result->stats, itemPayloadLen);
            ptrHsramBuffer->result.stats = (DPC_ObjectDetection_Stats *)ptrCurrBuffer;
            ptrCurrBuffer += itemPayloadLen;
            totalHsramSize -= itemPayloadLen;
        }
        else
        {
            return -1;
        }
    }

    /* Save compRxChanBiasMeasurement in HSRAM */
    if (result->compRxChanBiasMeasurement != NULL)
    {
        itemPayloadLen = sizeof(Measure_compRxChannelBiasCfg);
        if ((totalHsramSize - itemPayloadLen) > 0)
        {
            memcpy(ptrCurrBuffer, (void *)result->compRxChanBiasMeasurement, itemPayloadLen);
            ptrHsramBuffer->result.compRxChanBiasMeasurement = (Measure_compRxChannelBiasCfg *)ptrCurrBuffer;
            ptrCurrBuffer += itemPayloadLen;
            totalHsramSize -= itemPayloadLen;
        }
        else
        {
            return -1;
        }
    }

    /* save the FFT clip status in HSRAM */
    if (result->FFTClipCount != NULL)
    {
        itemPayloadLen = sizeof(result->FFTClipCount);
        if ((totalHsramSize - itemPayloadLen) > 0)
        {
            memcpy(ptrHsramBuffer->result.FFTClipCount, (void *)result->FFTClipCount, itemPayloadLen);
            totalHsramSize -= itemPayloadLen;
        }
        else
        {
            return -1;
        }
    }

    return totalHsramSize;
}

#ifdef DSS_ECC_ESM_ENABLE

volatile bool esmError = false;

int32_t SDL_ESM_applicationCallbackFunction(SDL_ESM_Inst esmInstType,
                                            int32_t      grpChannel,
                                            int32_t      intSrc,
                                            void        *arg)
{

    SDL_ECC_MemType     eccmemtype;
    SDL_Ecc_AggrIntrSrc eccIntrSrc;
    SDL_ECC_ErrorInfo_t eccErrorInfo;
    int32_t             retVal;

    DebugP_log("\r\nESM Call back function called : instType 0x%x, "
               "grpChannel 0x%x, intSrc 0x%x \r\n",
               esmInstType,
               grpChannel,
               intSrc);
    DebugP_log("\r\nTake action \r\n");

    retVal = SDL_ECC_getESMErrorInfo(esmInstType, intSrc, &eccmemtype, &eccIntrSrc);

    /* Any additional customer specific actions can be added here */
    retVal = SDL_ECC_getErrorInfo(eccmemtype, eccIntrSrc, &eccErrorInfo);

    if (intSrc == 91)
    {
        DebugP_log("\r\nDouble bit Error Detected \r\n");
    }
    else
    {
        DebugP_log("\r\nSingle Bit Error Detected \r\n");
    }

    if (eccErrorInfo.injectBitErrCnt != 0)
    {
        SDL_ECC_clearNIntrPending(eccmemtype, eccErrorInfo.memSubType, eccIntrSrc, SDL_ECC_AGGR_ERROR_SUBTYPE_INJECT, eccErrorInfo.injectBitErrCnt);
    }
    else
    {
        SDL_ECC_clearNIntrPending(eccmemtype, eccErrorInfo.memSubType, eccIntrSrc, SDL_ECC_AGGR_ERROR_SUBTYPE_NORMAL, eccErrorInfo.bitErrCnt);
    }

    retVal = SDL_ECC_ackIntr(eccmemtype, eccIntrSrc);

    esmError = true;

    DebugP_assert(0);
    return retVal;
}

void SDL_ECC_applicationCallbackFunction(SDL_ECC_MemType eccMemType,
                                         uint32_t        errorSrc,
                                         uint32_t        address,
                                         uint32_t        ramId,
                                         uint64_t        bitErrorOffset,
                                         uint32_t        bitErrorGroup)
{


    DebugP_log("\n  ECC Error Call back function called : eccMemType %d, errorSrc 0x%x, "
               "address 0x%x, ramId %d, bitErrorOffset 0x%04x%04x, bitErrorGroup %d\n",
               eccMemType,
               errorSrc,
               address,
               ramId,
               (uint32_t)(bitErrorOffset >> 32),
               (uint32_t)(bitErrorOffset & 0x00000000FFFFFFFF),
               bitErrorGroup);
    DebugP_log("  Take action \n");

    /* Any additional customer specific actions can be added here */
}

extern int32_t ECC_ESM_init(void);

#define SDL_DSS_ECC_AGG_RAM_IDS_TOTAL_ENTRIES 22
#define SDL_DSS_ECC_AGG_ECC_VECTOR_ADDR       (0x060A0008)
#define SDL_DSS_ECC_AGG_ERROR_STATUS1_ADDR    (0x060A0020)

void ECC_app(void)
{
    int32_t testResult;
    uint8_t i;

    /* Clear all status registers.*/
    for (i = 0; i <= SDL_DSS_ECC_AGG_RAM_IDS_TOTAL_ENTRIES; i++)
    {
        /* Write the RAM ID in to Vector register*/
        SDL_REG32_FINS(SDL_DSS_ECC_AGG_ECC_VECTOR_ADDR, DSS_ECC_AGG_ECC_VECTOR_ECC_VECTOR, i);
        /* Clear pending interrupts.*/
        SDL_REG32_WR(SDL_DSS_ECC_AGG_ERROR_STATUS1_ADDR, 0xF0F);
        ClockP_usleep(100);
    }

    testResult = ECC_ESM_init();
    DebugP_log("ECC ESM init status - %d", testResult);
}
#endif

/**
 *  @b Description
 *  @n
 *      System Initialization Task which initializes the various
 *      components in the system.
 *
 *  @retval
 *      Not Applicable.
 */
static void MmwDemo_dssInitTask(void *args)
{
    int32_t                        errCode;
    DPM_InitCfg                    dpmInitCfg;
    DPC_ObjectDetection_InitParams objDetInitParams;
    uint32_t                       edmaCCIdx;
    HwiP_Params                    hwiPrms;

    /* Initialize the Data Path: */
    MmwDemo_dataPathOpen(&gMmw_MCB.dataPathObj);

#ifdef LVDS_STREAM
    /* Configure HSI Clock. */
    HW_WR_REG32(CSL_MSS_TOPRCM_U_BASE + CSL_MSS_TOPRCM_HSI_CLK_SRC_SEL, 0x333);

    gMmw_MCB.edmaHandle = gEdmaHandle[CONFIG_EDMA1];

    /* Initialize LVDS streaming components */
    if ((errCode = MmwDemo_LVDSStreamInit()) < 0)
    {
        DebugP_log("Error: MMWDemoDSS LVDS stream init failed with Error[%d]\n", errCode);
        return;
    }

    /* Configure Pad registers for LVDS. */
    HW_WR_REG32(CSL_MSS_TOPRCM_U_BASE + CSL_MSS_TOPRCM_LVDS_PAD_CTRL0, 0x0);
    HW_WR_REG32(CSL_MSS_TOPRCM_U_BASE + CSL_MSS_TOPRCM_LVDS_PAD_CTRL1, 0x02000000);

    /*The delay below is needed only if the DCA1000EVM is being used to capture the data traces.
      This is needed because the DCA1000EVM FPGA needs the delay to lock to the
      bit clock before they can start capturing the data correctly. */
    ClockP_usleep(12 * 1000);
#endif

    /* Create binary semaphore to pend Main task, */
    SemaphoreP_constructBinary(&gMmw_MCB.demoInitTaskCompleteSemHandle, 0);

    /*****************************************************************************
     * Initialization of the DPM Module:
     *****************************************************************************/
    memset((void *)&objDetInitParams, 0, sizeof(DPC_ObjectDetection_InitParams));

    /* Note this must be after MmwDemo_dataPathOpen() above which opens the hwa */
    objDetInitParams.hwaHandle            = gMmw_MCB.dataPathObj.hwaHandle;
    objDetInitParams.L3ramCfg.addr        = (void *)gMmwL3;
    objDetInitParams.L3ramCfg.size        = DSS_L3_PROC_CHAIN;
    objDetInitParams.CoreLocalRamCfg.addr = &gDPC_ObjDetL2Heap[0];
    objDetInitParams.CoreLocalRamCfg.size = sizeof(gDPC_ObjDetL2Heap);
    for (edmaCCIdx = 0; edmaCCIdx < EDMA_NUM_CC; edmaCCIdx++)
    {
        objDetInitParams.edmaHandle[edmaCCIdx] = gMmw_MCB.dataPathObj.edmaHandle[edmaCCIdx];
    }

    memset((void *)&dpmInitCfg, 0, sizeof(DPM_InitCfg));

    /* Setup the configuration: */
    dpmInitCfg.localEndPt = gRemoteCoreEndPt[CSL_CORE_ID_C66SS0];
    dpmInitCfg.reportFxn  = MmwDemo_DPC_ObjectDetection_reportFxn;
    dpmInitCfg.setBitPos  = DPM_DSS_BOOT_INFO_BIT_POS;

    /* Initialize the DPM Module: */
    gMmw_MCB.dataPathObj.objDetDpmHandle = DPM_init(&dpmInitCfg, &errCode);
    if (gMmw_MCB.dataPathObj.objDetDpmHandle == NULL)
    {
        DebugP_log("Error: Unable to initialize the DPM Module [Error: %d]\n", errCode);
        MmwDemo_debugAssert(0);
        return;
    }

    gMmw_MCB.dataPathObj.objDetDpcHandle = DPC_ObjectDetection_init(&objDetInitParams, &errCode);
    if (gMmw_MCB.dataPathObj.objDetDpcHandle == NULL)
    {
        DebugP_log("Error: Unable to initialize the DPC [Error: %d]\n", errCode);
        MmwDemo_debugAssert(0);
        return;
    }

    /* Create the Semaphore to wait in a particular Sensor State */
    SemaphoreP_constructBinary(&gDPCStateSemHandle, 0);

    /* Initial DPC state is to wait for common configurations from MSS. */
    gDPCState = MMWDEMO_DPC_COMMONCFG;

    /* Synchronization: This will synchronize the execution of the control module
     * between the domains. This is a prerequiste and always needs to be invoked. */
    while (1)
    {
        int32_t syncStatus;

        /* Get the synchronization status: */
        syncStatus = DPM_synch(gMmw_MCB.dataPathObj.objDetDpmHandle, &errCode);
        if (syncStatus < 0)
        {
            /* Error: Unable to synchronize the framework */
            DebugP_log("Error: DPM Synchronization failed [Error code %d]\n", errCode);
            MmwDemo_debugAssert(0);
            return;
        }
        if (syncStatus == 3)
        {
            /* Synchronization acheived: */
            break;
        }
        /* Sleep and poll again: */
        ClockP_usleep(1 * 1000U);
    }

    /* Register Frame Start Interrupt */
    HwiP_Params_init(&hwiPrms);
    hwiPrms.intNum   = CSL_DSS_INTR_DFE_FRAME_START_TO_MSS;
    hwiPrms.callback = &DPC_ObjectDetection_frameStart;
    hwiPrms.args     = (void *)gMmw_MCB.dataPathObj.objDetDpcHandle;
    errCode          = HwiP_construct(&MMwDemo_FrameStartHwiObject, &hwiPrms);
    if (SystemP_SUCCESS != errCode)
    {
        DebugP_log("Error: Frame Start Interrupt Registration failed [Error code %d]\n", errCode);
        MmwDemo_debugAssert(0);
    }
    else
    {
        HwiP_enableInt((uint32_t)hwiPrms.intNum);
    }

    CycleCounterP_reset();

#ifdef DSS_ECC_ESM_ENABLE
    ECC_app();
#endif


#ifndef MMWAVELINK_ON_MSS

    gDPCState = MMWDEMO_DPC_EXECUTE;
    /* Launch the DPM Task */
    gMmw_MCB.objDetDpmTaskHandle = xTaskCreateStatic(MmwDemo_DPC_ObjectDetection_dpmTask,
                                                     "MmwDemo_DPC_ObjectDetection_dpmTask",
                                                     MMWDEMO_DPM_TASK_STACK_SIZE,
                                                     NULL,
                                                     MMWDEMO_DPM_TASK_PRI,
                                                     gMmwDemo_dpmTaskStack,
                                                     &gMmw_MCB.objDetDpmTaskObj);
    configASSERT(gMmw_MCB.objDetDpmTaskHandle != NULL);

    /*****************************************************************************
     * mmWave: Initialization of the high level module
     *****************************************************************************/
    MmwDemo_initLink();

    /* while running mmwavelink on DSS, recieve following from MSS
       1. gMmw_MCB : contain whole configuration
       2. calibrationDataCfg : calibration data read from sFlash
       3.
    */
    MmwDemo_loadDatapathConfig();

    /* Set the calibration parameters */
    gMmw_MCB.calibCfg.restoreEnable = FACTORY_CALIB_RESTORE_ENABLE;
    gMmw_MCB.calibCfg.saveEnable    = FACTORY_CALIB_SAVE_ENABLE;
    gMmw_MCB.calibCfg.flashOffset   = FACTORY_CALIB_FLASH_OFFSET;

    if (gMmw_MCB.calibCfg.restoreEnable != 0)
    {
        SemaphoreP_constructBinary(&gCalibRestoreSemHandle, 0);

        SemaphoreP_pend(&gCalibRestoreSemHandle, SystemP_WAIT_FOREVER);
    }

    MmwDemo_openSensor(true);

    MmwDemo_configSensor();

    if (gMmw_MCB.calibCfg.saveEnable != 0)
    {
        SemaphoreP_constructBinary(&gCalibSaveAckSemHandle, 0);

        SemaphoreP_pend(&gCalibSaveAckSemHandle, SystemP_WAIT_FOREVER);
    }

    if (ENABLE_MONITORS != 0)
    {
        MmwaveLink_monitoring(RL_AR_DEVICETYPE_294X);
    }

    MmwDemo_startSensor();

#else

    /* Program should never return from this function call. */
    MmwDemo_DPC_ObjectDetection();
#endif

    /* Never return for this task. */
    SemaphoreP_pend(&gMmw_MCB.demoInitTaskCompleteSemHandle, SystemP_WAIT_FOREVER);

    /* The following line should never be reached. */
    DebugP_assertNoLog(0);
}

/**
 *  @b Description
 *  @n
 *      Entry point into the Millimeter Wave Demo
 *
 *  @retval
 *      Not Applicable.
 */
int main(void)
{

    /* init SOC specific modules */
    System_init();
    Board_init();

    /* Initialize and populate the demo MCB */
    memset((void *)&gMmw_MCB, 0, sizeof(gMmw_MCB));

    /* This task is created at highest priority, it should create more tasks and then delete itself */
    gMmw_MCB.initTaskHandle = xTaskCreateStatic(MmwDemo_dssInitTask,
                                                "MmwDemo_dssInitTask",
                                                MMWDEMO_DSS_INIT_TASK_STACK_SIZE,
                                                NULL,
                                                MMWDEMO_DSS_INIT_TASK_PRI,
                                                gMmwDemo_dssInitTaskStack,
                                                &gMmw_MCB.initTaskObj);
    configASSERT(gMmw_MCB.initTaskHandle != NULL);

    /* Start the scheduler to start the tasks executing. */
    vTaskStartScheduler();

    /* The following line should never be reached because vTaskStartScheduler()
    will only return if there was not enough FreeRTOS heap memory available to
    create the Idle and (if configured) Timer tasks.  Heap management, and
    techniques for trapping heap exhaustion, are described in the book text. */
    DebugP_assertNoLog(0);
}
