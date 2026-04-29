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
#include <drivers/hw_include/awr294x/cslr_soc_defines.h> /* Included for NonOS IPC communication */
#include <drivers/ipc_rpmsg.h>  /* Included for NonOS IPC communication */
#include <kernel/dpl/CycleCounterP.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <kernel/dpl/DebugP.h>
#include <ti_drivers_config.h>
#include <ti_board_config.h>
#include <ti_drivers_open_close.h>
#include <ti_board_open_close.h>

/* mmWave SDK Include Files: */
#include <ti/common/syscommon.h>
#include <ti/common/mmwavesdk_version.h>
#include <ti/control/dpm/dpm.h>
#include <ti/control/dpm/include/dpm_internal.h>
#ifdef MMWDEMO_TDM
#include <ti/datapath/dpc/objectdetection/objdethwa/objectdetection.h>
#else
#include <ti/datapath/dpc/objectdetection/objdethwaDDMA/objectdetection.h>
#endif
#include <ti/utils/mathutils/mathutils.h>

/* Demo Include Files */
#include "include/mmw_config.h"
#include "dss/mmw_dss.h"

#ifdef SOC_AWR2944
#define DSS_L3_U_SIZE    (0x240000U)
#else
#define DSS_L3_U_SIZE    (0x200000U)
#endif

/*! L3 RAM buffer for object detection DPC */
#ifdef ENET_STREAM
uint8_t gMmwL3[DSS_L3_U_SIZE - SYS_COMMON_HSRAM_SIZE - 0x100000];
#else
uint8_t gMmwL3[DSS_L3_U_SIZE - SYS_COMMON_HSRAM_SIZE];
#endif

/* EDMA 4K silicon bug related : Align heap to 4K address boundary so that
 * non heap related changes (such as program code) does not alter the 4K related
 * behavior */
#pragma DATA_ALIGN(gMmwL3, 4096U);
#pragma DATA_SECTION(gMmwL3, ".l3ram");

 /*! L2 RAM buffer for object detection DPC */
#ifdef MMWDEMO_TDM
#define MMWDEMO_OBJDET_L2RAM_SIZE (49U * 1024U)
#else
#define MMWDEMO_OBJDET_L2RAM_SIZE (96U * 1024U)
#endif
uint8_t gDPC_ObjDetL2Heap[MMWDEMO_OBJDET_L2RAM_SIZE];

/* EDMA 4K silicon bug related : Align heap to 4K address boundary so that
 * non heap related changes (such as program code) does not alter the 4K related
 * behavior */
#pragma DATA_ALIGN(gDPC_ObjDetL2Heap, 4096U);
#pragma DATA_SECTION(gDPC_ObjDetL2Heap, ".dpc_l2Heap");

 /*! HSRAM for processing results */
#pragma DATA_SECTION(gHSRAM, ".demoSharedMem");
#pragma DATA_ALIGN(gHSRAM, 4);

#define MMWDEMO_MSS_END_POINT 10
#define MMWDEMO_DSS_END_POINT 12

/**************************************************************************
 *************************** Global Definitions ***************************
 **************************************************************************/

/**
 * @brief
 *  Global Variable for tracking information required by the mmw Demo
 */
MmwDemo_DSS_MCB gMmwDssMCB;

/**
 * @brief
 *  Global Variable for DPM result buffer
 */
DPM_Buffer resultBuffer;

/**
 * @brief
 *  Global Variable for HSRAM buffer used to share results to remote
 */
MmwDemo_HSRAM gHSRAM;

/**************************************************************************
 ******************* Millimeter Wave Demo Functions Prototype *******************
 **************************************************************************/
static void MmwDemo_initTask();
static void MmwDemo_DPC_ObjectDetection_reportFxn
(
    DPM_Report  reportType,
    uint32_t    instanceId,
    int32_t     errCode,
    uint32_t    arg0,
    uint32_t    arg1
);
static void MmwDemo_updateObjectDetStats
(
    DPC_ObjectDetection_Stats       *currDpcStats,
    MmwDemo_output_message_stats    *outputMsgStats
);

static int32_t MmwDemo_copyResultToHSRAM
(
    MmwDemo_HSRAM           *ptrHsramBuffer,
    DPC_ObjectDetection_ExecuteResult *result,
    MmwDemo_output_message_stats *outStats
);

static void MmwDemo_sensorStopEpilog(void);
static void MmwDemo_DPC_ObjectDetection_dpmTask(void);

/* NonOS functions */
static void MmwDemo_msgRead(void);

static void MmwDemo_nonOSLoop(void);

/**************************************************************************
 ************************* Millimeter Wave Demo Functions **********************
 **************************************************************************/

/**
 *  @b Description
 *  @n
 *      Epilog processing after sensor has stopped
 *
 *  @retval None
 */
static void MmwDemo_sensorStopEpilog(void)
{   
    test_print("Data Path Stopped (last frame processing done)\n");
}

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
static void MmwDemo_DPC_ObjectDetection_reportFxn
(
    DPM_Report  reportType,
    uint32_t    instanceId,
    int32_t     errCode,
    uint32_t    arg0,
    uint32_t    arg1
)
{
    /* Only errors are logged on the console: */
    if (errCode != 0)
    {
        /* Error: Detected log on the console and die all errors are FATAL currently. */
        test_print ("Error: DPM Report %d received with error:%d arg0:0x%x arg1:0x%x\n",
                        reportType, errCode, arg0, arg1);
        DebugP_assert (0);
    }

    /* Processing further is based on the reports received: This is the control of the profile
     * state machine: */
    switch (reportType)
    {
               case DPM_Report_IOCTL:
        {
            /*****************************************************************
             * DPC has been configured without an error:
             * - This is an indication that the profile configuration commands
             *   went through without any issues.
             *****************************************************************/
            DebugP_logInfo("DSSApp: DPM Report IOCTL, command = %d\n", arg0);
            break;
        }
        case DPM_Report_DPC_STARTED:
        {
            /*****************************************************************
             * DPC has been started without an error:
             * - notify sensor management task that DPC is started.
             *****************************************************************/
            DebugP_logInfo("DSSApp: DPM Report start\n");
            break;
        }
        case DPM_Report_NOTIFY_DPC_RESULT:
        {
            /*****************************************************************
             * DPC Results have been passed:
             * - This implies that we have valid profile results which have
             *   been received from the profile.
             *****************************************************************/
            break;
        }
        case DPM_Report_NOTIFY_DPC_RESULT_ACKED:
        {
            /*****************************************************************
             * DPC Results have been acked:
             * - This implies that MSS received the results.
             *****************************************************************/
            break;
        }
        case DPM_Report_DPC_ASSERT:
        {
            DPM_DPCAssert*  ptrAssert;

            /*****************************************************************
             * DPC Fault has been detected:
             * - This implies that the DPC has crashed.
             * - The argument0 points to the DPC assertion information
             *****************************************************************/
            ptrAssert = (DPM_DPCAssert*)arg0;
            test_print ("DSS Exception: %s, line %d.\n", ptrAssert->fileName,
                       ptrAssert->lineNum);
            break;
        }
        case DPM_Report_DPC_STOPPED:
        {
            /*****************************************************************
             * DPC has been stopped without an error:
             * - This implies that the DPC can either be reconfigured or
             *   restarted.
             *****************************************************************/
            DebugP_logInfo("DSSApp: DPM Report stop\n");

            MmwDemo_sensorStopEpilog();
            break;
        }
        case DPM_Report_DPC_INFO:
        {
            /* Currently objDetHwa does not use this feature. */
            break;
        }
        default:
        {
            DebugP_assert (0);
            break;
        }
    }
    return;
}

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
 void MmwDemo_updateObjectDetStats
(
    DPC_ObjectDetection_Stats       *currDpcStats,
    MmwDemo_output_message_stats    *outputMsgStats
)
{
    static uint32_t prevInterFrameEndTimeStamp = 0U;

    /* Calculate interframe proc time */
    outputMsgStats->interFrameProcessingTime =
            (currDpcStats->interFrameEndTimeStamp - currDpcStats->interFrameStartTimeStamp)/DSP_CLOCK_MHZ; /* In micro seconds */

    outputMsgStats->interChirpProcessingMargin = currDpcStats->interChirpProcessingMargin/DSP_CLOCK_MHZ;

    /* Calculate interFrame processing Margin for previous frame, but saved to current frame */
    outputMsgStats->interFrameProcessingMargin =
        (currDpcStats->frameStartTimeStamp - prevInterFrameEndTimeStamp - currDpcStats->subFramePreparationCycles)/DSP_CLOCK_MHZ;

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
static int32_t MmwDemo_copyResultToHSRAM
(
    MmwDemo_HSRAM           *ptrHsramBuffer,
    DPC_ObjectDetection_ExecuteResult *result,
    MmwDemo_output_message_stats *outStats
)
{
    uint8_t             *ptrCurrBuffer;
    uint32_t            totalHsramSize;
    uint32_t            itemPayloadLen;

    /* Save result in HSRAM */
    if(ptrHsramBuffer == NULL)
    {
        return -1;
    }

    /* Save result in HSRAM */
    if(result != NULL)
    {
        itemPayloadLen = sizeof(DPC_ObjectDetection_ExecuteResult);
        memcpy((void *)&ptrHsramBuffer->result, (void *)result, itemPayloadLen);
    }
    else
    {
        return -1;
    }

    /* Save output Stats in HSRAM */
    if(outStats != NULL)
    {
        itemPayloadLen = sizeof(MmwDemo_output_message_stats);
        memcpy((void *)&ptrHsramBuffer->outStats, (void *)outStats, itemPayloadLen);
    }

    /* Set payload pointer to HSM buffer */
    ptrCurrBuffer = &ptrHsramBuffer->payload[0];
    totalHsramSize = MMWDEMO_HSRAM_PAYLOAD_SIZE;

    /* Save ObjOut in HSRAM */
    if(result->objOut != NULL)
    {
        itemPayloadLen = sizeof(DPIF_PointCloudCartesian) * result->numObjOut;
        if((totalHsramSize- itemPayloadLen) > 0)
        {
            memcpy(ptrCurrBuffer, (void *)result->objOut, itemPayloadLen);

            ptrHsramBuffer->result.objOut = (DPIF_PointCloudCartesian *)ptrCurrBuffer;
            ptrCurrBuffer+= itemPayloadLen;
            totalHsramSize -=itemPayloadLen;
        }
        else
        {
            return -1;
        }
    }

#ifdef MMWDEMO_TDM
    /* Save ObjOutSideInfo in HSRAM */
    if(result->objOutSideInfo != NULL)
    {
        itemPayloadLen = sizeof(DPIF_PointCloudSideInfo) * result->numObjOut;
        if((totalHsramSize- itemPayloadLen) > 0)
        {
            memcpy(ptrCurrBuffer, (void *)result->objOutSideInfo, itemPayloadLen);
            ptrHsramBuffer->result.objOutSideInfo = (DPIF_PointCloudSideInfo *)ptrCurrBuffer;
            ptrCurrBuffer+= itemPayloadLen;
            totalHsramSize -=itemPayloadLen;
        }
        else
        {
            return -1;
        }
    }
#endif

    /* Save DPC_ObjectDetection_Stats in HSRAM */
    if(result->stats != NULL)
    {
        itemPayloadLen = sizeof(DPC_ObjectDetection_Stats);
        if((totalHsramSize- itemPayloadLen) > 0)
        {
            memcpy(ptrCurrBuffer, (void *)result->stats, itemPayloadLen);
            ptrHsramBuffer->result.stats = (DPC_ObjectDetection_Stats *)ptrCurrBuffer;
            ptrCurrBuffer+= itemPayloadLen;
            totalHsramSize -=itemPayloadLen;
        }
        else
        {
            return -1;
        }
    }

#ifdef MMWDEMO_TDM
    /* Save compRxChanBiasMeasurement in HSRAM */
    if(result->compRxChanBiasMeasurement != NULL)
    {
        itemPayloadLen = sizeof(DPU_AoAProc_compRxChannelBiasCfg);
        if((totalHsramSize- itemPayloadLen) > 0)
        {
            memcpy(ptrCurrBuffer, (void *)result->compRxChanBiasMeasurement, itemPayloadLen);
            ptrHsramBuffer->result.compRxChanBiasMeasurement = (DPU_AoAProc_compRxChannelBiasCfg *)ptrCurrBuffer;
            ptrCurrBuffer+= itemPayloadLen;
            totalHsramSize -=itemPayloadLen;
        }
        else
        {
            return -1;
        }
    }
#endif

#ifdef MMWDEMO_DDM
    /* Save compRxChanBiasMeasurement in HSRAM */
    if(result->compRxChanBiasMeasurement != NULL)
    {
        itemPayloadLen = sizeof(Measure_compRxChannelBiasCfg);
        if((totalHsramSize- itemPayloadLen) > 0)
        {
            memcpy(ptrCurrBuffer, (void *)result->compRxChanBiasMeasurement, itemPayloadLen);
            ptrHsramBuffer->result.compRxChanBiasMeasurement = (Measure_compRxChannelBiasCfg *)ptrCurrBuffer;
            ptrCurrBuffer+= itemPayloadLen;
            totalHsramSize -=itemPayloadLen;
        }
        else
        {
            return -1;
        }
    }
#endif

    return totalHsramSize;
}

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
void MmwDemo_DPC_ObjectDetection_dpmTask()
{
    DPC_ObjectDetection_ExecuteResult *dpmresult;
    volatile uint32_t              dpmstartTime;
    int32_t     retVal;

    /* Execute the DPM module: */
    retVal = DPM_execute (gMmwDssMCB.dataPathObj.objDetDpmHandle, &resultBuffer);
    if (retVal < 0) {
        test_print ("Error: DPM execution failed [Error code %d]\n", retVal);
        MmwDemo_debugAssert (0);
    }
    else
    {
        if ((resultBuffer.size[0] == sizeof(DPC_ObjectDetection_ExecuteResult)))
        {
            dpmresult = (DPC_ObjectDetection_ExecuteResult *)resultBuffer.ptrBuffer[0];

            /* Get the time stamp before copy data to HSRAM */
            dpmstartTime = CycleCounterP_getCount32();

            /* Update processing stats and added it to buffer 1*/
            MmwDemo_updateObjectDetStats(dpmresult->stats,
                                            &gMmwDssMCB.dataPathObj.subFrameStats[dpmresult->subFrameIdx]);

            /* Copy result data to HSRAM */
            if ((retVal = MmwDemo_copyResultToHSRAM(&gHSRAM, dpmresult, &gMmwDssMCB.dataPathObj.subFrameStats[dpmresult->subFrameIdx])) >= 0)
            {
                /* Update interframe margin with HSRAM copy time */
                gHSRAM.outStats.interFrameProcessingMargin -= ((CycleCounterP_getCount32() - dpmstartTime)/DSP_CLOCK_MHZ);

                /* Update DPM buffer */
                resultBuffer.ptrBuffer[0] = (uint8_t *)&gHSRAM.result;
                resultBuffer.ptrBuffer[1] = (uint8_t *)&gHSRAM.outStats;
                resultBuffer.size[1]      = sizeof(MmwDemo_output_message_stats);


                /* YES: Results are available send them. */
                retVal = DPM_sendResult (gMmwDssMCB.dataPathObj.objDetDpmHandle, true, &resultBuffer);
                if (retVal < 0)
                {
                    test_print ("Error: Failed to send results [Error: %d] to remote\n", retVal);
                }
            }
            else
            {
                test_print ("Error: Failed to copy processing results to HSRAM, error=%d\n", retVal);
                MmwDemo_debugAssert (0);
            }
        }
    }
}

/**
 * @brief Callback function for whenever a message is received from MSS
 * 
 */
void MmwDemo_msgNotifyCallback(RPMessage_Object *obj, void *arg)
{
    SemaphoreP_post(&gMmwDssMCB.rpMsgSemHandle);
}

/**
 * @brief Receives message from the MSS which informs the DSS that the MSS thread execution 
 *        will soon pause because of the linkStatus flag check by the mmWave instance.
 *        In the original OOB demo, this flag is set when the MSS switches contexts
 *        which is not possible in the NonOS demo.
 */
static void MmwDemo_msgRead(void)
{
    /* The status values received while calling the API */
    int32_t recv_status, send_status;

    int32_t recvMsg;

    /* Expecting the message from MSS */
    recv_status = RPMessage_recv(
        &gMmwDssMCB.recvParams.msgObject,            /* Message Object */
        (void *)&recvMsg,                            /* Received data from the MSS */
        &gMmwDssMCB.recvParams.msgSize,              /* Length of the recieved data */
        &gMmwDssMCB.recvParams.remoteCoreId,         /* Remote Core ID, R5F */
        &gMmwDssMCB.recvParams.remoteEndPt,          /* Remote End Point */
        SystemP_NO_WAIT                              /* Timeout */
    );
    DebugP_assert(recv_status == SystemP_SUCCESS);

    int32_t sendMsg = 42; // answer

    /* Sleep for 300ms to be certain that the thread execution on the MSS
       has halted due to the linkStatus flag check by the mmWave instance, 
       so MSS can be signalled, and broken out of the pause */
    ClockP_usleep(300*1000);

    /* Send the message to MSS where the linkStatus flag  
       is set in the message receive callback, causing thread resumption on MSS */ 
    send_status = RPMessage_send(
        (void *)&sendMsg,                            /* Pointer to the data sent over to DSS */
        gMmwDssMCB.recvParams.msgSize,               /* Size of the message */
        gMmwDssMCB.recvParams.remoteCoreId,          /* Remote Core ID, C66 */
        gMmwDssMCB.recvParams.remoteEndPt,           /* Remote End Point */
        gMmwDssMCB.recvParams.localEndPt,            /* Local End Point */
        SystemP_WAIT_FOREVER                         /* Timeout */
    );
    DebugP_assert(send_status == SystemP_SUCCESS);

    return;
}

/**
 *  @b Description
 *  @n
 *      NonOS loop which implements the "tasks" in an infinite loop
 *      to have the demo function the same as the FreeRTOS demo which
 *      continously; for the DSS
 *
 *  @retval
 *      Not Applicable.
 */
void MmwDemo_nonOSLoop(void)
{
    test_print("DSS: non_os loop entered\n");
    while (1)
    {
        /* DPM Module */
        DPM_MCB* ptrDPM = (DPM_MCB*) gMmwDssMCB.dataPathObj.objDetDpmHandle;
        if (SemaphoreP_pend(&ptrDPM->semaphoreHandle, SystemP_NO_WAIT) == SystemP_SUCCESS)
        {
            SemaphoreP_post(&ptrDPM->semaphoreHandle);
            MmwDemo_DPC_ObjectDetection_dpmTask();
        }

        /* Pends for MSS to notify DSS that the thread execution on MSS will pause 
           because of the linkStatus check (infinite loop) that is performed by mmWave API */  
        if (SemaphoreP_pend(&gMmwDssMCB.rpMsgSemHandle, SystemP_NO_WAIT) == SystemP_SUCCESS)
        {
            MmwDemo_msgRead();
        }
    }
}

/**
 *  @b Description
 *  @n
 *      System Initialization Task which initializes the various
 *      components in the system.
 *
 *  @retval
 *      Not Applicable.
 */
static void MmwDemo_initTask()
{
    int32_t             errCode;
    DPM_InitCfg         dpmInitCfg;
    DPC_ObjectDetection_InitParams      objDetInitParams;
    uint32_t            edmaCCIdx;

    CycleCounterP_reset();

    /*****************************************************************************
     * Driver Open/Configuraiton:
     *****************************************************************************/
    
    /* Initialize the Data Path: */
    MmwDemo_dataPathOpen(&gMmwDssMCB.dataPathObj);

    /*****************************************************************************
     * Initialization of RPMessage for IPC
     *****************************************************************************/
    
    /* Constructing the semaphore object to pend the messages from MSS */
    SemaphoreP_constructBinary(&gMmwDssMCB.rpMsgSemHandle, 0);

    /* Init of RPMessage to recieve messages from MSS */
    gMmwDssMCB.recvParams.localEndPt   = MMWDEMO_DSS_END_POINT;
    gMmwDssMCB.recvParams.remoteEndPt  = MMWDEMO_MSS_END_POINT;
    gMmwDssMCB.recvParams.remoteCoreId = CSL_CORE_ID_R5FSS0_0;
    gMmwDssMCB.recvParams.msgSize      = sizeof(uint32_t);

    RPMessage_CreateParams createParams_recv;
    RPMessage_CreateParams_init(&createParams_recv);
    createParams_recv.localEndPt             = gMmwDssMCB.recvParams.localEndPt;
    createParams_recv.recvNotifyCallback     = MmwDemo_msgNotifyCallback;
    createParams_recv.recvNotifyCallbackArgs = NULL;
    RPMessage_construct(&gMmwDssMCB.recvParams.msgObject, &createParams_recv);

    /*****************************************************************************
     * Initialization of the DPM Module:
     *****************************************************************************/
    memset ((void *)&objDetInitParams, 0, sizeof(DPC_ObjectDetection_InitParams));

    /* Note this must be after MmwDemo_dataPathOpen() above which opens the hwa */
    objDetInitParams.hwaHandle            = gMmwDssMCB.dataPathObj.hwaHandle;
    objDetInitParams.L3ramCfg.addr        = (void *)&gMmwL3[0];
    objDetInitParams.L3ramCfg.size        = sizeof(gMmwL3);
    objDetInitParams.CoreLocalRamCfg.addr = &gDPC_ObjDetL2Heap[0];
    objDetInitParams.CoreLocalRamCfg.size = sizeof(gDPC_ObjDetL2Heap);
    for (edmaCCIdx = 0; edmaCCIdx < EDMA_NUM_CC; edmaCCIdx++)
    {
        objDetInitParams.edmaHandle[edmaCCIdx] = gMmwDssMCB.dataPathObj.edmaHandle[edmaCCIdx];
    }

    /* CPU Load statistics not supported in NonOS Demo*/
    objDetInitParams.processCallBackCfg.processFrameBeginCallBackFxn =
        NULL;
    objDetInitParams.processCallBackCfg.processInterFrameBeginCallBackFxn =
        NULL;

    memset ((void *)&dpmInitCfg, 0, sizeof(DPM_InitCfg));

    /* Setup the configuration: */
    dpmInitCfg.ptrProcChainCfg = &gDPC_ObjectDetectionCfg;
    dpmInitCfg.instanceId      = 0xFEEDFEED;
    dpmInitCfg.domain          = DPM_Domain_REMOTE;
    dpmInitCfg.reportFxn       = MmwDemo_DPC_ObjectDetection_reportFxn;
    dpmInitCfg.arg             = &objDetInitParams;
    dpmInitCfg.argSize         = sizeof(DPC_ObjectDetection_InitParams);

    /* Initialize the DPM Module: */
    gMmwDssMCB.dataPathObj.objDetDpmHandle = DPM_init (&dpmInitCfg, &errCode);
    if (gMmwDssMCB.dataPathObj.objDetDpmHandle == NULL)
    {
        test_print ("Error: Unable to initialize the DPM Module [Error: %d]\n", errCode);
        MmwDemo_debugAssert (0);
        return;
    }
    /* Synchronization: This will synchronize the execution of the control module
     * between the domains. This is a prerequiste and always needs to be invoked. */
    while (1)
    {
        int32_t syncStatus;

        /* Get the synchronization status: */
        syncStatus = DPM_synch (gMmwDssMCB.dataPathObj.objDetDpmHandle, &errCode);
        if (syncStatus < 0)
        {
            /* Error: Unable to synchronize the framework */
            test_print ("Error: DPM Synchronization failed [Error code %d]\n", errCode);
            MmwDemo_debugAssert (0);
            return;
        }
        if (syncStatus == 1)
        {
            /* Synchronization acheived: */
            break;
        }
        /* Sleep and poll again: */
        ClockP_usleep(1 * 1000U);
    }
    test_print("Debug: DPM Module Sync is done\n");

    return;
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
    memset ((void*)&gMmwDssMCB, 0, sizeof(gMmwDssMCB));

    /* Initialization of the demo */
    MmwDemo_initTask();

    /* The functionality of the demo */
    MmwDemo_nonOSLoop();

    /* The following lines should be never reached */
    Board_driversClose();
    Drivers_close();
    DebugP_assertNoLog(0);
    return -1;
}
