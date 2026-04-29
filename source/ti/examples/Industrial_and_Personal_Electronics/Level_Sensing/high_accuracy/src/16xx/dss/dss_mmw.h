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

#ifndef DSS_MMW_H
#define DSS_MMW_H

/* MMWAVE Driver Include Files */
#include <ti/common/mmwave_error.h>
#include <ti/drivers/uart/UART.h>
#include <ti/drivers/mailbox/mailbox.h>
#include <ti/drivers/adcbuf/ADCBuf.h>
#include <ti/drivers/edma/edma.h>
#include <ti/drivers/osal/DebugP.h>

/* BIOS/XDC Include Files */
#include <ti/sysbios/knl/Semaphore.h>

/* MMWAVE library Include Files */
#include <ti/control/mmwave/mmwave.h>

/* MMW Demo Include Files */
/*#include <chains/RadarReceiverHighAcc_mmSDK/mmw_HighAccDemo/dss/dss_data_path.h>*/
#include "dss_data_path.h"
/*#include <chains/RadarReceiverHighAcc_mmSDK/mmw_HighAccDemo/common/mmw_config.h>*/
#include "mmw_config.h"

/*#include <chains/RadarReceiverHighAcc_mmSDK/radarProcess.h>*/
#include "radarProcess.h"

#ifdef __cplusplus
extern "C"
{
#endif

/*! @brief Version of the MMW Demo. */
#define MMW_VERSION "0.0.0.1"

/*! @brief   mmwave Config event triggered from mmwave config call back function */
#define MMWDEMO_CONFIG_EVT Event_Id_00

/*! @brief   mmwave Start event triggered from mmwave start call back function */
#define MMWDEMO_START_EVT Event_Id_01

/*! @brief   mmwave Stop event triggered from mmwave stop call back function */
#define MMWDEMO_STOP_EVT Event_Id_02

/*! @brief   Frame start interupt triggered event */
#define MMWDEMO_FRAMESTART_EVT Event_Id_03

/*! @brief   Chirp available interrupt triggered event */
#define MMWDEMO_CHIRP_EVT Event_Id_04

/*! @brief   BSS frame trigger ready event */
#define MMWDEMO_BSS_FRAME_TRIGGER_READY_EVT Event_Id_05

    /**
     * @brief
     *  Millimeter Wave Demo state
     *
     * @details
     *  The enumeration is used to hold the data path states for the
     *  Millimeter Wave demo
     */
    typedef enum MmwDemo_DSS_STATE_e
    {
        /*! @brief   State after data path is initialized */
        MmwDemo_DSS_STATE_INIT = 0,

        /*! @brief   State after data path is started */
        MmwDemo_DSS_STATE_STARTED,

        /*! @brief   State after data path is stopped */
        MmwDemo_DSS_STATE_STOPPED
    } MmwDemo_DSS_STATE;

    /**
     * @brief
     *  Millimeter Wave Demo statistics
     *
     * @details
     *  The structure is used to hold the statistics information for the
     *  Millimeter Wave demo
     */
    typedef struct MmwDemo_DSS_STATS_t
    {
        /*! @brief   Counter which tracks the number of config events
                     The config event is triggered in mmwave config callback function
                     when remote sends configuration */
        uint8_t configEvt;

        /*! @brief   Counter which tracks the number of open events
                     The open event is triggered in mmwave open callback function
                     when remote calls mmwave_open() */
        uint8_t openEvt;

        /*! @brief   Counter which tracks the number of close events
                     The close event is triggered in mmwave close callback function
                     when remote calls mmwave_close() */
        uint8_t closeEvt;

        /*! @brief   Counter which tracks the number of start events
                     The start event is triggered in mmwave start callback function
                     when remote calls mmwave_start() */
        uint8_t startEvt;

        /*! @brief   Counter which tracks the number of stop events
                     The start event is triggered in mmwave stop callback function
                     when remote calls mmwave_stop() */
        uint8_t stopEvt;

        /*! @brief   Counter which tracks the number of chirp interrupt detected */
        uint32_t chirpIntCounter;

        /*! @brief   Counter which tracks the number of frame start interrupt  detected */
        uint32_t frameStartIntCounter;

        /*! @brief   Counter which tracks the number of chirp event detected
                     The chirp event is triggered in the ISR for chirp interrupt */
        uint32_t chirpEvt;

        /*! @brief   Counter which tracks the number of frame start event detected
                     The frame start event is triggered in the ISR for frame start interrupt */
        uint32_t frameStartEvt;

        /*! @brief   Counter which tracks the number of Failed Timing Reports received from BSS  */
        uint32_t numFailedTimingReports;

        /*! @brief   Counter which tracks the number of Calibration Report received from BSS  */
        uint32_t numCalibrationReports;

        /*! @brief   Counter which tracks the number of frames triggered in BSS detected
                     The frame trigger event is triggered in the mmwave async event callback function */
        uint32_t frameTrigEvt;

        /*! @brief   Counter which tracks the number of times saving detected objects in
                     logging buffer is skipped */
        uint32_t detObjLoggingSkip;

        /*! @brief   Counter which tracks the number of times saving detected objects in
                     logging buffer has an error */
        uint32_t detObjLoggingErr;

        /*! @brief   Counter which tracks the number of times ARM fails to ship out UART info on time */
        uint32_t detObjLoggingBufNotRdyCnt;
    } MmwDemo_DSS_STATS;

    /**
     * @brief
     *  Millimeter Wave Demo MCB
     *
     * @details
     *  The structure is used to hold all the relevant information for the
     *  Millimeter Wave demo
     */
    typedef struct MmwDemo_DSS_MCB_t
    {
        MmwDemo_Cfg cfg;

        /*! @brief   Handle to the SOC Module */
        SOC_Handle socHandle;

        /*! @brief   UART Logging Handle */
        UART_Handle loggingUartHandle;

        /*! @brief   This is the mmWave control handle which is used
         * to configure the BSS. */
        MMWave_Handle ctrlHandle;

        /*! @brief   Data Path object */
        MmwDemo_DSS_DataPathObj dataPathObj;

        /*!@brief   Handle to the peer Mailbox */
        Mbox_Handle peerMailbox;

        /*! @brief   Semaphore handle for the mailbox communication */
        Semaphore_Handle mboxSemHandle;

        /*! @brief   DSS event handle */
        Event_Handle eventHandle;

        /*! @brief   Handle to the SOC chirp interrupt listener Handle */
        SOC_SysIntListenerHandle chirpIntHandle;

        /*! @brief   Handle to the SOC frame start interrupt listener Handle */
        SOC_SysIntListenerHandle frameStartIntHandle;

        /*! @brief   Logging buffer flag */
        uint8_t loggingBufferAvailable;

        /*! @brief   mmw Demo state */
        MmwDemo_DSS_STATE state;

        /*! @brief   mmw Demo statistics */
        MmwDemo_DSS_STATS stats;
    } MmwDemo_DSS_MCB;


#ifdef __cplusplus
}
#endif

#endif /* DSS_MMW_H */
