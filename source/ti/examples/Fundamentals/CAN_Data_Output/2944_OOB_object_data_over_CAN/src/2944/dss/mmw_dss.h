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

#ifndef MMW_DSS_H
#define MMW_DSS_H


#include <drivers/mailbox.h>
#include <drivers/hwa.h>
#include <drivers/edma.h>
#include <kernel/dpl/SemaphoreP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/HeapP.h>
#include "FreeRTOS.h"
#include "task.h"

#include <ti/common/mmwave_error.h>

#ifdef MMWDEMO_TDM
#include <ti/demo/awr294x/mmw/mmw_resTDM.h>
#include <ti/datapath/dpc/objectdetection/objdethwa/objectdetection.h>
#else
#include <ti/demo/awr294x/mmw/mmw_resDDM.h>
#include <ti/datapath/dpc/objectdetection/objdethwaDDMA/objectdetection.h>
#endif
#include <ti/demo/awr294x/mmw/include/mmw_output.h>

/* This is used to resolve RL_MAX_SUBFRAMES */
#include <ti/control/mmwavelink/mmwavelink.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /* ======================================================================== */
    /*                           Macros & Typedefs                              */
    /* ======================================================================== */

    /**
     * @brief
     *  Millimeter Wave Demo Data Path Object
     *
     * @details
     *  The structure is used to hold all the relevant information for the
     *  Millimeter Wave demo's data path
     */
    typedef struct MmwDemo_DataPathObj_t
    {
        /*! @brief Handle to hardware accelerator driver. */
        HWA_Handle hwaHandle;

        /*! @brief dpm Handle */
        DPM_Handle objDetDpmHandle;

        /*! @brief   Handle of the EDMA driver. */
        EDMA_Handle edmaHandle[EDMA_NUM_CC];

        /*! @brief          Processing Stats */
        MmwDemo_output_message_stats subFrameStats[RL_MAX_SUBFRAMES];
    } MmwDemo_DataPathObj;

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
        /*! @brief     DPM Handle */
        TaskHandle_t objDetDpmTaskHandle;

        /*! @brief     DPM task object */
        StaticTask_t objDetDpmTaskObj;

        /*! @brief     init Task Handle */
        TaskHandle_t initTaskHandle;

        /*! @brief     init Task object */
        StaticTask_t initTaskObj;

        /*! @brief   Semaphore Object to pend main task */
        SemaphoreP_Object demoInitTaskCompleteSemHandle;

        /*! @brief     Data Path object */
        MmwDemo_DataPathObj dataPathObj;
    } MmwDemo_DSS_MCB;


    /**************************************************************************
     *************************** Extern Definitions ***************************
     **************************************************************************/
    extern void MmwDemo_dataPathOpen(MmwDemo_DataPathObj *obj);
    extern void MmwDemo_dataPathClose(MmwDemo_DataPathObj *obj);


    /* Sensor Management Module Exported API */
    extern void _MmwDemo_debugAssert(int32_t expression, const char *file, int32_t line);
#define MmwDemo_debugAssert(expression) \
    { \
        DebugP_assert(expression); \
    }

#ifdef __cplusplus
}
#endif

#endif /* MMW_DSS_H */
