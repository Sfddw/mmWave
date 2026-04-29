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

#ifndef DIAG_MON_DSS_H
#define DIAG_MON_DSS_H

#include <ti/drivers/soc/soc.h>
#include <ti/drivers/soc/soc.h>
#include <ti/drivers/mailbox/mailbox.h>
#include "osal/DebugP.h"
#include "osal/src/nonos/osal_Event_nonos.h"

#ifdef __cplusplus
extern "C"
{
#endif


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
        MmwDemo_DSS_STATE_STOPPED,

        /*! @brief   State after STOP request was received by DSP
                     but complete stop is on-going */
        MmwDemo_DSS_STATE_STOP_PENDING

    } MmwDemo_DSS_STATE;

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
        /*! * @brief   Handle to the SOC Module */
        SOC_Handle socHandle;

        /*!@brief   Handle to the peer Mailbox */
        Mbox_Handle peerMailbox;

        /*! @brief   Semaphore handle for the mailbox communication */
        SemaphoreP_Handle mboxSemHandle;

        /*! @brief   DSS event handle */
        Event_Handle eventHandle;

        /*! @brief   mmw Demo state */
        MmwDemo_DSS_STATE state;

        /*! @brief   Diagnostic Test status message */
        MmwDemo_message diagStatusMsg;
    } MmwDemo_DSS_MCB;


    /**************************************************************************
     *************************** Extern Definitions ***************************
     **************************************************************************/
    /* Diagnostic test Functions */
    extern int32_t DssDiag_InjectTest(void);

    /* Sensor Management Module Exported API */
    extern void _MmwDemo_debugAssert(int32_t expression, const char *file, int32_t line);
#define MmwDemo_debugAssert(expression) \
    { \
        DebugP_assert(expression); \
    }

#ifdef __cplusplus
}
#endif

#endif /* DIAG_MON_DSS_H */
