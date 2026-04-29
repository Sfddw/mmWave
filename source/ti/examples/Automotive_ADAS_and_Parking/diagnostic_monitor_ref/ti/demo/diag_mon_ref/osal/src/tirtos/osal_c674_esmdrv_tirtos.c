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
#include <string.h>

/* mmWave SDL Include Files */
#include "osal/osal.h"
#include <ti/drivers/esm/esm.h>
#include <ti/drivers/esm/include/esm_internal.h>

/**************************************************************************
 **************************** Local Declarations **************************
 **************************************************************************/

void interrupt ESM_highpriority_FIQ(void);
void           ESM_lowpriority_IRQ(uintptr_t arg);

/**************************************************************************
 **************************** Extern Declarations *************************
 **************************************************************************/

/* This function is used only by the Test code to initialize the OSAL R4F
 * ESM Driver module. This is the reason why it has not been added to the
 * osal.h. The osal.h will only have a list of all the exported functions
 * used by the diagnostics and which need to be ported by the customer. */
extern void OSAL_C674_ESMDrv_init(void);

/**************************************************************************
 **************************** Local Definitions ***************************
 **************************************************************************/

/**
 * @brief   Maximum number of Group1 ESM Error channels: As per the TRM
 * this is limited to 64
 */
#define ESM_MAX_GROUP1_ERROR_CHANNEL (64U)

/**
 * @brief   Maximum number of Group2 ESM Error channels: As per the TRM
 * this is limited to 32
 */
#define ESM_MAX_GROUP2_ERROR_CHANNEL (32U)

/**************************************************************************
 ***************************** Local Structures ***************************
 **************************************************************************/
#define MAX_ESM_NOTIFIER 4

typedef struct esmNotifierMapper
{
    uint32_t errorNumber;
    uint32_t notifierIdx;
} esmNotifierMapper_t;

esmNotifierMapper_t esmNotifMap[MAX_ESM_NOTIFIER] = { 0 };

ESM_Handle gEsmHandle;

/**************************************************************************
 ******************************** Functions *******************************
 **************************************************************************/

/**
 *  @b Description
 *  @n
 *      In a working system the ESM handlers are owned by the
 *      application. However when a diagnostic is executed it
 *      would require a callback ("Hook") to be invoked by the
 *      application ESM handler. This is needed since the diagnostic
 *      will perform the necessary book keeping in the context
 *      of this function. Hooks are added during the start of
 *      the diagnostic execution.
 *
 *      The function is used to install a hook function for
 *      the ESM Group/Error number.
 *
 *  @param[in] ptrErrorChannel
 *      Pointer to the ESM error channel for which the notify function
 *      is to be installed.
 *  @param[in] fxn
 *      Error Hook Function which is invoked once the error is detected
 *
 *  \ingroup OSAL_ESM_DRV_INTERFACE
 *
 *  @retval
 *      Not applicable
 *
 * Design: did_mmwave_osal
 * Architecture: aid_mmwave_sdl_osal
 * Requirement: REQ_TAG(MMWSDL-38)
 */
void OSAL_C674_ESMDrv_addHook(const CSL_ESM_ErrorChannel *ptrErrorChannel, OSAL_HookFxn fxn)
{
    /* For TI-RTOS, it uses mmWave-SDK ESM driver's register Notifier function */
    ESM_NotifyParams notifyParams;
    int32_t          errCode = 0;
    int32_t          retVal  = 0;
    uint8_t          i;

    retVal                   = 0;
    notifyParams.groupNumber = (uint32_t)ptrErrorChannel->group;
    notifyParams.errorNumber = (uint32_t)ptrErrorChannel->error;
    notifyParams.arg         = NULL;
    notifyParams.notify      = (ESM_CallBack)fxn;
    retVal                   = ESM_registerNotifier(gEsmHandle, &notifyParams, &errCode);

    for (i = 0; i < MAX_ESM_NOTIFIER; i++)
    {
        if (esmNotifMap[i].errorNumber == 0)
        {
            esmNotifMap[i].errorNumber = ptrErrorChannel->error;
            esmNotifMap[i].notifierIdx = retVal;
            break;
        }
    }
}

/**
 *  @b Description
 *  @n
 *      The function is used to delete the previous installed hook for
 *      the ESM Group/Error number
 *
 *  @param[in] ptrErrorChannel
 *      Pointer to the ESM error channel information for which
 *      the notify function is needed.
 *
 *  \ingroup OSAL_ESM_DRV_INTERFACE
 *
 *  @retval
 *      Not applicable
 *
 * Design: did_mmwave_osal
 * Architecture: aid_mmwave_sdl_osal
 * Requirement: REQ_TAG(MMWSDL-38)
 */
void OSAL_C674_ESMDrv_delHook(const CSL_ESM_ErrorChannel *ptrErrorChannel)
{
    /* For TI-RTOS, it uses mmWave-SDK ESM driver's De-register Notifier function */
    int32_t errCode = 0;
    uint8_t i;

    /* find the notifier index registered for ESM error num */
    for (i = 0; i < MAX_ESM_NOTIFIER; i++)
    {
        if (esmNotifMap[i].errorNumber == (uint32_t)ptrErrorChannel->error)
            break;
    }

    ESM_deregisterNotifier(gEsmHandle, esmNotifMap[i].notifierIdx, &errCode);

    esmNotifMap[i].errorNumber = 0;
    esmNotifMap[i].notifierIdx = 0;
}

/**
 *  @b Description
 *  @n
 *      The function is used to initialize the ESM Driver Interface.
 *
 *      This is a reference only implementation which is invoked
 *      only from the Unit Tests.
 *
 *  \ingroup OSAL_ESM_DRV_INTERFACE
 *
 *  @retval
 *      Not applicable
 *
 *  @note
 *      The function is used to initialize the ESM Driver Interface.
 *      The ESM Driver interface should only be invoked once the
 *      Interrupt module has been initialized since this will
 *      register error ISR
 *
 * Design: did_mmwave_osal
 * Architecture: aid_mmwave_sdl_osal
 * Requirement: REQ_TAG(MMWSDL-38)
 */
void OSAL_C674_ESMDrv_init(void)
{
    /* For TI-RTOS, it uses mmWave-SDK ESM driver's Init function */
    uint8_t              bClearErrors = 0;
    HwiP_Params          hwiParams;
    extern ESM_DriverMCB gEsmMCB;

    /* use mmwave SDK ESM driver initialization here */
    gEsmHandle = ESM_init(bClearErrors);

    /* this is hooked with NMI interrupt handler in *.cfg */
    // ESM_highpriority_FIQ

    HwiP_Params_init(&hwiParams);
    hwiParams.name      = "ESM_IRQ";
    hwiParams.type      = HwiP_Type_IRQ;
    gEsmMCB.hwiHandleLo = HwiP_create(32 /*CSL_XWR16XX_C674_ESM_LOW_PRIORITY_EVENT*/, (HwiP_Fxn)ESM_lowpriority_IRQ, &hwiParams);


    return;
}
