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

/*
 *  ======== HwiP_tirtos.c ========
 */

#include "osal/HwiP.h"

#include <stdint.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>


#include <xdc/std.h>
#ifdef SUBSYS_MSS
#include <xdc/runtime/Error.h>
#endif
#include <xdc/runtime/Memory.h>

#ifdef SUBSYS_MSS
#include <ti/sysbios/family/arm/v7r/vim/Hwi.h>
#elif defined(SUBSYS_DSS)
#include <ti/sysbios/family/c64p/Hwi.h>
#include <ti/sysbios/family/c64p/EventCombiner.h>
#else
#error "Error: Compiler Flag for the MSS *OR* DSS Subsystem is not defined"
#endif

#include "osal/tirtos_config.h"
#include "osal/DebugP.h"

/*
 *  ======== HwiP_clearInterrupt ========
 */
void HwiP_clearInterrupt(int32_t interruptNum)
{
#ifdef SUBSYS_MSS
    Hwi_clearInterrupt(interruptNum);
#else
    DebugP_assert(0);
#endif
}

/*
 *  ======== HwiP_create ========
 */
HwiP_Handle HwiP_create(int32_t interruptNum, HwiP_Fxn hwiFxn, HwiP_Params *params)
{
#ifdef SUBSYS_MSS
    Hwi_Handle  handle;
    Error_Block eb;
    Hwi_Params  hwiParams;

    Error_init(&eb);
    Hwi_Params_init(&hwiParams);

    /* Overwrite the BIOS HWI Parameters with the supplied arguments */
    hwiParams.instance->name = params->name;
    hwiParams.arg            = (xdc_UArg)(params->arg);
    hwiParams.priority       = (int32_t)params->priority;
    hwiParams.type           = params->type == HwiP_Type_FIQ ? Hwi_Type_FIQ : Hwi_Type_IRQ;
    hwiParams.enableInt      = params->enableInt;

    /* Register the Interrupt: */
    handle = Hwi_create(interruptNum, (Hwi_FuncPtr)hwiFxn, &hwiParams, &eb);
    DebugP_assert(handle != NULL);

    return ((HwiP_Handle)handle);
#endif
#ifdef SUBSYS_DSS
    /* go through event combiner */
    EventCombiner_dispatchPlug(interruptNum, hwiFxn, params->arg, params->enableInt);
    return ((HwiP_Handle)interruptNum);
#endif
}

/*
 *  ======== HwiP_delete ========
 */
HwiP_Status HwiP_delete(HwiP_Handle handle)
{
    DebugP_assert(handle != NULL);

#ifdef SUBSYS_MSS
    Hwi_delete((Hwi_Handle *)&handle);
#endif
#ifdef SUBSYS_DSS
    EventCombiner_disableEvent((int32_t)handle);
#endif
    return (HwiP_OK);
}

/*
 *  ======== HwiP_disable ========
 */
uintptr_t HwiP_disable(void)
{
    uintptr_t key;

    key = Hwi_disable();

    return (key);
}

/*
 *  ======== HwiP_disableInterrupt ========
 */
void HwiP_disableInterrupt(int32_t interruptNum)
{
#ifdef SUBSYS_DSS
    EventCombiner_disableEvent(interruptNum);
#else
    Hwi_disableInterrupt(interruptNum);
#endif
}

/*
 *  ======== HwiP_enableInterrupt ========
 */
void HwiP_enableInterrupt(int32_t interruptNum)
{
#ifdef SUBSYS_DSS
    EventCombiner_enableEvent(interruptNum);
#else
    Hwi_enableInterrupt(interruptNum);
#endif
}

/*
 *  ======== HwiP_Params_init ========
 */
void HwiP_Params_init(HwiP_Params *params)
{
    params->name      = NULL;
    params->arg       = 0;
    params->priority  = ~0;
    params->enableInt = TRUE;
#ifdef SUBSYS_MSS
    params->type = HwiP_Type_IRQ;
#endif
}

/*
 *  ======== HwiP_restore ========
 */
void HwiP_restore(uintptr_t key)
{
    Hwi_restore(key);
}


void HwiP_excSetBuffers(uintptr_t context, uintptr_t execStack)
{
    // Hwi_excSetBuffers(context, execStack);
}
