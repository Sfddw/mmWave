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

#ifndef OSAL_H
#define OSAL_H

/**
@defgroup OSAL                  Operation System Porting Layer
@ingroup MMWAVE_SDL
@brief
*   Operating System Porting Layer
*
@details
*   The OSAL layer has been designed to ensure that the diagnostics
*   can be ported and used within an operating system with minimal
*   changes.
*
*   The mmWave SDL package has been ported and tested on a bare metal
*   i.e. no operating system. However if an embedded system RTOS is being
*   used there are certain aspects which need to be accounted for.
*
*   * Entry Point:\n
*   * Interrupt/Exception Managment:\n
*   * Cycle Profiling:\n
*   * ESM:\n
*/
/**
@defgroup OSAL_CYCLE_PROFILING                  Cycle Profiling
@ingroup OSAL
@details
* The cycle profiling functionality allows CPU architecture specific counters
* to be used to get the cycle counts for benchmarking the diagnostic functions.
* This is also used to implement the timeout facilities which ensure that
* diagnostic functions on error conditions do not get stuck in endless while
* loops
*/
/**
@defgroup OSAL_INTERRUPT                        Interrupt Management
@ingroup OSAL
@details
* The interrupt layer is reponsible for the installation of the CPU architecture
* interrupt vector table. The interrupt layer allows applications to install
* handlers for interrupts & exceptions. It ensures that the exception entry & exit
* is as per the CPU specifications.
*/
/**
@defgroup OSAL_ESM_DRV_INTERFACE                ESM Driver Interface
@ingroup OSAL
@details
* The ESM driver is not a part of the operating system. However all applications
* executing in the system will have an ESM driver executing in the system. The
* mmWave SDL diagnostic functions will be generating ESM errors in the system
* and the interface defined here will allow the SDL layer to work with the
* existing drivers to properly handle the diagnostic errors.
*/
/**
@defgroup OSAL_STRUCTURES                       Exported Data Structures
@ingroup OSAL
@details
* The section has a list of all the data structures which are available
* to the applications.
*/
/**
@defgroup OSAL_INTERNAL_FUNCTIONS               Internal Functions
@ingroup OSAL
@details
* The section has a list of the internal functions which are not exposed
* and should not be used by the applications.
*/
/**
@defgroup OSAL_INTERNAL_STRUCTURES              Internal Structures
@ingroup OSAL
@details
* The section has a list of the internal data structures which are not exposed
* and should not be used by the applications.
*/

/**************************************************************************
 *************************** Include Files ********************************
 **************************************************************************/
#include <stdint.h>
#include <stdio.h>

/* mmWave SDL Include files: */
#include <ti/csl/csl.h>

#ifdef __cplusplus
extern "C"
{
#endif

    /** @addtogroup OSAL_STRUCTURES
     @{ */

    /**
     * @brief
     *  Hook Function
     *
     * @details
     *  This is the generic hook function. Hooks can be registered
     *  and will be invoked on the reception of the specified
     *  interrupt/CPU exception.
     */
    typedef void (*OSAL_HookFxn)(void);

    /**
     * @brief
     *  R4F Exception
     *
     * @details
     *  The enumeration describes the R4F Exceptions. These are as per the
     *  ARM R4F documentation.
     */
    typedef enum OSAL_R4F_Exception_e
    {
        /**
         * @brief   Prefetch Abort Exception
         */
        OSAL_R4F_Exception_PREFETCH_ABORT = 0x1,

        /**
         * @brief   Data Abort Exception
         */
        OSAL_R4F_Exception_DATA_ABORT,

        /**
         * @brief   Supervisor Call
         */
        OSAL_R4F_Exception_SVC,

        /**
         * @brief   Undefined Instruction Exception
         */
        OSAL_R4F_Exception_UNDEFINED_INSTR
    } OSAL_R4F_Exception;

    /**
    @}
    */

    /**************************************************************************
     ************************* Extern Declarations ****************************
     **************************************************************************/

    /*************************************************************************
     * Interrupt Management Module Exported API for the R4F
     ************************************************************************/
    extern void OSAL_R4F_Interrupt_addHook(uint8_t irq, uint8_t fiqType, OSAL_HookFxn hookFxn);
    extern void OSAL_R4F_Interrupt_delHook(uint8_t irq);
    extern void OSAL_R4F_Interrupt_addExceptionHook(OSAL_R4F_Exception type, OSAL_HookFxn fxn);
    extern void OSAL_R4F_Interrupt_delExceptionHook(OSAL_R4F_Exception type);

    /*************************************************************************
     * Cycle Profiling Module Exported API for the R4F
     ************************************************************************/
    extern uint32_t OSAL_R4F_CycleProfiler_getCount(void);

    /*************************************************************************
     * ESM Driver Interface Module Exported API for the R4F
     ************************************************************************/
    extern void OSAL_R4F_ESMDrv_addHook(const CSL_ESM_ErrorChannel *ptrErrorChannel, OSAL_HookFxn fxn);
    extern void OSAL_R4F_ESMDrv_delHook(const CSL_ESM_ErrorChannel *ptrErrorChannel);

    /* R4F handling of DSS ESM */
    extern uint8_t OSAL_R4F_DSSESMDrv_getInterrupt(CSL_ESM_ErrorChannel *ptrDSSErrorChannel);
    extern void    OSAL_R4F_DSSESMDrv_enableInterrupt(const CSL_ESM_ErrorChannel *ptrDSSErrorChannel);
    extern void    OSAL_R4F_DSSESMDrv_disableInterrupt(const CSL_ESM_ErrorChannel *ptrDSSErrorChannel);
    extern void    OSAL_R4F_DSSESMDrv_clearInterrupt(const CSL_ESM_ErrorChannel *ptrDSSErrorChannel);

    /*************************************************************************
     * Interrupt Management Module Exported API for the C674
     ************************************************************************/
    extern void     OSAL_C674_Interrupt_addHook(uint8_t eventId, OSAL_HookFxn hookFxn);
    extern void     OSAL_C674_Interrupt_delHook(uint8_t eventId);
    extern void     OSAL_C674_Interrupt_init(void);
    extern void     OSAL_C674_IntEventClear(uint8_t eventId);
    extern uint32_t OSAL_C674_IntGlobalDisable(void);
    extern void     OSAL_C674_IntGlobalRestore(uint32_t restoreValue);
    extern void     OSAL_C674_SetEventCombiner(uint8_t eventId);
    extern void     OSAL_C674_ClearEventCombiner(uint8_t eventId);

    /*************************************************************************
     * NMI Management Module Exported API for the C674
     ************************************************************************/
    extern void OSAL_C674_NMI_addHook(OSAL_HookFxn hookFxn);
    extern void OSAL_C674_NMI_delHook(void);

    /*************************************************************************
     * Cycle Profiling Module Exported API for the C674
     ************************************************************************/
    extern void     OSAL_C674_CycleProfiler_init(void);
    extern uint32_t OSAL_C674_CycleProfiler_getCount(void);


    /*************************************************************************
     * ESM Driver Interface Module Exported API for the C674
     ************************************************************************/
    extern void OSAL_C674_ESMDrv_init(void);
    extern void OSAL_C674_ESMDrv_addHook(const CSL_ESM_ErrorChannel *ptrErrorChannel, OSAL_HookFxn fxn);
    extern void OSAL_C674_ESMDrv_delHook(const CSL_ESM_ErrorChannel *ptrErrorChannel);

#ifdef __cplusplus
}
#endif

#endif /* OSAL_H */
