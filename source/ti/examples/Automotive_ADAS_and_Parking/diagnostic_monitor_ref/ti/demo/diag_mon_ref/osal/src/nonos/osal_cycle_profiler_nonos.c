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

#include "osal/osal.h"
/* mmWave SDL Include Files */
#include <ti/csl/csl.h>

/**************************************************************************
 **************************** Global Declarations *************************
 **************************************************************************/
#if defined(SUBSYS_MSS)
/**
 * @brief   Global variable for the Cycle Profiler MCB
 */
uint32_t gOSAL_CycleProfiler_counterId = 0U;
#endif

/**************************************************************************
 **************************** Extern Declarations *************************
 **************************************************************************/

/* This function is used only by the Test code to initialize the OSAL R4F
 * Cycle Profiling module. This is the reason why it has not been added to the
 * osal.h. The osal.h will only have a list of all the exported functions
 * used by the diagnostics and which need to be ported by the customer. */
extern void OSAL_R4F_CycleProfiler_init(uint32_t pmuCounterId);
extern void OSAL_C674_CycleProfiler_init(void);

/**************************************************************************
 ******************************** Functions *******************************
 **************************************************************************/
#if defined(SUBSYS_MSS)
/**
 *  @b Description
 *  @n
 *      The function is used to get the cycle count. On the
 *      R4F the cycle count is read from the PMU counter
 *      identifier which was specified when the module was
 *      initialized.
 *
 *  \ingroup OSAL_CYCLE_PROFILING
 *
 *  @retval
 *      Cycle count
 *
 * Design: did_mmwave_osal
 * Architecture: aid_mmwave_sdl_osal
 * Requirement: REQ_TAG(MMWSDL-28)
 */
uint32_t OSAL_R4F_CycleProfiler_getCount(void)
{
    /* Select the PMU counter and read the cycle count. */
    CSL_R4F_selectCounter(gOSAL_CycleProfiler_counterId);
    return CSL_R4F_getCycleCount();
}

/**
 *  @b Description
 *  @n
 *      The function is used to initialize the R4F PMU counters. The
 *      function will setup the PMU Counter specified in the argument
 *      and will use this for all cycle profiling.
 *
 *      This function is provided as reference only code and is invoked
 *      only from the unit test code.
 *
 *  @param[in] pmuCounterId
 *      PMU counter identifier
 *
 *  \ingroup OSAL_CYCLE_PROFILING
 *
 *  @retval
 *      Not applicable
 *
 * Design: did_mmwave_osal
 * Architecture: aid_mmwave_sdl_osal
 * Requirement: REQ_TAG(MMWSDL-28)
 */
void OSAL_R4F_CycleProfiler_init(uint32_t pmuCounterId)
{
    /* Sanity Checking: PMU Counter Id should be within range */
    if (pmuCounterId <= 2U)
    {
        /* Enable all the CPU Counters: */
        CSL_R4F_enableAllCounters();

        /* Reset all the counters */
        CSL_R4F_resetAllEventCounters();
        CSL_R4F_resetCycleCounter();

        /* Enable the cycle count: */
        CSL_R4F_enableCycleCount();

        /* Enable the Cycle Profiler: */
        gOSAL_CycleProfiler_counterId = pmuCounterId;

        /* Enable the counter: */
        CSL_R4F_selectCounter(gOSAL_CycleProfiler_counterId);
        CSL_R4F_enableCounter(gOSAL_CycleProfiler_counterId);
    }
}
#endif

#if defined(SUBSYS_DSS)
#include <c6x.h>
/**
 *  @b Description
 *  @n
 *      The function is used to get the cycle count. On the
 *      C674 the cycle counter is the snapshot of the TSCL
 *      register.
 *
 *  \ingroup OSAL_CYCLE_PROFILING
 *
 *  @retval
 *      Cycle count
 *
 * Design: did_mmwave_osal
 * Architecture: aid_mmwave_sdl_osal
 * Requirement: REQ_TAG(MMWSDL-38)
 */
uint32_t OSAL_C674_CycleProfiler_getCount(void)
{
    return TSCL;
}

/**
 *  @b Description
 *  @n
 *      The function is used to initialize the cycle profiler on the C674
 *
 *      This function is provided as reference only code and is invoked
 *      only from the unit test code.
 *
 *  \ingroup OSAL_CYCLE_PROFILING
 *
 *  @retval
 *      Not applicable
 *
 * Design: did_mmwave_osal
 * Architecture: aid_mmwave_sdl_osal
 * Requirement: REQ_TAG(MMWSDL-38)
 */
void OSAL_C674_CycleProfiler_init(void)
{
    /* Enable the C674 Timestamp counter: */
    TSCL = 0;
}
#endif
