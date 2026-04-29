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

/** @defgroup DEBUGP_OSAL      DebugP OSAL Porting Layer
 *
 * @brief      Debug support
 *
 *  The DebugP module allows application to do logging and assert checking.
 *
 *  DebugP_assert calls can be added into code. If the code
 *  is compiled with the compiler define DebugP_ASSERT_ENABLED set to a
 *  non-zero value, the call is passed onto the underlying assert checking.
 *  If DebugP_ASSERT_ENABLED is zero (or not defined), the calls are
 *  resolved to nothing.
 *
 *  This module sits on top of the assert checking of the underlying
 *  RTOS. Please refer to the underlying RTOS port implementation for
 *  more details.
 *
 *  Similarly, DebugP_logN calls can be added into code. If the code
 *  is compiled with the compiler define DebugP_LOG_ENABLED set to a
 *  non-zero value, the call is passed onto the underlying assert checking.
 *  If DebugP_LOG_ENABLED is zero (or not defined), the calls are
 *  resolved to nothing.

 *  This module sits on top of the logging of the underlying
 *  RTOS. Please refer to the underlying RTOS port implementation for
 *  more details.
 */

#ifndef ti_drivers_ports_DebugP__include
#define ti_drivers_ports_DebugP__include

/**
@defgroup DEBUGP_OSAL_EXTERNAL_FUNCTION            DebugP OSAL External Functions
@ingroup DEBUGP_OSAL
@brief
* The section documents the external API exposed by the OSAL Porting layer.
*/
/**
@defgroup DEBUGP_OSAL_DEFINTIONS                    DebugP OSAL Defintions
@ingroup DEBUGP_OSAL
@brief
*   The section has a list of all the definitions which are exposed to the developers
*/

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/** @addtogroup DEBUGP_OSAL_DEFINTIONS
 @{ */

/*!
 *  @brief    Assert Enabled
 *
 *  The defintion is used to control the feature if assertions are to be enabled
 *  or not. This flag can be enabled for debug builds by changing the file *OR*
 *  through the makefile.
 */
#ifndef DebugP_ASSERT_ENABLED
#define DebugP_ASSERT_ENABLED 0
#endif

/*!
 *  @brief    Log Enabled
 *
 *  The defintion is used to plug the logging API to the OS provided logging mechansim
 *  Application developers can port the backend Logging API as per their requirements
 */
#ifndef DebugP_LOG_ENABLED
#define DebugP_LOG_ENABLED 0
#endif

/**
@}
*/

/*!
 *  @brief  Assert checking function
 *
 *  If the expression is evaluated to true, the API does nothing.
 *  If it is evaluated to false, the underlying RTOS port implementation
 *  handles the assert via its mechanisms.
 *
 *  @param  expression Expression to evaluate
 *
 * \ingroup DEBUGP_OSAL_EXTERNAL_FUNCTION
 */
#if DebugP_ASSERT_ENABLED
    extern void _DebugP_assert(int expression, const char *file, int line);
#define DebugP_assert(expression) (_DebugP_assert(expression, \
                                                  __FILE__, \
                                                  __LINE__))
#else
#define DebugP_assert(expression)
#endif

/*!
 *  @brief  Debug log function with 0 parameters
 *
 *  The underlying RTOS port implementation handles the
 *  logging via its mechanisms.
 *
 *  @param  format "printf" format string
 *
 *  @sa DebugP_LOG_ENABLED
 *
 * \ingroup DEBUGP_OSAL_EXTERNAL_FUNCTION
 */
#if DebugP_LOG_ENABLED
    extern void DebugP_log0(const char *format);
#else
#define DebugP_log0(format)
#endif

/*!
 *  @brief  Debug log function with 1 parameters
 *
 *  The underlying RTOS port implementation handles the
 *  logging via its mechanisms.
 *
 *  @param  format "printf" format string
 *  @param  p1 first parameter to format string
 *
 * \ingroup DEBUGP_OSAL_EXTERNAL_FUNCTION
 */
#if DebugP_LOG_ENABLED
    extern void DebugP_log1(const char *format, uintptr_t p1);
#else
#define DebugP_log1(format, p1)
#endif

    /*!
     *  @brief  Debug log function with 2 parameters
     *
     *  The underlying RTOS port implementation handles the
     *  logging via its mechanisms.
     *
     *  @param  format "printf" format string
     *  @param  p1 first parameter to format string
     *  @param  p2 second parameter to format string
     *
     * \ingroup DEBUGP_OSAL_EXTERNAL_FUNCTION
     */

#if DebugP_LOG_ENABLED
    extern void DebugP_log2(const char *format, uintptr_t p1, uintptr_t p2);
#else
#define DebugP_log2(format, p1, p2)
#endif

/*!
 *  @brief  Debug log function with 3 parameters
 *
 *  The underlying RTOS port implementation handles the
 *  logging via its mechanisms.
 *
 *  @param  format "printf" format string
 *  @param  p1 first parameter to format string
 *  @param  p2 second parameter to format string
 *  @param  p3 third parameter to format string
 *
 * \ingroup DEBUGP_OSAL_EXTERNAL_FUNCTION
 */
#if DebugP_LOG_ENABLED
    extern void DebugP_log3(const char *format, uintptr_t p1, uintptr_t p2, uintptr_t p3);
#else
#define DebugP_log3(format, p1, p2, p3)
#endif

/*!
 *  @brief  Debug log function with 4 parameters
 *
 *  The underlying RTOS port implementation handles the
 *  logging via its mechanisms.
 *
 *  @param  format "printf" format string
 *  @param  p1 first parameter to format string
 *  @param  p2 second parameter to format string
 *  @param  p3 third parameter to format string
 *  @param  p4 fourth parameter to format string
 *
 * \ingroup DEBUGP_OSAL_EXTERNAL_FUNCTION
 */
#if DebugP_LOG_ENABLED
    extern void DebugP_log4(const char *format, uintptr_t p1, uintptr_t p2, uintptr_t p3, uintptr_t p4);
#else
#define DebugP_log4(format, p1, p2, p3, p4)
#endif

#ifdef __cplusplus
}
#endif

#endif /* ti_drivers_ports_DebugP__include */
