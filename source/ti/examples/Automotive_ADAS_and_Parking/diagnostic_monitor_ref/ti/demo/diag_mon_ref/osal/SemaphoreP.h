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

/** ============================================================================
 *  @defgroup SEMAPHOREP_OSAL      SemaphoreP OSAL Porting Layer
 *
 *  @brief      Semaphore module for the RTOS Porting Interface
 *
 *  Semaphores can be counting semaphores or binary semaphores. Counting
 *  semaphores keep track of the number of times the semaphore has been posted
 *  with post functions. This is useful, for example, if you have a group of
 *  resources that are shared between tasks. Such tasks might call pend() to see
 *  if a resource is available before using one. A count of zero for a counting
 *  semaphore denotes that it is not available. A positive count denotes
 *  how many times a SemaphoreP_pend can be called before it is blocked (or
 *  returns SemaphoreP_TIMEOUT).
 *
 *  Binary semaphores can have only two states: available (count = 1) and
 *  unavailable (count = 0). They can be used to share a single resource
 *  between tasks. They can also be used for a basic signalling mechanism, where
 *  the semaphore can be posted multiple times. Binary semaphores do not keep
 *  track of the count; they simply track whether the semaphore has been posted
 *  or not.
 *
 *  ============================================================================
 */

#ifndef ti_drivers_ports_SemaphoreP__include
#define ti_drivers_ports_SemaphoreP__include

/**
@defgroup SEMAPHOREP_OSAL_EXTERNAL_FUNCTION            SemaphoreP OSAL External Functions
@ingroup SEMAPHOREP_OSAL
@brief
* The section documents the external API exposed by the OSAL Porting layer.
*/
/**
@defgroup SEMAPHOREP_OSAL_EXTERNAL_DATA_STRUCTURE      SemaphoreP OSAL External Data Structures
@ingroup SEMAPHOREP_OSAL
@brief
*   The section has a list of all the data structures which are exposed to the application
*/


#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

    /** @addtogroup SEMAPHOREP_OSAL_EXTERNAL_DATA_STRUCTURE
     @{ */

    /*!
     *  @brief    Status codes for SemaphoreP APIs
     */
    typedef enum
    {
        /*! API completed successfully */
        SemaphoreP_OK = 0,

        /*! API failed */
        SemaphoreP_FAILURE = -1,

        /*! API failed because of a timeout */
        SemaphoreP_TIMEOUT = -2
    } SemaphoreP_Status;

/*!
 *  @brief    Wait forever define
 */
#define SemaphoreP_WAIT_FOREVER 0xFFFFFFFFU

/*!
 *  @brief    No wait define
 */
#define SemaphoreP_NO_WAIT 0

    /*!
     *  @brief    Opaque client reference to an instance of a SemaphoreP
     *
     *  A SemaphoreP_Handle returned from the ::SemaphoreP_create represents that
     *  instance and  is used in the other instance based functions (e.g.
     *  ::SemaphoreP_post or ::SemaphoreP_pend, etc.).
     */
    typedef void *SemaphoreP_Handle;

    /*!
     *  @brief    Mode of the semaphore
     */
    typedef enum
    {
        SemaphoreP_Mode_COUNTING = 0x0,
        SemaphoreP_Mode_BINARY   = 0x1
    } SemaphoreP_Mode;

    /*!
     *  @brief    Basic SemaphoreP Parameters
     *
     *  Structure that contains the parameters are passed into ::SemaphoreP_create
     *  when creating a SemaphoreP instance. The ::SemaphoreP_Params_init function
     *  should be used to initialize the fields to default values before the
     *  application sets the fields manually. The SemaphoreP default parameters are
     *  noted in SemaphoreP_Params_init.
     */
    typedef struct
    {
        char *name; /*!< Name of the semaphore instance. Memory must
                        persist for the life of the semaphore instance */
        SemaphoreP_Mode mode; /*!< Mode for the semaphore */
        uint32_t        maxCount; /*!< The max count allowed for counting semaphore */
    } SemaphoreP_Params;
    /**
    @}
    */

    /*!
     *  @brief  Function to create a semaphore.
     *
     *  @param  count  Initial count of the semaphore. For binary semaphores,
     *                 only values of 0 or 1 are valid.
     *
     *  @param  params  Pointer to the instance configuration parameters. NULL
     *                  denotes to use the default parameters (SemaphoreP default
     *                  parameters as noted in ::SemaphoreP_Params_init.
     *
     *  @return A SemaphoreP_Handle on success or a NULL on an error
     *
     *  \ingroup SEMAPHOREP_OSAL_EXTERNAL_FUNCTION
     */
    extern SemaphoreP_Handle SemaphoreP_create(uint32_t           count,
                                               SemaphoreP_Params *params);

    /*!
     *  @brief  Function to delete a semaphore.
     *
     *  @param  handle  A SemaphoreP_Handle returned from ::SemaphoreP_create
     *
     *  @return Status of the functions
     *    - SemaphoreP_OK: Deleted the semaphore instance
     *    - SemaphoreP_FAILED: Failed to delete the semaphore instance
     *
     *  \ingroup SEMAPHOREP_OSAL_EXTERNAL_FUNCTION
     */
    extern SemaphoreP_Status SemaphoreP_delete(SemaphoreP_Handle handle);

    /*!
     *  @brief  Initialize params structure to default values.
     *
     *  The default parameters are:
     *   - mode: SemaphoreP_Mode_COUNTING
     *   - name: NULL
     *
     *  @param params  Pointer to the instance configuration parameters.
     *
     *  \ingroup SEMAPHOREP_OSAL_EXTERNAL_FUNCTION
     */
    extern void SemaphoreP_Params_init(SemaphoreP_Params *params);

    /*!
     *  @brief  Function to pend (wait) on a semaphore.
     *
     *  @param  handle  A SemaphoreP_Handle returned from ::SemaphoreP_create
     *
     *  @param  timeout Timeout (in milliseconds) to wait for the semaphore to
     *                  be posted (signalled).
     *
     *  @return Status of the functions
     *    - SemaphoreP_OK: Obtain the semaphore
     *    - SemaphoreP_TIMEOUT: Timed out. Semaphore was not obtained.
     *    - SemaphoreP_FAILED: Non-time out failure.
     *
     *  \ingroup SEMAPHOREP_OSAL_EXTERNAL_FUNCTION
     */
    extern SemaphoreP_Status SemaphoreP_pend(SemaphoreP_Handle handle,
                                             uint32_t          timeout);

    /*!
     *  @brief  Function to post (signal) a semaphore.
     *
     *  @param  handle  A SemaphoreP_Handle returned from ::SemaphoreP_create
     *
     *  @return Status of the functions
     *    - SemaphoreP_OK: Released the semaphore
     *    - SemaphoreP_FAILED: Failed to post the semaphore
     *
     *  \ingroup SEMAPHOREP_OSAL_EXTERNAL_FUNCTION
     */
    extern SemaphoreP_Status SemaphoreP_post(SemaphoreP_Handle handle);

    /*!
     *  @brief  Function to post (signal) a semaphore from an ClockP function.
     *
     *  @param  handle  A SemaphoreP_Handle returned from ::SemaphoreP_create
     *
     *  @return Status of the functions
     *    - SemaphoreP_OK: Released the semaphore
     *    - SemaphoreP_FAILED: Failed to post the semaphore
     *
     *  \ingroup SEMAPHOREP_OSAL_EXTERNAL_FUNCTION
     */
    extern SemaphoreP_Status SemaphoreP_postFromClock(SemaphoreP_Handle handle);

    /*!
     *  @brief  Function to post (signal) a semaphore from an ISR.
     *
     *  @param  handle  A SemaphoreP_Handle returned from ::SemaphoreP_create
     *
     *  @return Status of the functions
     *    - SemaphoreP_OK: Released the semaphore
     *    - SemaphoreP_FAILED: Failed to post the semaphore
     *
     *  \ingroup SEMAPHOREP_OSAL_EXTERNAL_FUNCTION
     */
    extern SemaphoreP_Status SemaphoreP_postFromISR(SemaphoreP_Handle handle);

#ifdef __cplusplus
}
#endif

#endif /* ti_drivers_ports_SemaphoreP__include */
