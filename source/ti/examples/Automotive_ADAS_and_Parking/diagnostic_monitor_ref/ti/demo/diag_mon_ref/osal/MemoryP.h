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

/** @defgroup MEMORYP_OSAL      MemoryP OSAL Porting Layer
 *
 *  @brief      Memory Management Module for the RTOS Porting Interface
 *
 *  The MemoryP module allows application to perform memory allocation
 *  and cleanup. The module provides seperate API for:-
 *  - Data Buffer
 *  - Control Buffer
 *
 *  On systems with different memories applications could port the data
 *  buffers to be allocated from fast memory while control buffers could
 *  be allocated from slower memories.
 */
#ifndef ti_drivers_ports_MemoryP__include
#define ti_drivers_ports_MemoryP__include

/**
@defgroup MEMORYP_OSAL_EXTERNAL_FUNCTION            MemoryP OSAL External Functions
@ingroup MEMORYP_OSAL
@brief
* The section documents the external API exposed by the OSAL Porting layer.
*/

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

    /*!
     *  @brief    Memory Heap stats
     *
     *  Structure that contains the memory heap stats.
     */
    typedef struct
    {
        /*! Total size of heap in number of bytes */
        uint32_t totalSize;

        /*! Total size of free memory in the heap in number of bytes */
        uint32_t totalFreeSize;
    } MemoryP_Stats;

    /*!
     *  @brief  Function which is used to allocate memory for control operations.
     *
     *  @param  size        Size of the requested memory
     *  @param  alignment   Requested alignment in bytes
     *
     *  @return Pointer to the allocated memory on success or a NULL on an error
     *
     * \ingroup MEMORYP_OSAL_EXTERNAL_FUNCTION
     */
    extern void *MemoryP_ctrlAlloc(uint32_t size, uint8_t alignment);

    /*!
     *  @brief  Function which is used to free previously allocated control memory
     *
     *  @param  ptr         Pointer to the memory to be cleaned up
     *  @param  size        Size of the memory which is being cleaned up
     *
     *  @return None
     *
     * \ingroup MEMORYP_OSAL_EXTERNAL_FUNCTION
     */
    extern void MemoryP_ctrlFree(void *ptr, uint32_t size);

    /*!
     *  @brief  Function which is used to allocate memory for data operations.
     *
     *  @param  size        Size of the requested memory
     *  @param  alignment   Requested alignment in bytes
     *
     *  @return Pointer to the allocated memory on success or a NULL on an error
     *
     * \ingroup MEMORYP_OSAL_EXTERNAL_FUNCTION
     */
    extern void *MemoryP_dataAlloc(uint32_t size, uint8_t alignment);

    /*!
     *  @brief  Function which is used to free previously allocated data memory
     *
     *  @param  ptr         Pointer to the memory to be cleaned up
     *  @param  size        Size of the memory which is being cleaned up
     *
     *  @return None
     *
     * \ingroup MEMORYP_OSAL_EXTERNAL_FUNCTION
     */
    extern void MemoryP_dataFree(void *ptr, uint32_t size);

    /*!
     *  @brief  Function which is used to get data memory stats
     *
     *  @param  stats         Pointer to memory stats structure
     *
     *  @return None
     *
     * \ingroup MEMORYP_OSAL_EXTERNAL_FUNCTION
     */
    extern void MemoryP_getStats(MemoryP_Stats *stats);

#ifdef __cplusplus
}
#endif

#endif /* ti_drivers_ports_MemoryP__include */
