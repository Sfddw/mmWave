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


#ifndef BUFFER_MGMT_H
#define BUFFER_MGMT_H

#ifdef __cplusplus
extern "C"
{
#endif

    /** @addtogroup SBL_INTERNAL_DATA_STRUCTURE
     @{ */

#define SBL_INPUT_BUFFER_SIZE (512U) /**< Size of the buffers in words. */
#define SBL_NUM_INPUT_BUFFERS (2U) /**< Number of input buffers.      */

    /*!
     *  @brief  Current buffer states
     */
    typedef enum SBL_BufferState_t
    {
        SBL_BUFFER_EMPTY = 0, /**< Empty available buffer.   */
        SBL_BUFFER_FILLING, /**< Buffer busy with data being read into the buffer.   */
        SBL_BUFFER_FULL /**< Buffer has data ready to be processed.   */
    } SBL_BufferState;

    /*!
     *  @brief Structure containing buffer structure parameters.
     */
    typedef struct SBL_BufferParams_t
    {
        uint32_t        inputBuffer[SBL_INPUT_BUFFER_SIZE]; /**< Input buffer.         */
        uint32_t        buferLen; /**< Input buffer length.  */
        SBL_BufferState bufferstate; /**< Input buffer state.   */
    } SBL_BufferParams;

    /*!
     *  @brief Input buffer structure used for image parsing.
     */
    typedef struct SBL_InputBuffer_t
    {
        SBL_BufferParams bufferPrms[SBL_NUM_INPUT_BUFFERS]; /**< Input buffer parameters.   */
        uint32_t         writeBufferIdx; /**< Write buffer index.        */
        uint32_t         readBufferIdx; /**< Read buffer index.         */
    } SBL_InputBuffer;

    /**
    @}
    */

    extern void SBL_bufferMgmt(uint32_t inputBuffer[], uint32_t bufferLen, uint8_t isLastBufferLcl);
    extern void SBL_resetBuffers(void);

#ifdef __cplusplus
}
#endif
#endif
