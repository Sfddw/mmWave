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
/* SBL internal include file. */
#include "ti/utils/diag_sbl/include/sbl_internal.h"

/**************************************************************************
 *************************** Function Definitions *************************
 **************************************************************************/
/*!
 * @b Description
 *  @n
 *      This is the buffer management function that manages the input buffers.
 *      It invokes the parsing routine when the buffer is full.
 *
 *   @param[in]  inputBuffer
 *       Input data to sent from the interface
 *   @param[in]  bufferLen
 *       Length of the input buffer
 *   @param[in]  isLastBufferLcl
 *       Flag to indicate the the last buffer
 *
 *  \ingroup SBL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Not applicable
 *
 */
void SBL_bufferMgmt(uint32_t inputBuffer[], uint32_t bufferLen, uint8_t isLastBufferLcl)
{
    uint32_t bufferWrIdx;
    uint32_t loopCnt;
    uint32_t counter = 65535U;

    bufferWrIdx = gSblMCB.inputBuffers.bufferPrms[gSblMCB.inputBuffers.writeBufferIdx].buferLen;

    /* Start filling the buffer */
    for (loopCnt = 0U; loopCnt < (bufferLen / 4U); loopCnt++)
    {
        gSblMCB.inputBuffers.bufferPrms[gSblMCB.inputBuffers.writeBufferIdx].bufferstate = SBL_BUFFER_FILLING;

        gSblMCB.inputBuffers.bufferPrms[gSblMCB.inputBuffers.writeBufferIdx].inputBuffer[bufferWrIdx] = *inputBuffer;
        bufferWrIdx++;
        inputBuffer++;
        gSblMCB.inputBuffers.bufferPrms[gSblMCB.inputBuffers.writeBufferIdx].buferLen = (bufferWrIdx);

        /* Check if buffer is full */
        if (bufferWrIdx >= (SBL_INPUT_BUFFER_SIZE))
        {
            /* Change the buffer state to indicate buffer is full */
            gSblMCB.inputBuffers.bufferPrms[gSblMCB.inputBuffers.writeBufferIdx].bufferstate = SBL_BUFFER_FULL;
            gSblMCB.inputBuffers.writeBufferIdx++;

            /* Compute the next input buffer write index */
            gSblMCB.inputBuffers.writeBufferIdx = (gSblMCB.inputBuffers.writeBufferIdx % SBL_NUM_INPUT_BUFFERS);

            /* Reset the local buffer write index */
            bufferWrIdx = 0U;
            do
            {
                /* Parsing not done.. Wait here!! */
                counter--;
            } while ((counter > 0U) &&
                     (gSblMCB.inputBuffers.bufferPrms[gSblMCB.inputBuffers.writeBufferIdx].bufferstate != SBL_BUFFER_EMPTY));
            /* Call the buffer parser */
            SBL_multicoreImageParser();
        }
    }
    if (isLastBufferLcl == 1U)
    {
        /* Call the buffer parser for the last buffer */
        SBL_multicoreImageParser();
    }
}


void SBL_resetBuffers(void)
{
    /* Mark buffer as empty as the parsing is complete */
    gSblMCB.inputBuffers.bufferPrms[gSblMCB.inputBuffers.readBufferIdx].bufferstate = SBL_BUFFER_EMPTY;
    gSblMCB.inputBuffers.bufferPrms[gSblMCB.inputBuffers.readBufferIdx].buferLen    = 0U;

    gSblMCB.inputBuffers.readBufferIdx++;
    gSblMCB.inputBuffers.readBufferIdx = (gSblMCB.inputBuffers.readBufferIdx % SBL_NUM_INPUT_BUFFERS);
}
