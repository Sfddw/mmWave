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
#include <stdio.h>
#include <stdint.h>

/* MMWSDK include files */
#include <ti/common/sys_common.h>
#include <ti/drivers/osal/DebugP.h>

/* SBL internal include file. */
#include "ti/utils/diag_sbl/include/sbl_internal.h"

/**************************************************************************
 *************************** Global Variables *****************************
 **************************************************************************/
#pragma DATA_ALIGN(metaHeaderLcl, 64);
uint32_t metaHeaderLcl[8U + (SBL_NUM_FILES_SUPPORTED * 8U)] = { 0U };

/**************************************************************************
 *************************** Function Definitions *************************
 **************************************************************************/
/*!
 *  @b Description
 *  @n
 *      This function extracts the image details from Meta Header.
 *
 *  @param[in] bufferPtrLcl
 *      Buffer pointer.
 *
 *  \ingroup SBL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Number of bytes read.
 */
static uint32_t SBL_imageDetailParse(uint32_t bufferPtrLcl[])
{
    uint32_t numBytesRead = 0U;
    uint32_t index;
    uint32_t fileTypeLcl;

    for (index = 0U; index < gSblMCB.metaHeader.numFiles; index++)
    {
        fileTypeLcl                                     = *bufferPtrLcl;
        gSblMCB.metaHeader.imageDetails[index].fileType = (uint8_t)fileTypeLcl;

        bufferPtrLcl++;
        numBytesRead += 4U;

        gSblMCB.metaHeader.imageDetails[index].magicWord = *bufferPtrLcl;
        bufferPtrLcl++;
        numBytesRead += 4U;


        gSblMCB.metaHeader.imageDetails[index].fileOffset = *bufferPtrLcl;
        bufferPtrLcl++;
        numBytesRead += 4U;

        gSblMCB.metaHeader.imageDetails[index].fileCRCHi = *bufferPtrLcl;
        bufferPtrLcl++;
        numBytesRead += 4U;

        gSblMCB.metaHeader.imageDetails[index].fileCRCLo = *bufferPtrLcl;
        bufferPtrLcl++;
        numBytesRead += 4U;

        gSblMCB.metaHeader.imageDetails[index].fileSize = *bufferPtrLcl;
        bufferPtrLcl++;
        numBytesRead += 4U;

        gSblMCB.metaHeader.imageDetails[index].filePresent = 1U;

        if ((((gSblMCB.metaHeader.imageDetails[index].magicWord & SBL_SUBSYSTEM_MASK) >>
              SBL_SUBSYSTEM_SHIFT) == SBL_MSS_SUBSYSTEM) ||
            (((gSblMCB.metaHeader.imageDetails[index].magicWord & SBL_SUBSYSTEM_MASK) >>
              SBL_SUBSYSTEM_SHIFT) == SBL_MSS_SUBSYSTEM_DEBUG))
        {
            gSblMCB.mssImagePresent = 1U;
        }

        /*read rsvd byte */
        bufferPtrLcl += 2U;
        numBytesRead += 8U;
    }
    return (numBytesRead);
}

/*!
 *  @b Description
 *  @n
 *      This function implements the parser for the meta header.
 *
 *  @param[in]  bufferPtr
 *      Pointer to the buffer containing the meta header.
 *
 *  \ingroup SBL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Number of bytes read.
 */
uint32_t SBL_metaHeaderParser(uint32_t bufferPtr[])
{
    uint32_t      numBytesRead = 0U;
    uint32_t      metaHeaderStart, metaHeaderEnd;
    uint64_t      crcResultCalculated, crcResultExpected;
    int8_t        status;
    uint32_t      bytesUsed;
    CRC_SigGenCfg signGenCfg;
    int32_t       errCode;
    uint32_t     *metaHdrStartVal = bufferPtr;

    gSblMCB.metaHdrAbsent = 0U;

    metaHeaderStart = *bufferPtr;
    bufferPtr++;
    numBytesRead += 4U;

    gSblMCB.metaHeader.numFiles = *bufferPtr;
    bufferPtr++;
    numBytesRead += 4U;

    gSblMCB.metaHeader.devId = *bufferPtr;
    bufferPtr++;
    numBytesRead += 4U;

    gSblMCB.metaHeader.hdrCRCHi = *bufferPtr;
    bufferPtr++;
    numBytesRead += 4U;

    gSblMCB.metaHeader.hdrCRCLo = *bufferPtr;
    bufferPtr++;
    numBytesRead += 4U;

    gSblMCB.metaHeader.imageSize = *bufferPtr;
    bufferPtr++;
    numBytesRead += 4U;

    if (metaHeaderStart != SBL_META_HDR_START)
    {
        gSblMCB.metaHdrAbsent = 1U;
        gSblMCB.errorStatus |= SBL_METAHEADER_NOT_FOUND;
        numBytesRead = 0U;
    }
    else
    {
        /* Number of files should not exceed 4U */
        if (gSblMCB.metaHeader.numFiles > SBL_NUM_FILES_SUPPORTED)
        {
            gSblMCB.metaHdrAbsent = 1U;
            gSblMCB.errorStatus |= SBL_METAHEADER_NUMFILES_ERROR;
            numBytesRead = 0U;
        }
        else
        {
            bytesUsed = SBL_imageDetailParse(bufferPtr);
            bufferPtr += (bytesUsed / 4U);
            numBytesRead += bytesUsed;

            if (gSblMCB.mssImagePresent == 0U)
            {
                gSblMCB.metaHdrAbsent = 1U;
                gSblMCB.errorStatus |= SBL_MSSIMAGE_NOT_FOUND;
                numBytesRead = 0U;
            }
            else
            {
                gSblMCB.metaHeader.shMemAlloc = *bufferPtr;
                bufferPtr++;
                numBytesRead += 4U;

                metaHeaderEnd = *bufferPtr;
                bufferPtr++;
                numBytesRead += 4U;

                if (metaHeaderEnd != SBL_META_HDR_END)
                {
                    SBL_printf("Error: Meta header end mismatch\r\n");
                    DebugP_assert(0);
                };

                (void)memcpy((void *)metaHeaderLcl, (void *)metaHdrStartVal, numBytesRead);
                metaHeaderLcl[3U] = 0U;
                metaHeaderLcl[4U] = 0U;

                if (gSblMCB.crcHandle == NULL)
                {
                    CRC_Config crcCfg;
                    /* Initialize the default CRC Configuration: */
                    CRC_initConfigParams(&crcCfg);
                    crcCfg.channel  = CRC_Channel_CH2;
                    crcCfg.mode     = CRC_Operational_Mode_FULL_CPU;
                    crcCfg.type     = CRC_Type_64BIT;
                    crcCfg.bitSwap  = CRC_BitSwap_MSB;
                    crcCfg.byteSwap = CRC_ByteSwap_ENABLED;
                    crcCfg.dataLen  = CRC_DataLen_64_BIT;

                    /* Open the CRC Driver: */
                    gSblMCB.crcHandle = CRC_open(&crcCfg, &errCode);
                    if (gSblMCB.crcHandle == NULL)
                    {
                        SBL_printf("Error: CRC Driver (Channel 2) open failed [Error code %d]\r\n", errCode);
                        DebugP_assert(0);
                    }
                }

                /* Compute Header CRC */
                signGenCfg.ptrData = (uint8_t *)metaHeaderLcl;
                signGenCfg.dataLen = numBytesRead;

                /* Allocate a unique transaction id: */
                if (CRC_getTransactionId(gSblMCB.crcHandle, &signGenCfg.transactionId, &errCode) < 0)
                {
                    SBL_printf("Error: CRC Driver (Channel 2) get transaction id failed [Error code %d]\r\n", errCode);
                    DebugP_assert(0);
                }
                /* Compute the signature for the specific data on Channel-1 */
                if (CRC_computeSignature(gSblMCB.crcHandle, &signGenCfg, &errCode) < 0)
                {
                    SBL_printf("Error: CRC Driver (Channel 2) compute signature failed [Error code %d]\r\n", errCode);
                    DebugP_assert(0);
                }

                /* Get the signature: This will give us the valid CRC signature and should also release
                 * the transaction identifier. */
                if (CRC_getSignature(gSblMCB.crcHandle, signGenCfg.transactionId, &crcResultCalculated, &errCode) < 0)
                {
                    SBL_printf("Error: CRC Driver (Channel 2) Get signature failed [Error %d]\r\n", errCode);
                    DebugP_assert(0);
                }

                if (CRC_close(gSblMCB.crcHandle, &errCode) < 0)
                {
                    SBL_printf("Error: CRC Driver close failed [Error code %d]\r\n", errCode);
                    DebugP_assert(0);
                }
                gSblMCB.crcHandle = NULL;

                crcResultExpected = gSblMCB.metaHeader.hdrCRCLo;
                crcResultExpected = crcResultExpected |
                    (((uint64_t)(gSblMCB.metaHeader.hdrCRCHi)) << (uint64_t)32U);
                status = (crcResultCalculated == crcResultExpected) ? 0 : MINUS_ONE;

                if (status < 0)
                {
                    gSblMCB.metaHdrAbsent = 1U;
                    gSblMCB.errorStatus |= SBL_METAHEADER_CRC_FAILURE;
                    numBytesRead = 0U;
                }
            }
        }
    }

    return (numBytesRead);
}
