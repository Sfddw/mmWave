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

#ifndef SBL_INTERNAL_H
#define SBL_INTERNAL_H

#include <ti/drivers/osal/SemaphoreP.h>
#include <ti/drivers/crc/crc.h>
#include <ti/drivers/soc/soc.h>
#include <ti/drivers/uart/UART.h>
#include <ti/drivers/qspiflash/qspiflash.h>

#include "ti/utils/diag_sbl/sbl.h"
#include "ti/utils/diag_sbl/include/buffer_mgmt.h"
#include "ti/utils/diag_sbl/include/image_parser.h"
#include "ti/utils/diag_sbl/include/image_validity.h"
#include "ti/utils/diag_sbl/include/sbl_error.h"
#include "ti/utils/diag_sbl/include/transport.h"


#ifdef __cplusplus
extern "C"
{
#endif

/**
@defgroup SBL_INTERNAL_DATA_STRUCTURE      SBL Internal Data Structures
@ingroup SBL
@brief
*   The section has a list of all internal data structures which are used internally
*   by the SBL module.
*/
/**
@defgroup SBL_INTERNAL_FUNCTION             SBL Internal Functions
@ingroup SBL
@brief
*   The section has a list of all internal functions which are used internally
*   by the SBL module.
*/

/*
 * @brief   Macro to check the error status flags have been set.
 */
#define SBL_CHECK_ERROR_STATUS ((gSblMCB.errorStatus & 0x0000003FFFFFFFFFU) != 0U)

/** @addtogroup SBL_INTERNAL_DATA_STRUCTURE
 @{ */

/**
 * @brief   Size of the vector table
 */
#define SBL_VECTOR_TABLE_SIZE 64U

    /*!
     * @brief
     *      SBL Transport related data structure.
     *
     * @details
     *      The structure describes the transport data fields used to download the meta image.
     */
    typedef struct SBL_Transport_t
    {
        /**
         * @brief   Number of packets received.
         */
        uint32_t numRxPackets;

        /**
         * @brief   Number of ACKs sent.
         */
        uint32_t numACKS;

        /**
         * @brief   Number of NACKs sent.
         */
        uint32_t numNAKS;

        /**
         * @brief   Number of errors detected.
         */
        uint32_t retransErrors;
    } SBL_Transport;

    /*!
     * @brief
     *  SBL Master Control Block
     *
     * @details
     *  The structure describes the SBL internal data structures and is used to hold the relevant
     *  information with respect to the SBL module.
     */
    typedef struct SBL_MCB_t
    {
        /**
         * @brief   Meta header validation status.
         */
        volatile uint8_t metaHdrAbsent;

        /**
         * @brief   The multicore meta image must have atleast an MSS image present.
         *          MSS image validation status.
         */
        volatile uint8_t mssImagePresent;

        /*
         * @brief   Track the BSS MPU configuration.
         */
        volatile uint8_t bssClockMpuInit;

        /**
         * @brief   Track the error status.
         */
        volatile uint64_t errorStatus;

        /**
         * @brief   Number of files done parsing.
         */
        uint8_t numFilesWritten;

        /**
         * @brief   Track the buffer parser state.
         */
        volatile uint32_t bufferParserState;

        /**
         * @brief   SOC handle.
         */
        SOC_Handle socHandle;

        /**
         * @brief   CRC handle.
         */
        CRC_Handle crcHandle;

        /**
         * @brief   QSPI handle.
         */
        QSPI_Handle qspiHandle;

        /**
         * @brief   UART handle.
         */
        UART_Handle uartHandle;

        /**
         * @brief   Semaphore for thread 1.
         */
        SemaphoreP_Handle threadCommSem1;

        /**
         * @brief   Semaphore for thread 2.
         */
        SemaphoreP_Handle threadCommSem2;

        /**
         * @brief   Interrupt vector table that is saved and restored.
         */
        uint8_t sblIntVecTable[SBL_VECTOR_TABLE_SIZE];

        /**
         * @brief   Internal buffer for holding config data.
         */
        uint8_t configFile[SBL_CONFIG_FILE_SIZE];

        /**
         * @brief   Processing is done in chunks of 2k.
         * Variable to track special handling for less than 2k bytes.
         */
        uint8_t lessThan2048;

        /**
         * @brief   Pointer to ping buffer.
         */
        uint8_t *pingAddr;

        /**
         * @brief   Pointer to pong buffer.
         */
        uint8_t *pongAddr;

        /**
         * @brief   Pointer to current ping/pong buffer in use.
         */
        uint8_t *currBuff;

        /**
         * @brief   Structure containing all the metaheader details.
         */
        SBL_MetaHeader metaHeader;

        /**
         * @brief Authentication state machine parameters.
         */
        SBL_AuthProcess authProcess;

        /**
         * @brief Decryption state machine parameters.
         */
        SBL_DecryptProcess decryptProcess;

        /**
         * @brief Image parser parameters.
         */
        SBL_ImageParams imageParams;

        /**
         * @brief Input buffer parameters.
         */
        SBL_InputBuffer inputBuffers;

        /**
         * @brief   Transport related statistics.
         */
        SBL_Transport trans;
    } SBL_MCB;

    /**
     * @brief
     *  Global SBL MCB Pointer.
     */
    extern SBL_MCB gSblMCB;

    /**
    @}
    */

#ifdef __cplusplus
}
#endif

#endif /* SBL_INTERNAL_H */
