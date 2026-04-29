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

#ifndef IMAGE_VALIDITY_H
#define IMAGE_VALIDITY_H

#ifdef __cplusplus
extern "C"
{
#endif

    /** @addtogroup SBL_INTERNAL_DATA_STRUCTURE
     @{ */

    /*!
     *  @brief Authentication states.
     */
    typedef enum SBL_AUTH_STATE_t
    {
        SBL_AUTH_STATE_START = 0, /**< Auth State start.      */
        SBL_AUTH_STATE_PROCESS, /**< Auth state process.    */
        SBL_AUTH_STATE_END, /**< Auth state end.        */
        SBL_AUTH_STATE_ALIGN /**< Auth state align.      */
    } SBL_AUTH_STATE;

    /*!
     *  @brief Authentication states.
     */
    typedef enum SBL_DECRYPT_STATE_t
    {
        SBL_DECRYPT_STATE_START = 0, /**< Decrypt State start.      */
        SBL_DECRYPT_STATE_PROCESS, /**< Decrypt state process.    */
        SBL_DECRYPT_STATE_END, /**< Decrypt state end.        */
        SBL_DECRYPT_STATE_ALIGN /**< Decrypt state align.      */
    } SBL_DECRYPT_STATE;

    /*!
     *  @brief Authentication state m/c parameters.
     */
    typedef struct SBL_AuthProcess_t
    {
        uint32_t authSize; /**< Image size to authenticated.         */
        uint32_t authSizeRead; /**< Image size processed.                */
        uint32_t numAlignBytes; /**< Number of alignment bytes.           */
        uint8_t  authState; /**< Auth state m/c state.                */
        uint8_t  authBlkType; /**< Auth current blk type.               */
        uint8_t  noFileIncr; /**< Flag to skip numFiles incrementing.  */
        uint8_t  numFilesWritten; /**< Number of images processed.          */
    } SBL_AuthProcess;

    /*!
     *  @brief Decryption state m/c parameters.
     */
    typedef struct SBL_DecryptProcess_t
    {
        uint32_t decryptLength; /**< Image size to decrypted.     */
        uint32_t decryptSizeRead; /**< Image size processed.        */
        uint32_t numAlignBytes; /**< Number of alignment bytes.   */
        uint32_t imageId; /**< Image id.                    */
        uint8_t  decryptState; /**< Decrypt state m/c state.     */
        uint8_t  numFilesWritten; /**< Number of images processed.  */
    } SBL_DecryptProcess;

    /**
    @}
    */

    extern void    SBL_imageDecryptParamsInit(void);
    extern int32_t SBL_decryptImage(uint8_t *cipherText, uint8_t *decryptedData, uint32_t dataLength);
    extern void    SBL_imageAuthParamsInit(void);
    extern int32_t SBL_imageValidationCheck(uint32_t *readPtr, uint32_t bufferLen);

#ifdef __cplusplus
}
#endif
#endif
