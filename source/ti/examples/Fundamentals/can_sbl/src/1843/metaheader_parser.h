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


#ifndef METAHEADER_PARSER_H
#define METAHEADER_PARSER_H

#ifdef __cplusplus
extern "C"
{
#endif

/** @addtogroup SBL_INTERNAL_DATA_STRUCTURE
 @{ */

/**
 *  @brief Maximum number files supported by the parser.
 */
#define SBL_NUM_FILES_SUPPORTED (5U)

/**
 *  @brief Metaheader start word.
 */
#define SBL_META_HDR_START (0x5254534DU)

/**
 *  @brief Metaheader end word.
 */
#define SBL_META_HDR_END (0x444E454DU)

    /*!
     *  @brief Device type.
     */
    typedef enum SBL_DeviceType_t
    {
        SBL_DEVICE_HS, /**< Device type HS.          */
        SBL_DEVICE_GP /**< Device type GP.          */
    } SBL_DeviceType;

    /*!
     *   @brief Structure containing image details.
     */
    typedef struct SBL_ImageDetails_t
    {
        uint32_t magicWord; /**< magic word of image.      */
        uint32_t fileOffset; /**< offset of the magic word. */
        uint32_t fileSize; /**< Image size.               */
        uint32_t fileCRCHi; /**< Image CRC [7-4] bytes.    */
        uint32_t fileCRCLo; /**< Image CRC [3-0] bytes.    */
        uint8_t  filePresent; /**< Image valid flag.         */
        uint8_t  fileType; /**< Image id.                 */
    } SBL_ImageDetails;

    /*!
     *   @brief Structure containing all the metaheader details.
     */
    typedef struct SBL_MetaHeader_t
    {
        uint32_t         numFiles; /**< Num of files present.       */
        uint32_t         devId; /**< Device Id.                  */
        uint32_t         hdrCRCHi; /**< Metaheader CRC [7-4] bytes. */
        uint32_t         hdrCRCLo; /**< Metaheader CRC [3-0] bytes. */
        uint32_t         imageSize; /**< Multicore image size.       */
        uint32_t         shMemAlloc; /**< shared memory allocation.   */
        SBL_DeviceType   deviceType; /**< Device type HS/GP.          */
        SBL_ImageDetails imageDetails[SBL_NUM_FILES_SUPPORTED]; /**< All image details.          */
    } SBL_MetaHeader;

    /**
    @}
    */

    extern uint32_t SBL_metaHeaderParser(uint32_t readPtr[]);

#ifdef __cplusplus
}
#endif

#endif
