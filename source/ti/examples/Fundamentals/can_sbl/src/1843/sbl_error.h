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

#ifndef SBL_ERROR_H
#define SBL_ERROR_H

#ifdef __cplusplus
extern "C"
{
#endif

#define SBL_RPRC_IMG1_AUTH_FAILURE ((uint64_t)(0x0000000000000001U)) /* BIT0 */
#define SBL_RPRC_IMG2_AUTH_FAILURE ((uint64_t)(0x0000000000000002U)) /* BIT1 */
#define SBL_RPRC_IMG3_AUTH_FAILURE ((uint64_t)(0x0000000000000004U)) /* BIT2 */
#define SBL_RPRC_HDR_NOT_FOUND     ((uint64_t)(0x0000000000000008U)) /* BIT3 */
#define SBL_METAHEADER_NOT_FOUND   ((uint64_t)(0x0000000000000010U)) /* BIT4 */

#define SBL_CERT_FIELD_INVALID_SUBSYSTEM ((uint64_t)(0x0000000000000020U)) /* BIT5 */

#define SBL_RPRC_PARSER_FILE_LENGTH_MISMATCH     ((uint64_t)(0x0000000000000040U)) /* BIT6 */
#define SBL_RPRC_PARSER_MSS_FILE_OFFSET_MISMATCH ((uint64_t)(0x0000000000000080U)) /* BIT7 */
#define SBL_RPRC_PARSER_BSS_FILE_OFFSET_MISMATCH ((uint64_t)(0x0000000000000100U)) /* BIT8 */
#define SBL_RPRC_PARSER_DSS_FILE_OFFSET_MISMATCH ((uint64_t)(0x0000000000000200U)) /* BIT9 */

#define SBL_MSSIMAGE_NOT_FOUND                      ((uint64_t)(0x0000000000000400U)) /* BIT10*/
#define SBL_METAHEADER_NUMFILES_ERROR               ((uint64_t)(0x0000000000000800U)) /* BIT11*/
#define SBL_METAHEADER_CRC_FAILURE                  ((uint64_t)(0x0000000000001000U)) /* BIT12*/
#define SBL_RPRC_IMG4_AUTH_FAILURE                  ((uint64_t)(0x0000000000002000U)) /* BIT13*/
#define SBL_RPRC_PARSER_CONFIG_FILE_OFFSET_MISMATCH ((uint64_t)(0x0000000000004000U)) /* BIT14*/

#ifdef __cplusplus
}
#endif

#endif /* SBL_ERROR_H */
