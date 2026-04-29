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

#ifndef MATRIX_8X8MATINVER
#define MATRIX_8X8MATINVER

#include <source/ti/common/swpform.h>
#ifdef _TMS320C6X
#include "c6x.h"
#endif

#ifndef _TMS320C6600
#include <modules/utilities/radar_c674x.h>
#endif


/**
 *  \fn     void MATRIX_single8x8MatInv (
 *                                IN      cplx32_t * RESTRICT Input,
 *                                IN      int32_t * RESTRICT scratch,
 *                                OUT     cplxf_t  * output);
 *
 *  \brief   Single 8x8 matrix (complex positive semi-definitive Hermitian) inversion using block wise method.
 *
 *  \param[in]    Input
 *              Input 8x8 matrix that needs to be inversed, stored sequentially
 *              in format (1,1), (1,2).... (1,8), (2,1), (2,2)...(8,8).
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[out]    scratch
 *              Input pointer to the scratch memory. Must be of size 7 * 2 * 16 = 288 32-bit words.
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[out]   output
 *              Output 8x8 matrix. Stored sequentially as the input.
 *              Must be aligned to 8-byte boundary.
 *
 *  \pre     Input matrix must be complex positive semi-definitive Hermitian matrix
 *
 *  \post
 *
 *  \sa   MATRIX_4x4_BWInversionfp
 *
 */

extern void MATRIX_single8x8MatInv(
    IN cplx32_t *RESTRICT Input,
    IN int32_t *RESTRICT  scratch,
    OUT cplxf_t          *output);


/**
 *  \fn     void MATRIX_multi8x8MatInvFltOut (
 *                                IN      cplx32_t * RESTRICT Input,
 *                                IN      int32_t	  N,
 *                                IN      int32_t * RESTRICT scratch,
 *                                OUT     cplxf_t  * output);
 *
 *  \brief   Multiple 8x8 matrices (complex positive semi-definitive Hermitian) inversion using block wise method with floating-point output.
 *
 *  \param[in]    Input
 *              Input pointer to N of 8x8 matrices that needs to be inversed, stored sequentially
 *              in format (0,0), (0,1).... (0,7), (1,0), (1,1)...(7,7).
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[in]    N
 *              Number of 8x8 matrix to be inverted. .
 *
 *  \param[out]    scratch
 *              Input pointer to the scratch memory. Must be of size 6 * N * 2 * 16 = 192 * N 32-bit words.
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[out]   output
 *              Output 8x8 matrices. Stored sequentially as the input.
 *              Must be aligned to 8-byte boundary.
 *
 *  \pre     Input matrix must be complex positive semi-definitive Hermitian matrix
 *
 *  \post
 *
 *  \sa
 *
 */


extern void MATRIX_multi8x8MatInvFltOut(
    IN cplx32_t *RESTRICT Input,
    IN int32_t            N,
    IN int32_t *RESTRICT  scratch,
    OUT cplxf_t          *output);

/**
 *  \fn     void MATRIX_multi8x8MatInvFxdOut (
 *                                IN      cplx32_t * RESTRICT Input,
 *                                IN      int32_t	  N,
 *                                IN      int32_t * RESTRICT scratch,
 *								  IN      int32_t         range,
 *								  OUT     int32_t	 * RESTRICT Qinv,
 *                                OUT     cplx16_t  * output);
 *
 *  \brief   Multiple 8x8 matrices (complex positive semi-definitive Hermitian) inversion using block wise method with fixed-point output.
 *
 *  \param[in]    Input
 *              Input pointer to N of 8x8 matrices that needs to be inversed, stored sequentially
 *              in format (0,0), (0,1).... (0,7), (1,0), (1,1)...(7,7).
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[in]    N
 *              Number of 8x8 matrix to be inverted. .
 *
 *  \param[out]    scratch
 *              Input pointer to the scratch memory. Must be of size 6 * N * 2 * 16  + 64 * 2 * N = 320 * N 32-bit words.
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[in]   range
 *              The full range of the output. For example, if we set it to 14, that means the real and imaginary
 *              part of the output elements will not exceed 14-bit with sign.
 *
 *  \param[out]   Qinv
 *              Output block Q value for the inverse matrices.
 *
 *  \param[out]   output
 *              Output 8x8 matrices. Stored sequentially as the input.
 *              Must be aligned to 8-byte boundary.
 *
 *  \pre     Input matrix must be complex positive semi-definitive Hermitian matrix
 *
 *  \post
 *
 *  \sa
 *
 */


extern void MATRIX_multi8x8MatInvFxdOut(
    IN cplx32_t *RESTRICT Input,
    IN int32_t            N,
    IN int32_t *RESTRICT  scratch,
    IN int32_t            range,
    OUT int32_t *RESTRICT Qinv,
    OUT cplx16_t         *output);

#endif // MATRIX_8X8MATINVER
