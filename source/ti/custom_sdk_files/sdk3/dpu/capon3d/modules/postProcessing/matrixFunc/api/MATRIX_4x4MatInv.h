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

#include <source/ti/common/swpform.h>
#ifdef _TMS320C6X
#include "c6x.h"
#endif


#ifndef MATRIX_4x4MATINVER
#define MATRIX_4x4MATINVER


/**
 *  \fn     void 		MATRIX_single4x4MatInv (
 *          							IN      cplx32_t * RESTRICT Input,
 *          							OUT     cplxf_t * RESTRICT output);
 *
 *  \brief   Single 4x4 matrix (complex positive semi-definitive Hermitian) inversion using blockwise method.
 *
 *  \param[in]    Input
 *              Input 4x4 matrix that needs to be inversed, stored sequentially
 *              in format (0,0), (0,1), (0,2), (0, 3), (1,0), (1,1)...(3, 2), (3, 3).
 *
 *  \param[out]   output
 *              Output 4x4 inversion of the input. Stored sequentially as the input.
 *
 *  \pre     Input matrix must be complex positive semi-definitive Hermitian matrix
 *
 *  \post
 *
 *  \sa
 *
 */

extern void MATRIX_single4x4MatInv(
    IN cplx32_t *RESTRICT Input,
    OUT cplxf_t *RESTRICT output);


/**
 *  \fn     void 		MATRIX_multi4x4MatInvFltOut (
 *          							IN      cplx32_t * RESTRICT Input,
 *          							IN      int32_t		N,
 *          							IN      int32_t    * RESTRICT localScratch,
 *          							OUT     cplxf_t * RESTRICT invA);
 *
 *  \brief   Multiple 4x4 matrices inversion (complex positive semi-definitive Hermitian) using block-wiss method.
 *
 *  \param[in]    Input
 *              Input 4x4 matrices that needs to be inverted, stored sequentially
 *              in format (0,0), (0,1), (0,2), (0, 3), (1,0), (1,1)...(3, 2), (3, 3).
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[in]    N
 *              Number of input matrices to be inverted. N must be multiple of 4.
 *
 *  \param[in]    localScratch
 *              Pointer to the scratch pad needed for local intermediate buffers. Must be of size 32 * n 32-bit words.
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[out]   invA
 *              Output 4x4 matrices. Stored sequentially as the input. Must be aligned to 8-byte boundary.
 *
 *  \pre     Input matrix must be complex positive semi-definitive Hermitian matrix
 *
 *  \post
 *
 *  \sa
 *
 */

extern void MATRIX_multi4x4MatInvFltOut(
    IN cplx32_t *RESTRICT Input,
    IN int32_t            N,
    IN int32_t *RESTRICT  localScratch,
    OUT cplxf_t *RESTRICT invA);


/**
 *  \fn     void 		MATRIX_multi4x4MatInvFxdOut (
 *          							IN  cplx32_t * RESTRICT Input,
 *          							IN  int32_t		N,
 *          							IN  int32_t    * RESTRICT localScratch,
 *          							IN  int32_t   range,
 *          							OUT int32_t	* RESTRICT Qinv,
 *          							OUT cplx16_t * RESTRICT invA);
 *
 *  \brief   Multiple 4x4 matrices (complex positive semi-definitive Hermitian) inversion using block-wisse method.
 *
 *  \param[in]    Input
 *              Input 4x4 matrices that needs to be inverted, stored sequentially
 *              in format (0,0), (0,1), (0,2), (0, 3), (1,0), (1,1)...(3, 2), (3, 3).
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[in]    N
 *              Number of input matrices to be inverted. N must be multiple of 4.
 *
 *  \param[in]    localScratch
 *              Pointer to the scratch pad needed for local intermediate buffers. Must be of size 32 * n 32-bit words.
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[in]   range
 *              The full range of the output. For example, if we set it to 14, that means the real and imaginary
 *              part of the output elements will not exceed 14-bit with sign.
 *
 *  \param[out]   Qinv
 *              Output block Q value for the inverse matrices.
 *
 *  \param[out]   invA
 *              Output 4x4 matrices. Stored sequentially as the input. Must be aligned to 8-byte boundary.
 *
 *  \pre     Input matrix must be complex positive semi-definitive Hermitian matrix
 *
 *  \post
 *
 *  \sa
 *
 */

extern void MATRIX_multi4x4MatInvFxdOut(
    IN cplx32_t *RESTRICT  Input,
    IN int32_t             N,
    IN int32_t *RESTRICT   localScratch,
    IN int32_t             range,
    OUT int32_t *RESTRICT  Qinv,
    OUT cplx16_t *RESTRICT invA);

#endif // MATRIX_4x4MATINVER
