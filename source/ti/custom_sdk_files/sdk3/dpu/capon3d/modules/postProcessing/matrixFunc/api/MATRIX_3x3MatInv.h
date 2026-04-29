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


#ifndef MATRIX_3x3MATINVER
#define MATRIX_3x3MATINVER


/**
 *  \fn     void 		MATRIX_single3x3MatInv (
 *          							IN      cplx32_t * RESTRICT Input,
 *          							OUT     cplxf_t * RESTRICT output);
 *
 *  \brief   Single 3x3 matrix (complex positive semi-definitive Hermitian) inversion using cofactor method.
 *
 *  \param[in]    Input
 *              Input 3x3 matrix that needs to be inversed, stored sequentially
 *              in format (0,0), (0,1), (0,2), (1,0), (1,1), (1,2),(2,0), (2,1)...(2,2).
 *
 *  \param[out]   output
 *              Output 3x3 matrix. Stored sequentially as the input.
 *
 *  \pre     Input matrix must be complex positive semi-definitive Hermitian matrix
 *
 *  \post
 *
 *  \sa
 *
 */
extern void MATRIX_single3x3MatInv(
    IN cplx32_t *RESTRICT Input,
    OUT cplxf_t *RESTRICT output);

/**
 *  \fn     void 		MATRIX_multi3x3MatInvFltOut (
 *          							IN      cplx32_t * RESTRICT Input,
 *          							IN      int32_t 		n,
 *          							OUT     cplxf_t * RESTRICT out);
 *
 *  \brief   Multiple 3x3 matrices (complex positive semi-definitive Hermitian) inversion using cofactor method with floating-point output.
 *
 *  \param[in]    Input
 *              Input 3x3 matrices that needs to be inverted, stored sequentially
 *              in format (0,0), (0,1), (0,2), (1,0), (1,1), (1,2),(2,0), (2,1)...(2,2).
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[in]    n
 *              Number of input matrices to be inverted.
 *
 *  \param[out]   out
 *              Output 3x3 matrix. Stored sequentially as the input. Must be aligned to 8-byte boundary.
 *
 *  \pre     Input matrix must be complex positive semi-definitive Hermitian matrix
 *
 *  \post
 *
 *  \sa
 *
 */
extern void MATRIX_multi3x3MatInvFltOut(
    IN cplx32_t *RESTRICT Input,
    IN int32_t            n,
    OUT cplxf_t *RESTRICT out);


/**
 *  \fn     void 		MATRIX_multi3x3MatInvFxdOut (
 *          							IN      cplx32_t * RESTRICT Input,
 *          							IN      int32_t 		n,
 *          							IN      int32_t         range,
 *          							OUT     int32_t	 * RESTRICT Qinv,
 *          							OUT     cplx16_t * RESTRICT out);
 *
 *  \brief   Multiple 3x3 matrices (complex positive semi-definitive Hermitian) inversion using cofactor method
 *           with block fixed-point output.
 *
 *  \param[in]    Input
 *              Input 3x3 matrices that needs to be inverted, stored sequentially
 *              in format (0,0), (0,1), (0,2), (1,0), (1,1), (1,2),(2,0), (2,1)...(2,2).
 *              Must be aligned to 8-byte boundary.
 *
 *  \param[in]    n
 *              Number of input matrices to be inverted.
 *
 *  \param[in]   range
 *              The full range of the output. For example, if we set it to 14, that means the real and imaginary
 *              part of the output elements will not exceed 14-bit with sign.
 *
 *  \param[out]   Qinv
 *              Output block Q value for the inverse matrices.
 *
 *  \param[out]   out
 *              Output 3x3 matrix. Stored sequentially as the input. Must be aligned to 8-byte boundary.
 *
 *  \pre     Input matrix must be complex positive semi-definitive Hermitian matrix
 *
 *  \post
 *
 *  \sa
 *
 */
extern void MATRIX_multi3x3MatInvFxdOut(
    IN cplx32_t *RESTRICT  Input,
    IN int32_t             n,
    IN int32_t             range,
    OUT int32_t *RESTRICT  Qinv,
    OUT cplx16_t *RESTRICT out);
#endif // MATRIX_3x3MATINVER
