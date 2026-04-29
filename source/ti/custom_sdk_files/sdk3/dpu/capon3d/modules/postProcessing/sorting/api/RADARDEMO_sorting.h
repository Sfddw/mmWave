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

#ifndef RADARDEMO_SORTING_H
#define RADARDEMO_SORTING_H

#include <source/ti/common/swpform.h>

/*!
   \fn     RADARDEMO_sortingMerge_generic

   \brief   Merge sort function in generic C, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in, out]   inputPtr
               Input vector.

   \param[in, out]   indxBuf
               index buffer, length of 2 * len int16_t type. Second half is used as scratch buffer.

        \param[out]    outputPtr
               Output sorted vector

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_sortingMerge_generic(
    IN uint32_t    len,
    IN float      *inputPtr,
    INOUT int16_t *indxBuf,
    OUT float     *outputPtr);


/*!
   \fn     RADARDEMO_sortingMerge_C66x

   \brief   Merge sort function in optimized C66x code, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in, out]   inputPtr
               Input vector.

   \param[in, out]   indxBuf
               index buffer, length of 2 * len int16_t type. Second half is used as scratch buffer.

   \param[out]    outputPtr
               Output sorted vector

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_sortingMerge_C66x(
    IN uint32_t    len,
    INOUT float   *outputPtr,
    INOUT int16_t *indxBuf,
    OUT float     *inputPtr);

/*!
   \fn     RADARDEMO_sortingBubble_generic

   \brief   Bubble sort function in generic C, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in,out]   inputPtr
               Input vector, output will be stored in place.

   \param[out]    indxArray
               Output index array for the sorted vector

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_sortingBubble_generic(
    IN uint32_t  len,
    INOUT float *inputPtr,
    OUT int16_t *indxArray);

/*!
   \fn     RADARDEMO_sortingBubble_C66x

   \brief   Bubble sort function in optimized C66x code, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in,out]   inputPtr
               Input vector, output will be stored in place.

   \param[out]    indxArray
               Output index array for the sorted vector, must be aligned to 8-byte bounday.

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_sortingBubble_C66x(
    IN uint32_t  len,
    INOUT float *inputPtr,
    OUT int16_t *indxArray);


/*!
   \fn     RADARDEMO_sortingSimple_generic

   \brief   Simple sort function in generic C, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in,out]   inputPtr
               Input vector, output will be stored in place.

   \param[out]    indxArray
               Output index array for the sorted vector

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_sortingSimple_generic(
    IN uint32_t  len,
    INOUT float *inputPtr,
    OUT int16_t *indxArray);

/*!
   \fn     RADARDEMO_sortingSimple_C66x

   \brief   Simple sort function in optimized C66x code, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in,out]   inputPtr
               Input vector, output will be stored in place, must be aligned to 8-byte bounday.

   \param[out]    indxArray
               Output index array for the sorted vector, must be aligned to 8-byte bounday.

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_sortingSimple_C66x(
    IN uint32_t  len,
    INOUT float *inputPtr,
    OUT int16_t *indxArray);


/*!
   \fn     RADARDEMO_sortingSimple_generic

   \brief   Simple ordered statistics function in generic C, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in]    k
               Rank out the output ordered statistics.

   \param[in,out]   inputPtr
               Input vector, output will be stored in place.

   \param[out]    indxArray
               Output index array for the sorted vector

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_osSimple_generic(
    IN uint32_t  len,
    IN uint32_t  k,
    INOUT float *inputPtr,
    OUT int16_t *indxArray);

/*!
   \fn     RADARDEMO_osSimple_C66x

   \brief   Simple ordered statistics function in optimized C66x, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in]    k
               Rank out the output ordered statistics.

   \param[in,out]   inputPtr
               Input vector, output will be stored in place.

   \param[out]    indxArray
               Output index array for the sorted vector

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_osSimple_C66x(
    IN uint32_t  len,
    IN uint32_t  k,
    INOUT float *inputPtr,
    OUT int16_t *indxArray);


/*!
   \fn     RADARDEMO_sortingSimple16_generic

   \brief   Simple sort function in generic C for 16-bit fixed point input, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in,out]   inputPtr
               Input vector, output will be stored in place.

   \param[out]    indxArray
               Output index array for the sorted vector

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_sortingSimple16_generic(
    IN uint32_t    len,
    INOUT int16_t *inputPtr,
    OUT int16_t   *indxArray);


/*!
   \fn     RADARDEMO_sorting16_C66x

   \brief   Sort function in optimized C66x for 16-bit fixed point input, in ascend order.

   \param[in]    len
               Length of the input vector.

   \param[in,out]   inputPtr
               Input vector, contents will be corrupted.

   \param[out]   outputPtr
               Output vector.

   \param[out]    indxArray
               Output index array for the sorted vector, of length 2*len, with second half used for temperary storage.

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

void RADARDEMO_sorting16_C66x(
    IN uint32_t  len,
    IN int16_t  *inputPtr,
    OUT int16_t *outputPtr,
    OUT int16_t *indxArray);


/*!
   \fn     RADARDEMO_sorting16_C66xV2

   \brief   Sort function in optimized C66x for 16-bit fixed point input, in ascend order.

   \param[in]    len
               Length of the input vector, must be multiple of 8.

   \param[in,out]   inputPtr
               Input vector, contents will be corrupted. Must be aligned to 8-byte boundary.

   \param[out]   outputPtr
               Output vector.

   \param[out]    indxArray
               Output index array for the sorted vector, of length 2*len, with second half used for temperary storage.
                           Must be aligned to 8-byte boundary.

   \pre       LITTLE ENDIAN ONLY, length must be multiple of 8.

   \post      none


 */

void RADARDEMO_sorting16_C66xV2(
    IN uint32_t           len,
    IN int16_t *RESTRICT  inputPtr,
    OUT int16_t *RESTRICT outputPtr,
    OUT int16_t *RESTRICT indxArray);
#endif // RADARDEMO_BYTEPROC_H
