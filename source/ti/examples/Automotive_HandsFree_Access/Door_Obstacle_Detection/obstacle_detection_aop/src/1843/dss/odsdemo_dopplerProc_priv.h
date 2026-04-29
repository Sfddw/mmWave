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

#ifndef ODSDEMO_DOPPLERPROC_RPIV_H
#define ODSDEMO_DOPPLERPROC_RPIV_H

#include <swpform.h>
#include <radar_c674x.h>

#define WIN1DLEFTSHFTGAP (2)


/*!
   \fn     RADARDEMO_dopplerProcWin2DFxdpinFltOut

   \brief   Windowing function for 2D FFT and prepare for the input to 2D FFT.

   \param[in]    fftSize2D
               Input 2D FFT size.

   \param[in]    inputPtr
               Pointer to 16-bit I/Q input. Must be aligned to 8-byte boundary.

   \param[in]    inWinFunc
               Input 2D windowing function in doppler domain.

   \param[out]    outputPtr
               Pointer to floating-point output buffer after 2D windowing, in the order of real[0] imag[0] real[1] imag[1]... in memory.
               Must be aligned to 8-byte boundary.

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

extern void RADARDEMO_dopplerProcWin2DFxdpinFltOut(
    IN uint32_t          fftSize2D,
    IN cplx16_t         *inputPtr,
    IN int16_t *RESTRICT inWinFunc,
    OUT float           *outputPtr);

/*!
   \fn     RADARDEMO_dopplerProcIntegrationFltp

   \brief   Single precision floating point integration, accumulate all rx ant.

   \param[in]    fftSize2D
               Input 2D FFT size.

   \param[in]    antIdx
               Index to antenna. First call to this function within the antenna loop, antIdx must be set to 0.

   \param[in]    inputPtr
               Single precision floating-point I/Q input, size of 2xFFT2Dsize. Must be aligned to 8-byte boundary.

   \param[in, out]    outputPtr
               Single precision power output (non-coherent combining) . Must be aligned to 8-byte boundary. This buffer is read-modify-write for antennas other than the first one.

   \pre       none

   \post      none


 */

extern void RADARDEMO_dopplerProcIntegrationFltp(
    IN uint32_t  fftSize2D,
    IN int32_t   antIdx,
    IN float    *inputPtr,
    INOUT float *outputPtr);


/*!
   \fn     RADARDEMO_dopplerProcIntegrationFltpAllAnt

   \brief   Single precision floating point integration, accumulate all rx ant.

   \param[in]    fftSize2D
               Input 2D FFT size.

   \param[in]    numAnt
               Number of antenna.

   \param[in]    inputPtr
               Single precision floating-point I/Q input, size of 2xFFT2Dsize, store one antenna after another. Must be aligned to 8-byte boundary.

   \param[in, out]    outputPtr
               Single precision power output (non-coherent combining) . Must be aligned to 8-byte boundary. This buffer is read-modify-write for antennas other than the first one.

   \pre       none

   \post      none

 */
extern void RADARDEMO_dopplerProcIntegrationFltpAllAnt(
    IN uint32_t  fftSize2D,
    IN int32_t   numAnt,
    IN float    *inputPtr,
    INOUT float *outputPtr);

/*!
   \fn     RADARDEMO_dopplerProcCRDCremoval

   \brief   Clutter removal by subtracting DC value.

   \param[in]    fftSize2D
               Input 2D FFT size.

   \param[in, out]    sigBuf
               Pointer to floating point I/Q samples.

   \pre       LITTLE ENDIAN ONLY

   \post      none


 */

extern void RADARDEMO_dopplerProcCRDCremoval(
    IN uint32_t fftSize2D,
    OUT float  *sigBuf);

extern void tw_gen_float(float *w, int n);

#ifdef _WIN32
extern void DSPF_sp_fftSPxSP(int N, float *ptr_x, float *ptr_w, float *ptr_y, unsigned char *brev, int n_min, int offset, int n_max);
#endif //_WIN32

#endif // ODSDEMO_DOPPLERPROC_RPIV_H
