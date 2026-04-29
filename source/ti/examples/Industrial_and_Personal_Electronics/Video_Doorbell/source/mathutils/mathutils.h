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

#ifndef MATHUTILS_H
#define MATHUTILS_H

/**
@defgroup MATHUTILS_EXTERNAL_FUNCTION            Math Utility External Functions
@ingroup RANGE_PROC_DPU
@brief
*   The section has a list of all the exported API which the applications need to
*   invoke in order to use the mathUtils
*/

#ifdef __cplusplus
extern "C"
{
#endif

/*! PI constant */
#define PI_ 3.1415926535897

/**
 * @defgroup  FFT_WINDOW_TYPES        FFT_WINDOW_TYPES
 * @brief    FFT Window Types supptored in mathutils library
 * @{
 */
/*! @brief Hanning window */
#define MATHUTILS_WIN_HANNING 0U

/*! @brief Blackman window */
#define MATHUTILS_WIN_BLACKMAN 1U

/*! @brief Rectangular window */
#define MATHUTILS_WIN_RECT 2U

/*! @brief Kaiser window */
#define MATHUTILS_WIN_KAISER_256 3U
/** @}*/ /*FFT_WINDOW_TYPES*/

/*! Macro to round up input x to the nearest specified multiple m.
 *  e.g if x = 13 and m = 5 then it returns 15. Input must be an unsigned type */
#define MATHUTILS_ROUND_UP_UNSIGNED(x, m) ((((x) + (m)-1) / (m)) * (m))

/*! Round macro used to round float to integer, integer can be any size depending
 *  on usage e.g float y = 2.7; int32_t x = (int32_t)MATHUTILS_ROUND_FLOAT(y), x will be 3 */
#define MATHUTILS_ROUND_FLOAT(x) ((x) < 0 ? ((x)-0.5) : ((x) + 0.5))

/*! Saturate to 16-bit high macro. Usage y = MATHUTILS_SATURATE16_HIGH(x) */
#define MATHUTILS_SATURATE16_HIGH(x) ((x) > 32767 ? 32767 : (x))

/*! Saturate to 16-bit Low macro. Usage y = MATHUTILS_SATURATE16_HIGH(x) */
#define MATHUTILS_SATURATE16_LOW(x) ((x) < -32768 ? -32768 : (x))

/*! Saturate to 16-bit macro. Usage MATHUTILS_SATURATE16(x), saturates x back to x */
#define MATHUTILS_SATURATE16(x) \
    if (x > 32767) \
    { \
        x = 32767; \
    } \
    if (x < -32768) \
    { \
        x = -32768; \
    }

/*! Saturate to 21-bit macro. Usage MATHUTILS_SATURATE21(x), saturates x back to x */
#define MATHUTILS_SATURATE21(x) \
    if (x > 1048575) \
    { \
        x = 1048575; \
    } \
    if (x < -1048576) \
    { \
        x = -1048576; \
    }

/*! Rounding to Q15. Usage y = MATHUTILS_ROUND_Q15(x) */
#define MATHUTILS_ROUND_Q15(x) \
    ((x) + 0x4000) >> 15;

/*! Round and saturate to Q15. Usage MATHUTILS_ROUND_AND_SATURATE_Q15(x), rounds
 *  and saturates x back to itself */
#define MATHUTILS_ROUND_AND_SATURATE_Q15(x) \
    x = MATHUTILS_ROUND_Q15(x) \
        MATHUTILS_SATURATE16(x)

/*! Converts (unsigned) 16-bit FFT index to signed 16-bit value. Input value greater than or equal
 *  half the FFT size becomes negative.
 */
#define MATHUTILS_FFT_IDX_TO_SIGNED(_idx, _fftSize) ((_idx) < (_fftSize) / 2 ? \
                                                         ((int16_t)(_idx)) : \
                                                         ((int16_t)(_idx) - (int16_t)(_fftSize)))

#define INCLUDE_KAISER_WINDOW

    uint32_t mathUtils_ceilLog2(uint32_t x);
    uint32_t mathUtils_floorLog2(uint32_t x);
    uint32_t mathUtils_pow2roundup(uint32_t x);
    void     mathUtils_genWindow(uint32_t *win, uint32_t winLen, uint32_t winGenLen, uint32_t winType, uint32_t qFormat);

#ifdef __cplusplus
}
#endif

#endif
