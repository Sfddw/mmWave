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

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <math.h>
#include <assert.h>

#include "../mathutils.h"

#ifdef INCLUDE_KAISER_WINDOW
/*! Kaiser window - Stored as an array because the closed form calculation is inefficient.
 *  Requires a 256 pt range FFT (set the number of samples in the CLI equal to 256).
 */
uint32_t MATHUTILS_KAISER_WINDOW[128] = {
    14025,
    14704,
    15394,
    16094,
    16805,
    17527,
    18259,
    19000,
    19752,
    20513,
    21284,
    22065,
    22854,
    23653,
    24460,
    25276,
    26100,
    26933,
    27773,
    28622,
    29477,
    30340,
    31211,
    32088,
    32971,
    33861,
    34757,
    35659,
    36566,
    37479,
    38397,
    39319,
    40246,
    41177,
    42112,
    43050,
    43992,
    44937,
    45884,
    46834,
    47786,
    48740,
    49695,
    50651,
    51608,
    52566,
    53524,
    54482,
    55439,
    56396,
    57351,
    58305,
    59257,
    60207,
    61155,
    62100,
    63042,
    63980,
    64915,
    65846,
    66772,
    67693,
    68609,
    69520,
    70426,
    71325,
    72217,
    73103,
    73982,
    74854,
    75718,
    76573,
    77421,
    78260,
    79090,
    79910,
    80721,
    81522,
    82313,
    83093,
    83863,
    84622,
    85369,
    86104,
    86828,
    87539,
    88238,
    88924,
    89597,
    90257,
    90903,
    91535,
    92154,
    92758,
    93347,
    93922,
    94482,
    95027,
    95556,
    96070,
    96567,
    97049,
    97515,
    97964,
    98397,
    98813,
    99212,
    99594,
    99959,
    100307,
    100637,
    100949,
    101244,
    101521,
    101780,
    102021,
    102244,
    102448,
    102634,
    102802,
    102951,
    103082,
    103194,
    103288,
    103363,
    103419,
    103456,
    103475
};
#endif
/**
 *  @b Description
 *  @n
 *      Takes a 32bit integer to find floor(log2(x))
 *
 *  @param[in]  x       32bit integer.
 *
 *  @retval     floor(log2(x))
 *
 *  \ingroup MATHUTILS_EXTERNAL_FUNCTION
 */
uint32_t mathUtils_floorLog2(uint32_t x)
{
#ifdef SUBSYS_DSS
    uint32_t log2Val = 0;

    if (x == 0U)
    {
        /* Simulate HWA */
        log2Val = 0U;
    }
    else if ((x & 0x80000000U) != 0U)
    {
        log2Val = 31U; // limitation of _norm() on DSP, handle seperately
    }
    else
    {
        log2Val = 30 - __builtin_clz(x); // On DSP _norm(x) counts number of number of redundant sign bits
    }

    return (log2Val);
#else
    return (31 - __builtin_clz(x)); // On Arm _norm(x) counts number of leading zeros
#endif
}

/**
 *  @b Description
 *  @n
 *      Takes a 32bit integer to find ceil(log2(x))
 *
 *  @param[in]  x       32bit integer.
 *
 *  @retval     ceil(log2(x))
 *
 *  \ingroup MATHUTILS_EXTERNAL_FUNCTION
 */
uint32_t mathUtils_ceilLog2(uint32_t x)
{
    uint32_t idx;

    idx = mathUtils_floorLog2(x);

    if ((0x1U << idx) != x)
    {
        idx++;
    }
    return (idx);
}

/**
 *  @b Description
 *  @n
 *      Takes a 32bit integer to roundup value of power of 2.
 *
 *  @param[in]  x       32bit integer.
 *
 *  @retval     power of 2 roundup value.
 *
 *  \ingroup MATHUTILS_EXTERNAL_FUNCTION
 */
uint32_t mathUtils_pow2roundup(uint32_t x)
{
    uint32_t power = 1U;

    while (power < x)
        power *= 2U;

    return (power);
}

/**
 *  @b Description
 *  @n
 *      Function to generate window coefficients for FFT.
 *
 *  @param[out] win Pointer to output calculated window samples in Q17 format.
 *  @param[in]  winLen Length of window.
 *  @param[in]  winGenLen Length of window to be generated.
 *  @param[in]  winType Type of window, one of @ref FFT_WINDOW_TYPES
 *  @param[in]  qFormat Q format of generated window samples
 *  @retval none.
 *
 *  \ingroup MATHUTILS_EXTERNAL_FUNCTION
 */
void mathUtils_genWindow(uint32_t *win, uint32_t winLen, uint32_t winGenLen, uint32_t winType, uint32_t qFormat)
{
    uint32_t  oneQFormat = (1U << qFormat);
    uint32_t  winIndx;
    float     phi;
    uint32_t *pWinBuf;

    pWinBuf = win;

    phi = 2 * PI_ / ((float)winLen - 1);

    for (winIndx = 0; winIndx < winGenLen; winIndx++)
    {
        if (winType == MATHUTILS_WIN_BLACKMAN)
        {
            // Blackman window
            float a0 = 0.42;
            float a1 = 0.5;
            float a2 = 0.08;
            *pWinBuf = (uint32_t)((oneQFormat * (a0 - a1 * cos(phi * winIndx) + a2 * cos(2 * phi * winIndx))) + 0.5);
            if (*pWinBuf >= oneQFormat)
            {
                *pWinBuf = oneQFormat - 1;
            }
        }
        else if (winType == MATHUTILS_WIN_HANNING)
        {
            // Hanning window
            *pWinBuf = (uint32_t)((oneQFormat * 0.5 * (1 - cos(phi * winIndx))) + 0.5);
            if (*pWinBuf >= oneQFormat)
            {
                *pWinBuf = oneQFormat - 1;
            }
        }
        else if (winType == MATHUTILS_WIN_RECT)
        {
            // Rectangular window
            *pWinBuf = (uint32_t)(oneQFormat / 16);
        }
        else if (winType == MATHUTILS_WIN_KAISER_256)
        {
            /*
            Current Implementation of Kaiser window is only valid for 256 point FFT / 128 range bins.
            For different sized range bins, interpolate on the coefficients given.
            */
            if (winGenLen == 128)
            {
                *pWinBuf = MATHUTILS_KAISER_WINDOW[winIndx];
            }
            else
            {
                assert(0);
            }
        }
        pWinBuf++;
    }
}
