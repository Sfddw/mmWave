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

/**
 *  @file   unwrap.c
 *  @brief  implement phase unwrap function
 *
 */

#include "unwrap.h"

float unwrap(float phase, float phasePrev)
{
    // uint16_t modFactor;
    float modFactorF;
    float diffPhase;
    float diffPhaseMod;
    float diffPhaseCorrection;
    float phaseOut;

    // incremental phase variation
    // MATLAB: dp = diff(p, 1, 1);
    diffPhase = phase - phasePrev;

    // equivalent phase variation in [-pi, pi]
    // MATLAB: dps = mod(dp+pi,2*pi) - pi;
    // modFactor = (uint16_t) divsp_i(diffPhase + M_PI, 2*M_PI);
    // modFactorF = (float) modFactor;
    if (diffPhase > M_PI)
        modFactorF = 1;
    else if (diffPhase < -M_PI)
        modFactorF = -1;
    else
        modFactorF = 0;

    diffPhaseMod = diffPhase - modFactorF * 2 * M_PI;

    // preserve variation sign for +pi vs. -pi
    // MATLAB: dps(dps==pi & dp>0,:) = pi;
    if ((diffPhaseMod == -M_PI) && (diffPhase > 0))
        diffPhaseMod = M_PI;

    // incremental phase correction
    // MATLAB: dp_corr = dps - dp;
    diffPhaseCorrection = diffPhaseMod - diffPhase;

    // Ignore correction when incremental variation is smaller than cutoff
    // MATLAB: dp_corr(abs(dp)<cutoff,:) = 0;
    if (((diffPhaseCorrection < M_PI) && (diffPhaseCorrection > 0)) ||
        ((diffPhaseCorrection > -M_PI) && (diffPhaseCorrection < 0)))
        diffPhaseCorrection = 0;

    // Find cumulative sum of deltas
    // MATLAB: cumsum = cumsum(dp_corr, 1);

    // Integrate corrections and add to P to produce smoothed phase values
    // MATLAB: p(2:m,:) = p(2:m,:) + cumsum(dp_corr,1);
    phaseOut = phase + diffPhaseCorrection;
    return phaseOut;
}
