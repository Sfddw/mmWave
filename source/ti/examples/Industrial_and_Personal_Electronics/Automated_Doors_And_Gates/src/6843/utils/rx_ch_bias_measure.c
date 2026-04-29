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

#include <utils/rx_ch_bias_measure.h>
#include <ti/utils/mathutils/mathutils.h>
#include <math.h>
#ifdef SUBSYS_DSS
/* Suppress the mathlib.h warnings
 *  #48-D: incompatible redefinition of macro "TRUE"
 *  #48-D: incompatible redefinition of macro "FALSE"
 */
#pragma diag_push
#pragma diag_suppress 48
#include <ti/mathlib/mathlib.h>
#pragma diag_pop
#endif

void MmwDemo_quadFit(float *x, float *y, float *xv, float *yv)
{
    float a, b, c, denom;
    float x0 = x[0];
    float x1 = x[1];
    float x2 = x[2];
    float y0 = y[0];
    float y1 = y[1];
    float y2 = y[2];


    denom = (x0 - x1) * (x0 - x2) * (x1 - x2);
    a     = (x2 * (y1 - y0) + x1 * (y0 - y2) + x0 * (y2 - y1)) / denom;
    b     = (x2 * x2 * (y0 - y1) + x1 * x1 * (y2 - y0) + x0 * x0 * (y1 - y2)) / denom;
    c     = (x1 * x2 * (x1 - x2) * y0 + x2 * x0 * (x2 - x0) * y1 + x0 * x1 * (x0 - x1) * y2) / denom;

    *xv = -b / (2 * a);
    *yv = c - b * b / (4 * a);
}

void MmwDemo_rangeBiasRxChPhaseMeasure(

    float                           targetDistance,
    float                           rangeResolution,
    float                           searchWinSize,
    uint16_t                       *detMatrix,
    uint16_t                        numDopplerBins,
    uint32_t                        numVirtualAntennas,
    uint32_t                        numColInSymbolMatrix,
    uint32_t                       *symbolMatrix,
    uint32_t                        numRxAnt,
    uint32_t                        numTxAnt,
    uint32_t                       *txOrder,
    MmwDemo_compRxChannelBiasCfg_t *compRxChanCfg)
{
    cmplx16ImRe_t  rxSym[SYS_COMMON_NUM_TX_ANTENNAS * SYS_COMMON_NUM_RX_CHANNEL];
    cmplx16ImRe_t *tempPtr;
    float          sumSqr;
    uint32_t      *rxSymPtr = (uint32_t *)rxSym;
    float          xMagSq[SYS_COMMON_NUM_TX_ANTENNAS * SYS_COMMON_NUM_RX_CHANNEL];
    int32_t        iMax;
    float          xMagSqMin;
    float          scal;
    float          truePosition      = targetDistance / rangeResolution;
    int32_t        truePositionIndex = (int32_t)(truePosition + 0.5);
    float          y[3];
    float          x[3];
    int32_t        halfWinSize = (int32_t)(0.5 * searchWinSize / rangeResolution + 0.5);
    float          estPeakPos;
    float          estPeakVal;
    int32_t        i, j, ind;
    int32_t        txIdx, rxIdx;

    /**** Range calibration ****/
    iMax            = truePositionIndex;
    uint16_t maxVal = 0;
    for (i = truePositionIndex - halfWinSize; i <= truePositionIndex + halfWinSize; i++)
    {
        if (detMatrix[i * numDopplerBins] > maxVal)
        {
            maxVal = detMatrix[i * numDopplerBins];
            iMax   = i;
        }
    }

    /* Fine estimate of the peak position using quadratic fit */
    ind = 0;
    for (i = iMax - 1; i <= iMax + 1; i++)
    {
        for (j = 0, sumSqr = 0.0; j < numVirtualAntennas; j++)
        {
            tempPtr = (cmplx16ImRe_t *)&symbolMatrix[i * numColInSymbolMatrix + j];
            sumSqr += (float)tempPtr->real * (float)tempPtr->real +
                (float)tempPtr->imag * (float)tempPtr->imag;
        }
#ifdef SUBSYS_DSS
        /* Although we can use rts's sqrt here because MIPS is not a concern,
         * because we already use sqrtsp in application code, adding sqrt will
         * increase code size because of linking of that function from rts lib.
         */
        y[ind] = sqrtsp(sumSqr);
#else
        y[ind] = sqrt(sumSqr);
#endif
        x[ind] = (float)i;
        ind++;
    }
    MmwDemo_quadFit(x, y, &estPeakPos, &estPeakVal);
    compRxChanCfg->rangeBias = (estPeakPos - truePosition) * rangeResolution;

    /*** Calculate Rx channel phase/gain compensation coefficients ***/
    for (i = 0; i < numVirtualAntennas; i++)
    {
        rxSymPtr[i] = symbolMatrix[iMax * numColInSymbolMatrix + i];
        xMagSq[i]   = (float)rxSym[i].real * (float)rxSym[i].real +
            (float)rxSym[i].imag * (float)rxSym[i].imag;
    }

    xMagSqMin = xMagSq[0];
    for (i = 1; i < numVirtualAntennas; i++)
    {
        if (xMagSq[i] < xMagSqMin)
        {
            xMagSqMin = xMagSq[i];
        }
    }

    i = 0;
    for (txIdx = 0; txIdx < numTxAnt; txIdx++)
    {
        for (rxIdx = 0; rxIdx < numRxAnt; rxIdx++)
        {
            int32_t temp;
            scal = 32768. / xMagSq[i] * sqrt(xMagSqMin);

            temp = (int32_t)MATHUTILS_ROUND_FLOAT(scal * rxSym[i].real);
            MATHUTILS_SATURATE16(temp);
            compRxChanCfg->rxChPhaseComp[txOrder[txIdx] * numRxAnt + rxIdx].real = (int16_t)(temp);

            temp = (int32_t)MATHUTILS_ROUND_FLOAT(-scal * rxSym[i].imag);
            MATHUTILS_SATURATE16(temp);
            compRxChanCfg->rxChPhaseComp[txOrder[txIdx] * numRxAnt + rxIdx].imag = (int16_t)(temp);
            i++;
        }
    }
}
