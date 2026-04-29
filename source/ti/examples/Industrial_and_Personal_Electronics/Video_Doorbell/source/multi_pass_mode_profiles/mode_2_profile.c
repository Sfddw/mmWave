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

#ifndef MODE_2_PROFILE_H_
#define MODE_2_PROFILE_H_

#ifdef MULTI_PASS_MODE

#include "profile_switch.h"

volatile char *mode_2_cmdstring[MAX_MODE_2_CMD] = {
    "channelCfg 3 3 0 \r\n",
#ifdef AOP_DEVICE // AOP device uses TDM not BPM
    "chirpComnCfg 50 0 1 64 1 42 1\r\n",
#else
    "chirpComnCfg 50 0 1 64 4 42 1\r\n",
#endif
    "chirpTimingCfg 6 16 0 8 62.8 \r\n",
    "frameCfg 2 0 300 4 200 0 \r\n",
#ifdef AOP_DEVICE // Different ant geometry and phase bias for AOP vs BOOST
    "antGeometryCfg 1 1 1 0 0 1 1 3 1 2 0 3 2.5 2.5 \r\n",
    "compRangeBiasAndRxChanPhase 0.00 1.00 0.00 1.00 0.00 1.00 0.00 1.00 0.00 1.00 0.00 1.00 0.00 \r\n",
#else
    "antGeometryCfg 0 0 1 1 0 2 0 1 1 2 0 3 2.418 2.418 \r\n",
    "compRangeBiasAndRxChanPhase 0.00 1.00 0.00 -1.00 0.00 1.00 0.00 -1.00 0.00 1.00 0.00 -1.00 0.00 \r\n",
#endif

#ifdef POWER_MEASUREMENT_CFG
    "guiMonitor 0 0 0 0 0 1 0 0 0 0 0 \r\n",
    "powerMeasurementInterval 30 \r\n",
    "cfarCfg 2 8 4 3 0 70.0 0 0.9 0 1 1 1 \r\n",
#else
    "guiMonitor 2 0 0 0 0 1 1 0 0 0 0 \r\n",
    "cfarCfg 2 8 4 3 0 9 0 0.9 0 1 1 1 \r\n",
#endif
    "sigProcChainCfg 32 2 1 0 2 1 0 100 \r\n",
    "aoaFovCfg -70 70 -40 40 \r\n",
    "rangeSelCfg 0.5 15 \r\n", // line 10
    "clutterRemoval 1 \r\n", // Difference frames disabled
    "adcDataSource 0 adcData_1_000.bin \r\n",
    "adcLogging 0 \r\n",
#ifdef _DEBUG_
    "lowPowerCfg 2 \r\n",
#else
    "lowPowerCfg 1 \r\n",
#endif
    "factoryCalibCfg 1 0 40 0 0x1ff000 \r\n",
    "mpdBoundaryArc 1  1 4 -75 -45 0 3 12 2 \r\n",
    "mpdBoundaryArc 2  1 4 -46 -15 0 3 12 2 \r\n",
    "mpdBoundaryArc 3  1 4 -16  15 0 3 13 3 \r\n",
    "mpdBoundaryArc 4  1 4  16  45 0 3 12 2 \r\n",
    "mpdBoundaryArc 5  1 4  46  75 0 3 12 2 \r\n",

    "mpdBoundaryArc 6  4 8 -75 -45 0 3 \r\n",
    "mpdBoundaryArc 7  4 8 -46 -15 0 3 \r\n",
    "mpdBoundaryArc 8  4 8 -16  15 0 3 12 3 \r\n",
    "mpdBoundaryArc 9  4 8  16  45 0 3 \r\n",
    "mpdBoundaryArc 10 4 8  46  75 0 3 \r\n",

    "mpdBoundaryArc 11  8 12 -75 -45 0 3 \r\n",
    "mpdBoundaryArc 12  8 12 -46 -15 0 3 \r\n",
    "mpdBoundaryArc 13  8 12 -16  15 0 3 10 2 \r\n",
    "mpdBoundaryArc 14  8 12  16  45 0 3 \r\n",
    "mpdBoundaryArc 15  8 12  46  75 0 3 \r\n",

    "mpdBoundaryArc 16  12 16 -75 -45 0 3 \r\n",
    "mpdBoundaryArc 17  12 16 -46 -15 0 3 \r\n",
    "mpdBoundaryArc 18  12 16 -16  15 0 3 \r\n",
    "mpdBoundaryArc 19  12 16  16  45 0 3 \r\n",
    "mpdBoundaryArc 20  12 16  46  75 0 3 \r\n",

    "sensorPosition 0 0 1.44 0 0 \r\n",
    "majorStateCfg 30 2 9 20 8 20 4 15 \r\n",
    "clusterCfg 0 1 2 \r\n",
    "rangeSNRCompensation 1 7 9 4.5 7 -30 30 -60 60 3 \r\n",
    "singlePointDetectionOnFoVEdge 5 12 11 45 \r\n",
    "profileSwitchCfg 1 0 0 30 20 \r\n",
#ifdef STAY_IN_SECOND_PASS_MODE
    "sensorStart 0 0 0 0 \r\n"
#endif

};

#endif /* MULTI_PASS_MODE  */
#endif /* MODE_2_PROFILE_H_ */
