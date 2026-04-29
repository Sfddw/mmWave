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
 *  \file link_testcase_config.h
 *
 *  \brief This file defines the common configurations like driver config etc...
 */

#ifndef LINK_TESTCASE_CONFIG_H_
#define LINK_TESTCASE_CONFIG_H_

/* mmwave SDK include files */
#include "mmwavelink.h"

extern const rlChanCfg_t chCfg;

extern const rlAdcOutCfg_t adcOutCfgArgs;

extern const rlLowPowerModeCfg_t lowPowerModeCfg;

extern const rlDevHsiClk_t deviceHsiClk;

extern const rlProfileCfg_t  profileCfg[7U];

extern const rlChirpCfg_t  chirpCfg[2];

extern const rlDynChirpCfg_t dynChirpCfg[32];

extern const rlAdvDynPerChirpPhShftCfg_t dynChirpPhaseCfg[32];

extern const rlRxSatMonConf_t rxSatMonCfg;

extern rlFrameCfg_t  frameCfg;

extern const rlRfCalMonTimeUntConf_t calMonTimeUnitConf;

extern const rlRfCalMonFreqLimitConf_t freqLimit;

extern const rlRfInitCalConf_t rfInitCalib;

extern const rlRunTimeCalibConf_t runTimeCalib;

extern rlAdvFrameCfg_t advFrameCfg;

extern const rlBpmCommonCfg_t bpmCommonCfg;

extern const rlBpmChirpCfg_t bpmChirpCfg[3];

extern const rlContModeCfg_t contModeCfg;

extern const rlContModeEn_t contModeEn;

extern const rlDynPwrSave_t dynPwrSave;

extern const rlGpAdcCfg_t gpAdcCfg;

extern const rlRfLdoBypassCfg_t rfLdoBypassCfg;

extern const rlTempMonConf_t tempMonCfg;

extern const rlRxGainPhaseMonConf_t rxGainPhaseMonCfg;

extern const rlRxNoiseMonConf_t rxNoiseMonCfg;

extern const rlRxIfStageMonConf_t monRxIfStageCfg;

extern const rlTxnPowMonConf_t allTxPowMonCfg;

extern const rlTxnBallbreakMonConf_t allTxBallbreakMonCfg;

extern const rlTxGainPhaseMismatchMonConf_t txGainPhMisMatchMonCfg;

extern const rlAdvTxGainPhaseMismatchMonConf_t AdvtxGainPhMisMatchMonCfg;


extern const rlSynthFreqMonConf_t synthFreqMonCfg;

extern const rlSynthFreqMonConf_t synthFreqNonLiveMonCfg[2U];

extern const rlExtAnaSignalsMonConf_t extAnaSigMonCfg;

extern const rlTxnIntAnaSignalsMonConf_t allTxanaSigMonCfg;

extern const rlRxIntAnaSignalsMonConf_t rxIntAnaSigMonCfg;

extern const rlPmClkLoIntAnaSignalsMonConf_t pmClkLoIntAnaSigMonCfg;

extern const rlGpadcIntAnaSignalsMonConf_t gpadcIntAnaSigMonCfg;

extern const rlPllContrVoltMonConf_t pllConVoltMonCfg;

extern const rlDualClkCompMonConf_t dualClkCompMonCfg;

extern const rlRfProgFiltConf_t progFiltCfg;

extern const rlRfProgFiltCoeff_t progFiltCoef;

extern const rlSubFrameStartCfg_t subFrameTrigCfg;

extern const rlRfMiscConf_t miscCfg;

extern const rlRfPhaseShiftCfg_t phaseShiftCfg[2];

extern const rlDynPerChirpPhShftCfg_t dynPhaseShiftCfg[10];

extern const rlInterRxGainPhConf_t interRxGainPhCfg;

extern const rlTestSource_t testSourceCfg;

extern const rlTestSourceEnable_t testSourceEn;

extern const rlRxGainTempLutReadReq_t rxGainTempLutReadCfg;

extern const rlTxGainTempLutReadReq_t txGainTempLutReadCfg;

extern const rlAdvTxGainTempLutReadReq_t txGainTempLutReadCfg0;

extern const rlAdvTxGainTempLutReadReq_t txGainTempLutReadCfg1;

extern const rlAdvTxGainTempLutReadReq_t txGainTempLutReadCfg2;

extern const rlAdvTxGainTempLutReadReq_t txGainTempLutReadCfg3;

#endif 
