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

/**************************************************************************
 *************************** Include Files ********************************
 **************************************************************************/

#ifndef LINKTEST_H
#define LINKTEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

#define RESULT_FAIL   -1
#define RESULT_PASS    0

/**
 * @brief   Status flag to indicate the configured state
 */
#define MMWAVE_STATUS_CONFIGURED                    2U


/**
 * @brief   Status flag to indicate the started state
 */
#define MMWAVE_STATUS_STARTED                       8U

/**
 * @brief   Link Status flag used to indicate that the RF was initialized successfully
 */
#define MMWAVE_RF_INITIALIZED                       1U

/**
 * @brief   Link Status flag used to indicate that the RF initialization failed.
 */
#define MMWAVE_RF_INIT_FAILED                       2U

/**
 * @brief   Link Status flag used to indicate that the RF Calibration completed
 */
#define MMWAVE_RF_CALIBRATION_DONE                  4U

/**
 * @brief   Link Status flag used to indicate that the Calibration failed
 */
#define MMWAVE_RF_CALIBRATION_FAILED                8U

/**
 * @brief   Link Status flag used to indicate that the ESM fault was detected
 */
#define MMWAVE_RF_ESM_FAULT                         16U

/**
 * @brief   Link Status flag used to indicate that the CPU fault was detected
 */
#define MMWAVE_RF_CPU_FAULT                         32U

/**
 * @brief   Link Status flag used to indicate that the Analog fault was detected
 */
#define MMWAVE_RF_ANALOG_FAULT                      64U

/**
 * @brief   Link Status flag used to indicate that the mmwavelink detected protocol 
 *          error in async report
 */
#define MMWAVE_LINK_ASYNC_EVENT_MISMATCH_ERROR      128U

/**
 * @brief   Link Status flag used to indicate that the mmwavelink detected internal 
 *          error in async report
 */
#define MMWAVE_LINK_ASYNC_EVENT_INTERNAL_ERROR      256U

/**
 * @brief   Front End MSS Status flag used to indicate that MSS power up is done
 */
#define MMWAVE_FRONT_END_MSS_POWER_UP_DONE     1U
/**
 * @brief   Front End MSS Status flag used to indicate CPU fault
 */
#define MMWAVE_FRONT_END_MSS_CPU_FAULT         2U

/**
 * @brief   Front End MSS Status flag used to indicate RF power up done
 */
#define MMWAVE_FRONT_END_MSS_RF_POWER_UP_DONE  4U

/**
 * @brief   Front End MSS Status flag used to indicate ESM fault
 */
#define MMWAVE_FRONT_END_MSS_ESM_FAULT         8U

/**
 * @brief   Front End MSS Status flag used to indicate boot error
 */
#define MMWAVE_FRONT_END_MSS_BOOT_ERROR        16U

/**
 * @brief   Status flag to indicate the synchronization state
 */
#define MMWAVE_STATUS_SYNCHRONIZED                  4U


extern int32_t MmwaveLink_initLink (rlUInt8_t deviceType, rlUInt8_t platform);
extern int32_t MmwaveLink_getRfBootupStatus (void);
extern int32_t MmwaveLink_getVersion (void);
extern int32_t MmwaveLink_setChannelConfig (bool useInputRxConfig, rlUInt16_t rxChannelEn);
extern int32_t MmwaveLink_setAdcOutConfig (void);
extern int32_t MMwaveLink_AdcBufConfigCQ(void);
extern int32_t MmwaveLink_setLowPowerModeConfig (void);
extern int32_t MmwaveLink_setHsiClk (void);
extern int32_t MmwaveLink_rfCalibration (void);
extern int32_t MmwaveLink_setProfileConfig (void);
extern int32_t MmwaveLink_getProfileConfig (void);
extern int32_t MmwaveLink_setChirpConfig (void);
extern int32_t MmwaveLink_setMultiChirpConfig (void);
extern int32_t MmwaveLink_setFrameConfig (bool useInputNumFrames, rlUInt16_t numFrames);
extern int32_t MmwaveLink_getFrameConfig (void);
extern int32_t MmwaveLink_sensorStart (void);
extern int32_t MmwaveLink_sensorStop (void);
extern int32_t MmwaveLink_rlCalibDataStore(void);
extern int32_t MmwaveLink_rlSetLoopBackBurstCfg(uint8_t loopBackType);
extern int32_t MmwaveLink_rlSetAdvChirpCfg(void);
extern int32_t MmwaveLink_rlSetDynChirpCfg(void);
extern int32_t MmwaveLink_getDynChirpConfig (void);
extern int32_t MmwaveLink_rlSetDynPerChirpPhShifterCfg(void);
extern int32_t MmwaveLink_setAdvFrameConfig (void);
extern int32_t MmwaveLink_getAdvFrameConfig (void);
extern int32_t MmwaveLink_setBpmCommonConfig (void);
extern int32_t MmwaveLink_setBpmChirpConfig (void);
extern int32_t MmwaveLink_setContModeConfig (void);
extern int32_t MmwaveLink_enableContMode (uint8_t bEnable);
extern int32_t MmwaveLink_rfDynamicPowerSave (void);
extern int32_t MmwaveLink_setRfDevCfg (rlUInt32_t dirData);
extern int32_t MmwaveLink_setGpAdcConfig (void);
extern int32_t MmwaveLink_rfSetLdoBypassConfig (void);
extern int32_t MmwaveLink_progFilterConfig(void);
extern int32_t MmwaveLink_rlSetDynChirpEn(void);
extern int32_t mmwaveLink_triggerSubframe (void);
extern int32_t mmwaveLink_miscConfig(void);
extern int32_t mmwaveLink_perChirpPhaseShifterConfig(void);
extern int32_t mmwaveLink_interRxGainConfig(void);
extern int32_t mmwaveLink_getTemperatureReport(void);
extern int32_t mmwaveLink_testSourceConfig(void);
extern int32_t mmwaveLink_getDieIdStaus(void);
extern int32_t mmwaveLink_RxGainTempLutConfig(void);
extern int32_t mmwaveLink_RxGainTempLutRead(void);
extern int32_t mmwaveLink_TxGainTempLutConfig(void);
extern int32_t mmwaveLink_TxGainTempLutRead(void);
extern int32_t mmwaveLink_calibDataStore(void);
extern int32_t mmwaveLink_calibDataRestore(void);
extern int32_t mmwaveLink_phShiftCalibDataStore(void);
extern int32_t mmwaveLink_phShiftCalibDataRestore(void);
extern int32_t mmwaveLink_getRealChDfeRxStatisticsReport(void);
extern int8_t MmwaveLink_VerifyCQData(uint8_t coreType);
extern int8_t MmwaveLink_VerifyCPData(uint8_t coreType);
extern int32_t MmwaveLink_CQedmaSetup(void);
extern void MmwaveLink_triggerEdmaTransfer();
extern int32_t mmwaveLink_configLinkCrc(rlCrcType_t    crcType);
extern int32_t mmwaveLink_configAckTimeout(rlUInt32_t ackTimeout);
extern int32_t MmwaveLink_adcBufConfig(void);
extern void PRINT_LOG(const char* format, ...);

#ifdef __cplusplus
}
#endif

#endif
