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

#ifndef DIAG_MON_CONFIG_H
#define DIAG_MON_CONFIG_H

/* MMWAVE library Include Files */
#include <ti/control/mmwave/mmwave.h>
#include <ti/common/sys_common.h>
#include <ti/datapath/dpc/objectdetection/objdethwa/objectdetection.h>

#ifdef __cplusplus
extern "C"
{
#endif

#define CRC_TYPE_16BIT 0
#define CRC_TYPE_32BIT 1
#define CRC_TYPE_64BIT 2


/* Change these configuration as required */
#if defined(SOC_XWR18XX)
#define MMW_FREQUENCY_LIMIT_LOW  77U
#define MMW_FREQUENCY_LIMIT_HIGH 81U

#elif defined(SOC_XWR68XX)
#define MMW_FREQUENCY_LIMIT_LOW  60U
#define MMW_FREQUENCY_LIMIT_HIGH 64U
#endif

/* Set the CRC Type for mmWaveLink communication with RadarSS */
#define MMWAVELINK_CRC_TYPE CRC_TYPE_32BIT

/* Monitoring Related configurations */
#define MMW_CALIB_MON_TIME_UNIT 1U

/* disable frame start async-event */
#define MMW_FRAME_START_ASYNC_EVENT_DISABLE 1U
/* disable frame Stop async-event */
#define MMW_FRAME_STOP_ASYNC_EVENT_DISABLE 1U


    /**
     * @brief
     *  Millimeter Wave Demo Gui Monitor Selection
     *
     * @details
     *  The structure contains the selection for what information is placed to
     *  the output packet, and sent out to GUI. Unless otherwise specified,
     *  if the flag is set to 1, information
     *  is sent out. If the flag is set to 0, information is not sent out.
     *
     */
    typedef struct MmwDemo_GuiMonSel_t
    {
        /*! @brief   if 1: Send list of detected objects (see @ref DPIF_PointCloudCartesian) and
         *                 side info (@ref DPIF_PointCloudSideInfo).\n
         *           if 2: Send list of detected objects only (no side info)\n
         *           if 0: Don't send anything */
        uint8_t detectedObjects;

        /*! @brief   Send log magnitude range array  */
        uint8_t logMagRange;

        /*! @brief   Send noise floor profile */
        uint8_t noiseProfile;

        /*! @brief   Send complex range bins at zero doppler, all antenna symbols for range-azimuth heat map */
        uint8_t rangeAzimuthHeatMap;

        /*! @brief   Send complex range bins at zero doppler, (all antenna symbols), for range-azimuth heat map */
        uint8_t rangeDopplerHeatMap;

        /*! @brief   Send stats */
        uint8_t statsInfo;
    } MmwDemo_GuiMonSel;

    /**
     * @brief
     *  Millimeter Wave Demo Data Path Information.
     *
     * @details
     *  The structure is used to hold all the relevant information for
     *  the data path.
     */
    typedef struct MmwDemo_platformCfg_t
    {
        /*! @brief   GPIO index for sensor status */
        uint32_t SensorStatusGPIO;

        /*! @brief   CPU Clock Frequency. */
        uint32_t sysClockFrequency;

        /*! @brief   UART Command Baud Rate. */
        uint32_t commandBaudRate;
    } MmwDemo_platformCfg;

    /**
     * @brief
     *  Millimeter Wave Demo configuration
     *
     * @details
     *  The structure is used to hold all the relevant configuration
     *  which is used to execute the Millimeter Wave Demo.
     */
    typedef struct MmwDemo_Cfg_t
    {
        /*! @brief   Platform specific configuration. */
        MmwDemo_platformCfg platformCfg;

        /*! @brief   Datapath output loggerSetting
                     0 (default): MSS UART logger
                     1: DSS UART logger
         */
        uint8_t dataLogger;
    } MmwDemo_Cfg;


    extern rlRfLdoBypassCfg_t              gRfLdoBypassCfg;
    extern rlChanCfg_t                     gRfChannelCfg;
    extern rlAdcOutCfg_t                   gAdcOutCfg;
    extern rlLowPowerModeCfg_t             gLowPowerModeCfg;
    extern rlProfileCfg_t                  gProfileCfg;
    extern rlChirpCfg_t                    gChirpCfg;
    extern rlFrameCfg_t                    gFrameCfg;
    extern rlRfCalMonTimeUntConf_t         gCalMonTimeUnitConf;
    extern rlRunTimeCalibConf_t            gRunTimeCalibCfg;
    extern rlMonAnaEnables_t               gRfAnaMonitorEn;
    extern rlTempMonConf_t                 gTempMonCfg;
    extern rlRxGainPhaseMonConf_t          gRxGainPhaseMonCfg;
    extern rlRxNoiseMonConf_t              gRxNoiseMonCfg;
    extern rlRxIfStageMonConf_t            gRxIfStageMonCfg;
    extern rlTxPowMonConf_t                gTx0PowMonCfg;
    extern rlTxPowMonConf_t                gTx1PowMonCfg;
    extern rlTxPowMonConf_t                gTx2PowMonCfg;
    extern rlTxBallbreakMonConf_t          gTx0BallBreakMonCfg;
    extern rlTxBallbreakMonConf_t          gTx1BallBreakMonCfg;
    extern rlTxBallbreakMonConf_t          gTx2BallBreakMonCfg;
    extern rlTxGainPhaseMismatchMonConf_t  gTxGainPhseMonCfg;
    extern rlSynthFreqMonConf_t            gSynthFreqMonCfg;
    extern rlExtAnaSignalsMonConf_t        gExtAnaSigMonCfg;
    extern rlTxIntAnaSignalsMonConf_t      gTx0IntAnaSigMonCfg;
    extern rlTxIntAnaSignalsMonConf_t      gTx1IntAnaSigMonCfg;
    extern rlTxIntAnaSignalsMonConf_t      gTx2IntAnaSigMonCfg;
    extern rlRxIntAnaSignalsMonConf_t      gRxIntAnaSigMonCfg;
    extern rlPmClkLoIntAnaSignalsMonConf_t gPmClkLoIntAnaSigMonCfg;
    extern rlGpadcIntAnaSignalsMonConf_t   gGpadcIntAnaSigMonCfg;
    extern rlPllContrVoltMonConf_t         gPllConVoltMonCfg;
    extern rlDualClkCompMonConf_t          gDualClkCompMonCfg;
    extern rlRxSatMonConf_t                gRxIfSatMonCfg;
    extern rlSigImgMonConf_t               gSigImgMonCfg;
    extern rlRxMixInPwrMonConf_t           gRxMixInpwrMonCfg;
    extern rlMonDigEnables_t               gDigMonitorEn;
    extern rlDigMonPeriodicConf_t          gDigMonitorPeriod;


#ifdef __cplusplus
}
#endif

#endif /* DIAG_MON_CONFIG_H */
