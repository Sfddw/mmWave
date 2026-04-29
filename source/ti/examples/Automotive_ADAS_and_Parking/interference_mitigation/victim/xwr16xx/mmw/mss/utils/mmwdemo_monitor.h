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

#ifndef MMWAVEDEMO_MONITOR_H
#define MMWAVEDEMO_MONITOR_H

/* mmWave SDK Include Files: */
#include <ti/control/mmwavelink/mmwavelink.h>


#ifdef __cplusplus
extern "C"
{
#endif


    /***********************************************************************************************
     * Analog Monitor Defines
     ***********************************************************************************************/

    /**
     * @brief
     *  Millimeter Wave Demo analog monitor configuration
     *
     * @details
     *  The structure contains the flags that select analog monitors
     *  to be enabled.
     */
    typedef struct MmwDemo_AnaMonitorCfg_t
    {
        /*! @brief   Setting for Rx Saturation monitor */
        uint8_t rxSatMonEn;

        /*! @brief   Setting for signal & image band monitor  */
        uint8_t sigImgMonEn;
    } MmwDemo_AnaMonitorCfg;

    /**
     * @brief
     *  Mmwave link analog monitor definition
     *
     * @details
     *  Enumeration describes the mmwave supported analog monitors.
     */
    typedef enum mmwDemo_AnaMonitor_e
    {
        MMWDEMO_ANALOG_MONITOR_TEMPERATURE = 0U,
        MMWDEMO_ANALOG_MONITOR_RX_GAIN_PHASE,
        MMWDEMO_ANALOG_MONITOR_RX_NOISE_FIGURE,
        MMWDEMO_ANALOG_MONITOR_IFSTAGE,
        MMWDEMO_ANALOG_MONITOR_TX0_POWER,
        MMWDEMO_ANALOG_MONITOR_TX1_POWER,
        MMWDEMO_ANALOG_MONITOR_TX2_POWER,
        MMWDEMO_ANALOG_MONITOR_TX0_BALLBREAK,
        MMWDEMO_ANALOG_MONITOR_TX1_BALLBREAK,
        MMWDEMO_ANALOG_MONITOR_TX2_BALLBREAK,
        MMWDEMO_ANALOG_MONITOR_TX_GAIN_PHASE_MISMATCH,
        MMWDEMO_ANALOG_MONITOR_TX0_BPM,
        MMWDEMO_ANALOG_MONITOR_TX1_BPM,
        MMWDEMO_ANALOG_MONITOR_TX2_BPM,
        MMWDEMO_ANALOG_MONITOR_SYNTH_FREQ,
        MMWDEMO_ANALOG_MONITOR_EXT_ANALOG_SIGNALS,
        MMWDEMO_ANALOG_MONITOR_INTERNAL_TX0_SIGNALS,
        MMWDEMO_ANALOG_MONITOR_INTERNAL_TX1_SIGNALS,
        MMWDEMO_ANALOG_MONITOR_INTERNAL_TX2_SIGNALS,
        MMWDEMO_ANALOG_MONITOR_INTERNAL_RX_SIGNALS,
        MMWDEMO_ANALOG_MONITOR_INTERNAL_PMCLKLO_SIGNALS,
        MMWDEMO_ANALOG_MONITOR_INTERNAL_GPADC_SIGNALS,
        MMWDEMO_ANALOG_MONITOR_PLL_CONTROL_VOLTAGE,
        MMWDEMO_ANALOG_MONITOR_DCC_CLOCK_FREQ,
        MMWDEMO_ANALOG_MONITOR_RX_SATURATION_DETECTOR,
        MMWDEMO_ANALOG_MONITOR_RX_SIG_IMG_BAND,
        MMWDEMO_ANALOG_MONITOR_RX_MIXER_INPUT_POWER,
        MMWDEMO_ANALOG_MONITOR_MAX
    } mmwDemo_AnaMonitor;

    /***********************************************************************************************
     * Monitor API: Available in FULL configuration mode
     ***********************************************************************************************/
    extern int32_t mmwDemo_cfgAnalogMonitor(MmwDemo_AnaMonitorCfg *ptrAnaMonCfg);
    extern int32_t mmwDemo_cfgRxSigImgMonitor(rlSigImgMonConf_t *ptrSigImgMonCfg);
    extern int32_t mmwDemo_cfgRxSaturationMonitor(rlRxSatMonConf_t *ptrRxSatMonCfg);

#ifdef __cplusplus
}
#endif

#endif /* MMWAVEDEMO_MONITOR_H */
