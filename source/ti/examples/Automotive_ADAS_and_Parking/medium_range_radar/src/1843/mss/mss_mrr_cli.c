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

#define MRR_chanBias

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>

/* BIOS/XDC Include Files. */
#include <xdc/runtime/System.h>
#include <ti/sysbios/BIOS.h>
#include <ti/sysbios/knl/Task.h>
#include <ti/sysbios/knl/Event.h>
#include <ti/sysbios/knl/Semaphore.h>
#include <ti/sysbios/knl/Clock.h>
#include <ti/sysbios/heaps/HeapBuf.h>
#include <ti/sysbios/heaps/HeapMem.h>
#include <ti/sysbios/knl/Event.h>

/* mmWave SDK Include Files: */
#include <ti/common/sys_common.h>
#include <ti/drivers/uart/UART.h>
#include <ti/drivers/osal/DebugP.h>
#include <ti/control/mmwavelink/mmwavelink.h>
#include <ti/utils/cli/cli.h>

/* Application Include Files: */
#include "mss_mrr.h"
#include "../common/mrr_config_consts.h"
#ifdef MRR_chanBias
#include "../common/mrr_config.h"
#include "../common/mmw_messages.h"
#endif

/**************************************************************************
 *************************** Local Functions ******************************
 **************************************************************************/
static int32_t MRR_MSS_CLISensorStart(int32_t argc, char *argv[]);
static int32_t MRR_MSS_CLISensorStop(int32_t argc, char *argv[]);
static int32_t MRR_MSS_CLIBasicCfg(int32_t argc, char *argv[]);
static int32_t MRR_MSS_CLIAdvancedFrameCfg(int32_t argc, char *argv[]);

#ifdef MRR_chanBias
#define MMWDEMO_SATURATE_HIGH(x) ((x) > 32767 ? (x) = 32767 : (x))
#define MMWDEMO_SATURATE_LOW(x)  ((x) < -32768 ? (x) = -32768 : (x))
static int32_t MmwDemo_CLICompRangeBiasAndRxChanPhaseCfg(int32_t argc, char *argv[]);
static int32_t MmwDemo_CLIMeasureRangeBiasAndRxChanPhaseCfg(int32_t argc, char *argv[]);

/**************************************************************************
 *************************** extern definitions ******************************
 **************************************************************************/

extern Mrr_MSS_MCB gMrrMSSMCB;
extern int32_t     MmwDemo_mboxWrite(MmwDemo_message *message);

/**************************************************************************
 ****************************** CLI Functions *****************************
 **************************************************************************/
/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for compensation of range bias and channel phase offsets
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t MmwDemo_CLICompRangeBiasAndRxChanPhaseCfg(int32_t argc, char *argv[])
{
    MmwDemo_compRxChannelBiasCfg_t cfg;
    MmwDemo_message                message;
    int32_t                        Re, Im;
    int32_t                        argInd;
    int32_t                        i;

    /* Sanity Check: Minimum argument check */
    if (argc != (1 + 1 + SYS_COMMON_NUM_TX_ANTENNAS * SYS_COMMON_NUM_RX_CHANNEL * 2))
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Initialize configuration: */
    memset((void *)&cfg, 0, sizeof(MmwDemo_compRxChannelBiasCfg_t));

    /* Populate configuration: */
    cfg.rangeBias = (float)atof(argv[1]);

    argInd = 2;
    for (i = 0; i < SYS_COMMON_NUM_TX_ANTENNAS * SYS_COMMON_NUM_RX_CHANNEL; i++)
    {
        Re                        = (int32_t)(atof(argv[argInd++]) * 32768.);
        Re                        = MMWDEMO_SATURATE_HIGH(Re);
        Re                        = MMWDEMO_SATURATE_LOW(Re);
        cfg.rxChPhaseComp[i].real = (int16_t)Re;

        Im                        = (int32_t)(atof(argv[argInd++]) * 32768.);
        Im                        = MMWDEMO_SATURATE_HIGH(Im);
        Im                        = MMWDEMO_SATURATE_LOW(Im);
        cfg.rxChPhaseComp[i].imag = (int16_t)Im;
    }
    /* Save Configuration to use later */
    memcpy((void *)&gMrrMSSMCB.cliCommonCfg.compRxChanCfg, &cfg, sizeof(MmwDemo_compRxChannelBiasCfg_t));

    /* Send configuration to DSS */
    memset((void *)&message, 0, sizeof(MmwDemo_message));
    message.type = MMWDEMO_MSS2DSS_COMP_RANGE_BIAS_AND_RX_CHAN_PHASE;
    memcpy((void *)&message.body.compRxChanCfg, (void *)&cfg, sizeof(MmwDemo_compRxChannelBiasCfg_t));

    if (MmwDemo_mboxWrite(&message) == 0)
        return 0;
    else
        return -1;
}
/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for measurement configuration of range bias
 *      and channel phase offsets
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t MmwDemo_CLIMeasureRangeBiasAndRxChanPhaseCfg(int32_t argc, char *argv[])
{
    MmwDemo_measureRxChannelBiasCfg_t cfg;
    MmwDemo_message                   message;

    /* Sanity Check: Minimum argument check */
    if (argc != 4)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Initialize configuration: */
    memset((void *)&cfg, 0, sizeof(MmwDemo_measureRxChannelBiasCfg_t));

    /* Populate configuration: */
    cfg.enabled        = (uint8_t)atoi(argv[1]);
    cfg.targetDistance = (float)atof(argv[2]);
    cfg.searchWinSize  = (float)atof(argv[3]);

    /* Save Configuration to use later */
    memcpy((void *)&gMrrMSSMCB.cliCommonCfg.measureRxChanCfg, &cfg, sizeof(MmwDemo_measureRxChannelBiasCfg_t));

    /* Send configuration to DSS */
    memset((void *)&message, 0, sizeof(MmwDemo_message));
    message.type = MMWDEMO_MSS2DSS_MEASURE_RANGE_BIAS_AND_RX_CHAN_PHASE;
    memcpy((void *)&message.body.measureRxChanCfg, (void *)&cfg, sizeof(MmwDemo_measureRxChannelBiasCfg_t));

    System_printf("Debug: Range Measurement. \n");

    if (MmwDemo_mboxWrite(&message) == 0)
        return 0;
    else
        return -1;
}
#endif

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for starting the sensor
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t MRR_MSS_CLISensorStart(int32_t argc, char *argv[])
{
    MMWave_CalibrationCfg calibrationCfg;
    int32_t               errCode;

    if (gMrrMSSMCB.runningStatus == true)
    {
        /* Already running. */
        return 0;
    }
    /* The sensor can only be started; if the link has been configured */
    if (gMrrMSSMCB.cfgStatus == true)
    {
        /* Initialize the calibration configuration: */
        memset((void *)&calibrationCfg, 0, sizeof(MMWave_CalibrationCfg));

        /* Populate the calibration configuration: */
        calibrationCfg.dfeDataOutputMode =
            MMWave_DFEDataOutputMode_ADVANCED_FRAME;
        calibrationCfg.u.chirpCalibrationCfg.enableCalibration    = true;
        calibrationCfg.u.chirpCalibrationCfg.enablePeriodicity    = true;
        calibrationCfg.u.chirpCalibrationCfg.periodicTimeInFrames = 10U;

        System_printf("Debug: Sensor will start momentarily. \n");

        /* Start the mmWave: */
        if (MMWave_start(gMrrMSSMCB.ctrlHandle, &calibrationCfg, &errCode) < 0)
        {
            /* Error: Unable to start the mmWave control module */
            System_printf("Error: mmWave start failed [Error code %d]\n", errCode);
            return -1;
        }

        gMrrMSSMCB.runningStatus = true;
        return 0;
    }
    else
    {
        /* Invalid CLI use case; doing a sensor start without executing the basic or advanced configuration
         * command. Inform the user and return an error code. */
        System_printf("Error: Please ensure that the XXXCfg CLI command is invoked before starting the sensor\n");
        return -1;
    }
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for stopping the sensor
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t MRR_MSS_CLISensorStop(int32_t argc, char *argv[])
{
    int32_t errCode;

    if (gMrrMSSMCB.runningStatus == false)
    {
        return 0; // Already stopped.
    }

    /* The sensor can only be stopped; if the link has been configured */
    if (gMrrMSSMCB.cfgStatus == true)
    {
        /* Stop the sensor */
        if (MMWave_stop(gMrrMSSMCB.ctrlHandle, &errCode) < 0)
        {
            /* Error: Unable to stop the mmWave control module */
            System_printf("Error: mmWave stop failed [Error code %d]\n", errCode);
            return -1;
        }
        System_printf("Debug: Sensor has been stopped\n");

        /* The link is no longer configured. */
        gMrrMSSMCB.runningStatus = true;
        return 0;
    }
    else
    {
        /* Invalid CLI use case; doing a sensor stop multiple times. Inform the user and return an error code. */
        System_printf("Error: Sensor has already been stopped. Reconfigure and start the sensor if required\n");
        return -1;
    }
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for basic configuration
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t MRR_MSS_CLIBasicCfg(int32_t argc, char *argv[])
{
    MMWave_OpenCfg openCfg;
    int32_t        errCode;
    rlProfileCfg_t profileCfg;
    rlChirpCfg_t   chirpCfg;
    rlFrameCfg_t   frameCfg;
    int32_t        retVal;

    if (gMrrMSSMCB.cfgStatus == true)
    {
        /* Radar has already been configured. */
        return 0;
    }

    /* Setup the calibration frequency: */
    openCfg.freqLimitLow             = 760U;
    openCfg.freqLimitHigh            = 810U;
    openCfg.defaultAsyncEventHandler = MMWave_DefaultAsyncEventHandler_MSS;

    /* Initialize the minimal configuration: */
    Cfg_ChannelCfgInitParams(&openCfg.chCfg);
    Cfg_LowPowerModeInitParams(&openCfg.lowPowerMode);
    Cfg_ADCOutCfgInitParams(&openCfg.adcOutCfg);

    /* Open the mmWave module: */
    if (MMWave_open(gMrrMSSMCB.ctrlHandle, &openCfg, NULL, &errCode) < 0)
    {
        System_printf("Error: MMWDemoMSS mmWave open configuration failed [Error code %d]\n", errCode);
        return -1;
    }

    /********************************************************************************
     * MMWave Link and BSS is operational now. In minimal mode we have access to all
     * the mmWave Link API to perform the configuration
     *
     * Profile configuration:
     ********************************************************************************/
    Cfg_ProfileCfgInitParams(0U, &profileCfg);
    retVal = rlSetProfileConfig(RL_DEVICE_MAP_INTERNAL_BSS, 1U, &profileCfg);
    if (retVal != RL_RET_CODE_OK)
    {
        System_printf("Error: Unable to configure the profile [Error %d]\n", retVal);
        return -1;
    }

    /********************************************************************************
     * Chirp configuration:
     ********************************************************************************/
    Cfg_ChirpCfgInitParams(0U, &chirpCfg);
    retVal = rlSetChirpConfig(RL_DEVICE_MAP_INTERNAL_BSS, 1U, &chirpCfg);
    if (retVal != RL_RET_CODE_OK)
    {
        System_printf("Error: Unable to configure the chirp [Error %d]\n", retVal);
        return -1;
    }

    /********************************************************************************
     * Frame configuration:
     ********************************************************************************/
    Cfg_FrameCfgInitParams(&frameCfg);
    retVal = rlSetFrameConfig(RL_DEVICE_MAP_INTERNAL_BSS, &frameCfg);
    if (retVal != RL_RET_CODE_OK)
    {
        System_printf("Error: Unable to configure the frame [Error %d]\n", retVal);
        return -1;
    }

    /* The link has been configured. */
    gMrrMSSMCB.cfgStatus = true;
    System_printf("Debug: Basic configuration completed. Start the sensor...\n");
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for advanced frame configuration
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t MRR_MSS_CLIAdvancedFrameCfg(int32_t argc, char *argv[])
{
    MMWave_OpenCfg     openCfg;
    int32_t            errCode;
    rlProfileCfg_t     profileCfg;
    rlChirpCfg_t       chirpCfg;
    rlAdvFrameCfg_t    advFrameCfg;
    int32_t            retVal;
    int32_t            indx;
    rlRfLdoBypassCfg_t rfLdoBypassCfg[1] = { 0 };

    if (gMrrMSSMCB.cfgStatus == true)
    {
        /* Radar has already been configured. */
        return 0;
    }

    /* Setup the calibration frequency: */
    openCfg.freqLimitLow             = 760U;
    openCfg.freqLimitHigh            = 810U;
    openCfg.defaultAsyncEventHandler = MMWave_DefaultAsyncEventHandler_MSS;

    /* Initialize the minimal configuration: */
    Cfg_ChannelCfgInitParams(&openCfg.chCfg);
    Cfg_LowPowerModeInitParams(&openCfg.lowPowerMode);
    Cfg_ADCOutCfgInitParams(&openCfg.adcOutCfg);

    /* Open the mmWave module: */
    if (MMWave_open(gMrrMSSMCB.ctrlHandle, &openCfg, NULL, &errCode) < 0)
    {
        System_printf("Error: MMWDemoMSS mmWave open configuration failed [Error code %d]\n", errCode);
        return -1;
    }
    System_printf("Set LDO Bypass\n");
    rfLdoBypassCfg->ldoBypassEnable = 0x03;
    retVal                          = rlRfSetLdoBypassConfig(RL_DEVICE_MAP_INTERNAL_BSS, (rlRfLdoBypassCfg_t *)rfLdoBypassCfg);
    if (retVal != RL_RET_CODE_OK)
    {
        System_printf("Error: LDO Bypass config failed [Error %d]\n", retVal);
        return -1;
    }


    /********************************************************************************
     * MMWave Link and BSS is operational now. In minimal mode we have access to all
     * the mmWave Link API to perform the configuration
     *
     * Profile configurations:
     ********************************************************************************/
    for (indx = 0; indx < NUM_PROFILES; indx++)
    {

        Cfg_ProfileCfgInitParams(indx, &profileCfg);
        retVal = rlSetProfileConfig(RL_DEVICE_MAP_INTERNAL_BSS, 1U, &profileCfg);
        if (retVal != RL_RET_CODE_OK)
        {
            System_printf("Error: Unable to configure the profile %d [Error %d]\n", indx, retVal);
            return -1;
        }
    }

    /********************************************************************************
     * Chirp configurations:
     ********************************************************************************/
    for (indx = 0; indx < NUM_CHIRP_PROG; indx++)
    {
        Cfg_ChirpCfgInitParams(indx, &chirpCfg);
        retVal = rlSetChirpConfig(RL_DEVICE_MAP_INTERNAL_BSS, 1U, &chirpCfg);
        if (retVal != RL_RET_CODE_OK)
        {
            System_printf("Error: Unable to configure chirp %d [Error %d]\n", indx, retVal);
            return -1;
        }
    }


    /* Advanced Frame configuration. */
    Cfg_AdvFrameCfgInitParams(&advFrameCfg);
    retVal = rlSetAdvFrameConfig(RL_DEVICE_MAP_INTERNAL_BSS, &advFrameCfg);
    if (retVal != RL_RET_CODE_OK)
    {
        System_printf("Error: Advanced Frame configuration failed [Error %d]\n", retVal);
        return -1;
    }

    /* The link has been configured. */
    gMrrMSSMCB.cfgStatus = true;
    System_printf("Debug: MMWave has been configured for MRR.\n");
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Execution Task
 *
 *  @retval
 *      Not Applicable.
 */
void MRR_MSS_CLIInit(void)
{
    CLI_Cfg      cliCfg;
    static char *dummy[1];

    /* Initialize the CLI configuration: */
    memset((void *)&cliCfg, 0, sizeof(CLI_Cfg));

    /* Populate the CLI configuration: */
    cliCfg.cliPrompt             = "MrrTIDesignCLITest:/>";
    cliCfg.cliUartHandle         = gMrrMSSMCB.commandUartHandle;
    cliCfg.taskPriority          = 3;
    cliCfg.mmWaveHandle          = gMrrMSSMCB.ctrlHandle;
    cliCfg.enableMMWaveExtension = 0U;
    cliCfg.usePolledMode         = true;

    cliCfg.tableEntry[0].cmd           = "basicCfg";
    cliCfg.tableEntry[0].helpString    = "Basic Cfg [Hardcoded Parameters]";
    cliCfg.tableEntry[0].cmdHandlerFxn = MRR_MSS_CLIBasicCfg;

    cliCfg.tableEntry[1].cmd           = "advFrameCfg";
    cliCfg.tableEntry[1].helpString    = "Advanced Frame Cfg [Hardcoded Parameters]";
    cliCfg.tableEntry[1].cmdHandlerFxn = MRR_MSS_CLIAdvancedFrameCfg;

    cliCfg.tableEntry[2].cmd           = "sensorStart";
    cliCfg.tableEntry[2].helpString    = "Start the sensor; ensure that the configuration is completed";
    cliCfg.tableEntry[2].cmdHandlerFxn = MRR_MSS_CLISensorStart;

    cliCfg.tableEntry[3].cmd           = "sensorStop";
    cliCfg.tableEntry[3].helpString    = "Stop the sensor";
    cliCfg.tableEntry[3].cmdHandlerFxn = MRR_MSS_CLISensorStop;

#ifdef MRR_chanBias
    cliCfg.tableEntry[4].cmd           = "measure";
    cliCfg.tableEntry[4].helpString    = "<enabled> <targetDistance> <searchWin>";
    cliCfg.tableEntry[4].cmdHandlerFxn = MmwDemo_CLIMeasureRangeBiasAndRxChanPhaseCfg;

    cliCfg.tableEntry[5].cmd           = "comp";
    cliCfg.tableEntry[5].helpString    = "<rangeBias> <Re00> <Im00> <Re01> <Im01> <Re02> <Im02> <Re03> <Im03> <Re10> <Im10> <Re11> <Im11> <Re12> <Im12> <Re13> <Im13> ";
    cliCfg.tableEntry[5].cmdHandlerFxn = MmwDemo_CLICompRangeBiasAndRxChanPhaseCfg;
    ;
#endif

#if 0
    /* Open the CLI: */
    if (CLI_open (&cliCfg) < 0)
    {
        System_printf ("Error: Unable to open the CLI\n");
        return;
    }
    System_printf ("Debug: CLI is operational\n");
#endif

    /* The link is not configured. */
    gMrrMSSMCB.cfgStatus     = false;
    gMrrMSSMCB.runningStatus = false;
    gMrrMSSMCB.isMMWaveOpen  = false;

#if 1
    MRR_MSS_CLIAdvancedFrameCfg(1, dummy);
    MRR_MSS_CLISensorStart(2, dummy);
#endif

    return;
}
