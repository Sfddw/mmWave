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

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <stdbool.h>

#include <drivers/uart.h>

/* mmWave SDK Include Files: */
#include <ti/common/syscommon.h>
#include <ti/common/mmwavesdk_version.h>
#include <ti/control/mmwavelink/mmwavelink.h>
#include <ti/control/mmwave/mmwave.h>

/* Demo Include Files */
#include "mss/cli.h"
#include "mss/cli_internal.h"

/**************************************************************************
 ******************* CLI mmWave Extension Local Definitions****************
 **************************************************************************/

/*This is used in several formulas that translate CLI input to mmwavelink units.
  It must be defined as double to achieve the correct precision
  on the formulas (if defined as float there will be small precision errors
  that may result in the computed value being out of mmwavelink range if the 
  CLI input is a borderline value).

  The vaiable is initialized in @ref CLI_MMWaveExtensionInit() */
double gCLI_mmwave_freq_scale_factor;

/**************************************************************************
 ******************* CLI mmWave Extension Local Functions *****************
 **************************************************************************/

/* CLI Command Functions */
static int32_t CLI_MMWaveVersion (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveFlushCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveDataOutputMode (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveChannelCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveADCCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveProfileCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveChirpCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveFrameCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveAdvFrameCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveSubFrameCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveAdvFrameDataCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveLowPowerCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveContModeCfg (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveBPMCfgAdvanced (int32_t argc, char* argv[]);
static int32_t CLI_MMWaveSetLdoBypassConfig(int32_t argc, char* argv[]);
static int32_t CLI_MMWaveApllSynthBwConfig(int32_t argc, char* argv[]);
#ifdef SOC_AM273X
static int32_t CLI_MMWaveDataPathConfig(int32_t argc, char* argv[]);
static int32_t CLI_MMWave_hsiClockConfig(int32_t argc, char* argv[]);
static int32_t CLI_hsiLaneConfig(int32_t argc, char* argv[]);
static int32_t CLI_dataPathClkCfg(int32_t argc, char* argv[]);
static int32_t CLI_dataFmtConfig(int32_t argc, char* argv[]);
#endif
#ifdef ENABLE_TEST_SOURCE
static int32_t CLI_testSourceConfig(int32_t argc, char* argv[]);
static int32_t CLI_testSourceEnable(int32_t argc, char* argv[]);
#endif
#ifdef CLI_ADDITIONAL_COMMANDS
static int32_t CLI_setAsyncEventDir(int32_t argc, char* argv[]);
static int32_t CLI_setMiscConfig(int32_t argc, char* argv[]);
static int32_t CLI_powerOff(int32_t argc, char* argv[]);
static int32_t CLI_gpadcMeasConfig(int32_t argc, char* argv[]);
static int32_t CLI_progFiltConfig(int32_t argc, char* argv[]);
#endif

#define CLI_MMWAVE_HELP_SUPPORT  1 
#undef CLI_ADDITIONAL_COMMANDS   

#undef ENABLE_TEST_SOURCE

/**************************************************************************
 *************************** Global Variables *****************************
 **************************************************************************/

/**
 * @brief   Global variable which tracks the CLI MCB
 */
CLI_MCB     gCLI;
// #define CLI_BYPASS
#define MAX_RADAR_CMD               34
char* radarCmdString[MAX_RADAR_CMD] =
{
    "sensorStop \n\r",
    "flushCfg \n\r",
    "dfeDataOutputMode 1 \n\r",
    "channelCfg 15 5 0 \n\r",
    "adcCfg 2 0 \n\r",
    "adcbufCfg -1 1 1 1 1 \n\r",
    "lowPower 0 0 \n\r",
    "profileCfg 0 77 267 7 57.14 0 0 70 1 656 13349 0 0 30 \n\r",
    "chirpCfg 0 0 0 0 0 0 0 1 \n\r",
    "chirpCfg 1 1 0 0 0 0 0 4 \n\r",
    "frameCfg 0 1 16 0 656 100 1 0 \n\r",
    "lowPower 0 0 \n\r",
    "guiMonitor -1 1 1 0 0 0 1 \n\r",
    "cfarCfg -1 0 2 8 4 3 0 15 1 \n\r",
    "cfarCfg -1 1 0 4 2 3 1 15 1 \n\r",
    "multiObjBeamForming -1 0 0.5 \n\r",
    "calibDcRangeSig -1 0 -5 8 256 \n\r",
    "clutterRemoval -1 0 \n\r",
    "compRangeBiasAndRxChanPhase 0.0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 1 0 \n\r",
    "measureRangeBiasAndRxChanPhase 0 1.5 0.2 \n\r",
    "aoaFovCfg -1 -90 90 -90 90 \n\r",
    "cfarFovCfg -1 0 0 22.88 \n\r",
    "cfarFovCfg -1 1 -1 1.00 \n\r",
    "extendedMaxVelocity -1 0 \n\r",
    "calibData 0 0 0 \n\r",
    "sensorStart \n\r",
     
};

/**************************************************************************
 ************************ CLI mmWave Extension Globals ********************
 **************************************************************************/

/**
 * @brief
 *  This is the mmWave extension table added to the CLI.
 */
CLI_CmdTableEntry gCLIMMWaveExtensionTable[] =
{
    {
        "version",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "No arguments",
#else
        NULL,
#endif
        CLI_MMWaveVersion
    },
    {
        "flushCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "No arguments",
#else
        NULL,
#endif
        CLI_MMWaveFlushCfg
    },
    {
        "dfeDataOutputMode",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<modeType>   1-Chirp and 2-Continuous",
#else
        NULL,
#endif
        CLI_MMWaveDataOutputMode
    },
    {
        "channelCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<rxChannelEn> <txChannelEn> <cascading>",
#else
        NULL,
#endif
        CLI_MMWaveChannelCfg
    },
    {
        "adcCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<numADCBits> <adcOutputFmt>",
#else
        NULL,
#endif
        CLI_MMWaveADCCfg
    },
    {
        "profileCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<profileId> <startFreq> <idleTime> <adcStartTime> <rampEndTime> <txOutPower> <txPhaseShifter> <freqSlopeConst> <txStartTime> <numAdcSamples> <digOutSampleRate> <hpfCornerFreq1> <hpfCornerFreq2> <rxGain>",
#else
        NULL,
#endif
        CLI_MMWaveProfileCfg
    },
    {
        "chirpCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<startIdx> <endIdx> <profileId> <startFreqVar> <freqSlopeVar> <idleTimeVar> <adcStartTimeVar> <txEnable>",
#else
        NULL,
#endif
        CLI_MMWaveChirpCfg
    },
    {
        "frameCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<chirpStartIdx> <chirpEndIdx> <numLoops> <numFrames><numAdcSamples><framePeriodicity> <triggerSelect> <frameTriggerDelay>",
#else
        NULL,
#endif
        CLI_MMWaveFrameCfg
    },
    {
        "advFrameCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<numOfSubFrames> <forceProfile> <numFrames> <triggerSelect> <frameTrigDelay> <numOfSubFrames> ",
#else
        NULL,
#endif
        CLI_MMWaveAdvFrameCfg
    },
    {
        "subFrameCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<subFrameNum> <forceProfileIdx> <chirpStartIdx> <numOfChirps> <numLoops> <burstPeriodicity> <chirpStartIdxOffset> <numOfBurst> <numOfBurstLoops> <subFramePeriodicity>",
#else
        NULL,
#endif
        CLI_MMWaveSubFrameCfg
    },
    {
        "subDataFrameCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<subFrameNum> <numAdcSamples> <totalChirps> <numChirpsInDataPacket> ",
#else
        NULL,
#endif
        CLI_MMWaveAdvFrameDataCfg
    },
    {
        "lowPower",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<reserved> <lpAdcMode>",
#else
        NULL,
#endif
        CLI_MMWaveLowPowerCfg
    },
    {
        "contModeCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<startFreq> <txOutPower> <txPhaseShifter> <digOutSampleRate> <hpfCornerFreq1> <hpfCornerFreq2> <rxGain> <reserved> <numSamples>",
#else
        NULL,
#endif
        CLI_MMWaveContModeCfg,
    },
    {
        "bpmCfgAdvanced",
#ifdef CLI_MMWAVE_HELP_SUPPORT
        "<chirpStartIdx> <chirpEndIdx> <constBpmVal>",
#else
        NULL,
#endif
        CLI_MMWaveBPMCfgAdvanced
    },
    {
      "LdoBypassConfig",
#ifdef CLI_MMWAVE_HELP_SUPPORT
      "<deviceMap> <ldoBypassEnable> <supplyMonIrDrop> <ioSupplyIndicator>",
#else
        NULL,
#endif
      CLI_MMWaveSetLdoBypassConfig,
    },
    {
      "ApllSynthBwConfig",      
#ifdef CLI_MMWAVE_HELP_SUPPORT
#ifdef SOC_AWR294X
      "<devicemap> <synthIcpTrimVco1> <synthRzTrimVco1> <apllIcpTrim > <apllRzTrimLpf> <synthIcpTrimVco2> <apllRzTrimVco> <synthRzTrimVco2>",
#endif
#ifdef SOC_AM273X
    "<devicemap> <synthIcpTrim> <synthRzTrim> <apllIcpTrim > <apllRzTrim>",
#endif
#else
        NULL,
#endif
      CLI_MMWaveApllSynthBwConfig,
    },
#ifdef SOC_AM273X
    {
      "dataPathConfig",
#ifdef CLI_MMWAVE_HELP_SUPPORT
      "<intfSel> <transferFmtPkt0> <transferFmtPkt1 > <cqConfig> <cq0TransSize> <cq1TransSize> <cq2TransSize><reserved>",  
#else
        NULL,
#endif
      CLI_MMWaveDataPathConfig,
    },
    {
      "hsiClockConfig",
#ifdef CLI_MMWAVE_HELP_SUPPORT
      "<hsiClk>  <reserved>",
#else
        NULL,
#endif
      CLI_MMWave_hsiClockConfig,
    },
    {
      "hsiLaneConfig",
#ifdef CLI_MMWAVE_HELP_SUPPORT 
      "<laneEn> <DATA_LANE0_POS> <DATA_LANE0_POL> <DATA_LANE1_POS> <DATA_LANE1_POL> <DATA_LANE2_POS> <DATA_LANE2_POL> <DATA_LANE3_POS> <DATA_LANE3_POL> <CLOCK_POS> <CLOCK_POL> <csi2_lineStartEndDis> ",      
#else
        NULL,
#endif
      CLI_hsiLaneConfig,
    },
    {
      "dataPathClkCfg",
#ifdef CLI_MMWAVE_HELP_SUPPORT 
      "<Clk Lane Cfg> <dataRate>",
#else
        NULL,
#endif
      CLI_dataPathClkCfg,
    },
    {
      "dataFormatConfig",
#ifdef CLI_MMWAVE_HELP_SUPPORT
       "<chInterleave> <iqSwapSel> ",
#else
        NULL,
#endif
       CLI_dataFmtConfig,
    },
#endif
#ifdef ENABLE_TEST_SOURCE 
    {
        "testSourceConfig",
#ifdef CLI_MMWAVE_HELP_SUPPORT
      "<>",
#else
      NULL,
#endif
      CLI_testSourceConfig,
    },
    {
      "testSourceEnable",
#ifdef CLI_MMWAVE_HELP_SUPPORT
      "Values will be hardcoded",
#else
      NULL,
#endif
    CLI_testSourceEnable,
    },

#endif

#if CLI_ADDITIONAL_COMMANDS
    {
      "setAsyncEventDir",
#ifdef CLI_MMWAVE_HELP_SUPPORT
       "<devicemap> <aeDirection> <aeControl> <bssAnaControl> <bssDigCtrl> <aeCrcConfig>",
#else
        NULL,
#endif
        CLI_setAsyncEventDir,
    },
    {
      "setMiscConfig",
#ifdef CLI_MMWAVE_HELP_SUPPORT
       "<devicemap> <miscCtl> ",
#else
        NULL,
#endif
        CLI_setMiscConfig,
    },
    {
      "gpAdcMeasConfig",
#ifdef CLI_MMWAVE_HELP_SUPPORT
       "<devicemap> <enable> <bufferEnable> <sampleCnt> ",
#else
        NULL,
#endif
        CLI_gpadcMeasConfig,
    },
    {
      "powerOff",
      NULL,
      CLI_powerOff,
    },
    {
      "progFilterConfig",
#ifdef CLI_MMWAVE_HELP_SUPPORT
      "<deviceMap> <profileId> <coeffStartIdx> <progFiltLen> <progFiltFreqShift>",
#else
    NULL,
#endif
      CLI_progFiltConfig,
    },
#endif //    CLI_ADDITIONAL_COMMANDS
    {
        NULL,
        NULL,
        NULL
    }
};

/**
 * @brief
 *  Global MMWave configuration tracked by the module.
 */
MMWave_CtrlCfg      gCLIMMWaveControlCfg;

/**
 * @brief
 *  Global MMWave open configuration tracked by the module.
 */
MMWave_OpenCfg      gCLIMMWaveOpenCfg;


/**************************************************************************
 **************************** CLI Functions *******************************
 **************************************************************************/

/**
 *  @b Description
 *  @n
 *      The function is the HELP generated by the CLI Module
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Not Applicable.
 */
static int32_t CLI_help (int32_t argc, char* argv[])
{
    uint32_t    index;

    /* Display the banner: */
    CLI_write ("Help: This will display the usage of the CLI commands\r\n");
    CLI_write ("Command: Help Description\r\n");

    /* Cycle through all the registered CLI commands: */
    for (index = 0; index < gCLI.numCLICommands; index++)
    {
        /* Display the help string*/
        CLI_write ("%s: %s\n",
                    gCLI.cfg.tableEntry[index].cmd,
                   (gCLI.cfg.tableEntry[index].helpString == NULL) ?
                    "No help available" :
                    gCLI.cfg.tableEntry[index].helpString);
    }

    /* Is the mmWave Extension enabled? */
    if (gCLI.cfg.enableMMWaveExtension == 1U)
    {
        /* YES: Pass the control to the extension help handler. */
        CLI_MMWaveExtensionHelp ();
    }
    return 0;
}
// #define CLI_BYPASS
#ifdef CLI_BYPASS
static int32_t CLI_ByPassApi(CLI_Cfg* ptrCLICfg)
{
    char*                   tokenizedArgs[CLI_MAX_ARGS];
    char*                   ptrCLICommand;
    char                    delimitter[] = " \r\n";
    uint32_t                argIndex;
    CLI_CmdTableEntry*      ptrCLICommandEntry;
    int32_t                 cliStatus;
    uint32_t                index, idx;
    uint16_t numCLICommands = 0U;
    
    printf("CLI Bypass Task\n");
    /* Sanity Check: Validate the arguments */
    if (ptrCLICfg == NULL)
        return -1;

    /* Construct semaphore for CLI BYPASS task. */
    SemaphoreP_constructBinary(&gCLI.cliBypasssemaphoreObj, 0);

    /* Cycle through and determine the number of supported CLI commands: */
    for (index = 0; index < CLI_MAX_CMD; index++)
    {
        /* Do we have a valid entry? */
        if (ptrCLICfg->tableEntry[index].cmd == NULL)
        {
            /* NO: This is the last entry */
            break;
        }
        else
        {
            /* YES: Increment the number of CLI commands */
            numCLICommands = numCLICommands + 1;
        }
    }

    /* Execute All Radar Commands */
    for (idx = 0; idx < MAX_RADAR_CMD; idx++)
    {
        /* Reset all the tokenized arguments: */
        memset ((void *)&tokenizedArgs, 0, sizeof(tokenizedArgs));
        argIndex      = 0;
        ptrCLICommand = (char*)radarCmdString[idx];

        /* Set the CLI status: */
        cliStatus = -1;

        /* The command has been entered we now tokenize the command message */
        while (1)
        {
            /* Tokenize the arguments: */
            tokenizedArgs[argIndex] = strtok(ptrCLICommand, delimitter);
            if (tokenizedArgs[argIndex] == NULL)
                break;

            /* Increment the argument index: */
            argIndex++;
            if (argIndex >= CLI_MAX_ARGS)
                break;

            /* Reset the command string */
            ptrCLICommand = NULL;
        }

        /* Were we able to tokenize the CLI command? */
        if (argIndex == 0)
            continue;

        /* Cycle through all the registered CLI commands: */
        for (index = 0; index < numCLICommands; index++)
        {
            ptrCLICommandEntry = &ptrCLICfg->tableEntry[index];

            /* Do we have a match? */
            if (strcmp(ptrCLICommandEntry->cmd, tokenizedArgs[0]) == 0)
            {
                CLI_write("%d\n", index);
                CLI_write("%s\n", gCLI.cfg.tableEntry[index].cmd);
                /* YES: Pass this to the CLI registered function */
                cliStatus = ptrCLICommandEntry->cmdHandlerFxn (argIndex, tokenizedArgs);
                if (cliStatus == 0)
                {
                    CLI_write ("Done\r\n\n");
                }
                else
                {
                    CLI_write ("Error %d\r\n", cliStatus);
                }
                break;
            }
        }

        /* Did we get a matching CLI command? */
        if (index == numCLICommands)
        {
            /* NO matching command found. Is the mmWave extension enabled? */
            if (ptrCLICfg->enableMMWaveExtension == 1U)
            {
                /* Yes: Pass this to the mmWave extension handler */
                cliStatus = CLI_MMWaveExtensionHandler (argIndex, tokenizedArgs);
            }

            /* Was the CLI command found? */
            if (cliStatus == -1)
            {
                /* No: The command was still not found */
                CLI_write ("'%s' is not recognized as a CLI command\n", tokenizedArgs[0]);
            }
        }
    }

    test_print("MSS: The bypass function is not supported yet\n");
    /* This has to be changed */    

    return 0;
}
#endif

static int32_t CLI_readLine(UART_Handle uartHandle, char *lineBuf, uint32_t bufSize)
{
    int32_t status = SystemP_FAILURE;

    if(uartHandle!=NULL)
    {
        uint32_t done = 0;
        UART_Transaction trans;
        uint8_t  readByte;
        int32_t  transferOK;
        uint32_t numCharRead = 0;

        while(!done)
        {
            UART_Transaction_init(&trans);

            status = SystemP_SUCCESS;

            /* Read one char */
            trans.buf   = &readByte;
            trans.count = 1;
            transferOK = UART_read(uartHandle, &trans);
            if((SystemP_SUCCESS != (transferOK)) || (UART_TRANSFER_STATUS_SUCCESS != trans.status))
            {
                status = SystemP_FAILURE;
            }
            if(status == SystemP_SUCCESS)
            {
                if(numCharRead < bufSize)
                {
                    lineBuf[numCharRead] = readByte;
                    numCharRead++;
                }

                /* Echo the char */
                trans.buf   = &readByte;
                trans.count = 1;
                transferOK = UART_write(uartHandle, &trans);
                if((SystemP_SUCCESS != (transferOK)) || (UART_TRANSFER_STATUS_SUCCESS != trans.status))
                {
                    status = SystemP_FAILURE;
                }
            }
            if(status == SystemP_SUCCESS)
            {
                if((readByte == 10) || (readByte == 13))/* "LINE FEED" "New Line" entered, (ASCII: 10, 13) */
                {
                    /* terminate the string, reset numCharRead  */
                    lineBuf[numCharRead-1] = 0;

                    done = 1;

                    /* Echo a new line to terminal (ASCII: 10) */
                    readByte = 10;
                    trans.buf   = &readByte;
                    trans.count = 1;
                    transferOK = UART_write(uartHandle, &trans);
                    if((SystemP_SUCCESS != (transferOK)) || (UART_TRANSFER_STATUS_SUCCESS != trans.status))
                    {
                        status = SystemP_FAILURE;
                    }
                }
            }
            if(status != SystemP_SUCCESS)
            {
                done = 1; /* break out in case of error */
            }
        }
    }
    return status;
}

#define READ_LINE_BUFSIZE   512
/**
 *  @b Description
 *  @n
 *      This is the CLI Execution Task
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Not Applicable.
 */
void CLI_task(void)
{
#ifndef CLI_BYPASS
    uint8_t                 cmdString[READ_LINE_BUFSIZE];
    char*                   tokenizedArgs[CLI_MAX_ARGS];
    char*                   ptrCLICommand;
    char                    delimitter[] = " \r\n";
    uint32_t                argIndex;
    CLI_CmdTableEntry*      ptrCLICommandEntry;
    int32_t                 cliStatus, status;
    uint32_t                index;

    /* Demo Prompt: */
    CLI_write (gCLI.cfg.cliPrompt);

    /* Reset the command string: */
    memset ((void *)&cmdString[0], 0, sizeof(cmdString));
    
    status = CLI_readLine(gCLI.cfg.cliUartHandle, (char*)&cmdString[0], READ_LINE_BUFSIZE);
    if(status != SystemP_SUCCESS)
    {
        CLI_write("Error reading\r\n");
    }

    /* Reset all the tokenized arguments: */
    memset ((void *)&tokenizedArgs, 0, sizeof(tokenizedArgs));
    argIndex      = 0;
    ptrCLICommand = (char*)&cmdString[0];

    /* comment lines found - ignore the whole line*/
    if (cmdString[0]=='%' || cmdString[1]=='%')
    {
        CLI_write ("Skipped\r\n");
        return;
    }

    /* Set the CLI status: */
    cliStatus = -1;

    /* The command has been entered we now tokenize the command message */
    while (1)
    {
        /* Tokenize the arguments: */
        tokenizedArgs[argIndex] = strtok(ptrCLICommand, delimitter);
        if (tokenizedArgs[argIndex] == NULL)
            break;

        /* Increment the argument index: */
        argIndex++;
        if (argIndex >= CLI_MAX_ARGS)
            break;

        /* Reset the command string */
        ptrCLICommand = NULL;
    }

    /* Were we able to tokenize the CLI command? */
    if (argIndex == 0)
        return;

    /* Cycle through all the registered CLI commands: */
    for (index = 0; index < gCLI.numCLICommands; index++)
    {
        ptrCLICommandEntry = &gCLI.cfg.tableEntry[index];

        /* Do we have a match? */
        if (strcmp(ptrCLICommandEntry->cmd, tokenizedArgs[0]) == 0)
        {
            /* YES: Pass this to the CLI registered function */
            /* Send to DSS here instead of invocation of registered commands here */
            cliStatus = ptrCLICommandEntry->cmdHandlerFxn (argIndex, tokenizedArgs);
            if (cliStatus == 0)
            {
                CLI_write ("Done\r\n");
            }
            else
            {
                CLI_write ("Error %d\r\n", cliStatus);
            }
            break;
        }
    }

    /* Did we get a matching CLI command? */
    if (index == gCLI.numCLICommands)
    {
        /* NO matching command found. Is the mmWave extension enabled? */
        if (gCLI.cfg.enableMMWaveExtension == 1U)
        {
            /* Yes: Pass this to the mmWave extension handler */
            cliStatus = CLI_MMWaveExtensionHandler (argIndex, tokenizedArgs);
        }

        /* Was the CLI command found? */
        if (cliStatus == -1)
        {
            /* No: The command was still not found */
            CLI_write ("'%s' is not recognized as a CLI command\r\n", tokenizedArgs[0]);
        }
    }
#else
	CLI_ByPassApi(&gCLI.cfg);
#endif

    return;
}

/**
 *  @b Description
 *  @n
 *      Logging function which can log the messages to the CLI console
 *
 *  @param[in]  format
 *      Format string
 *
 *  \ingroup CLI_UTIL_EXTERNAL_FUNCTION
 *
 *  @retval
 *      Not Applicable.
 */
void CLI_write (const char* format, ...)
{
    va_list     arg;
    char        logMessage[256];
    int32_t     sizeMessage;
    UART_Transaction trans;

    UART_Transaction_init(&trans);

    /* Format the message: */
    va_start (arg, format);
    sizeMessage = vsnprintf (&logMessage[0], sizeof(logMessage), format, arg);
    va_end (arg);

    /* If CLI_write is called before CLI init has happened, return */
    if (gCLI.cfg.cliUartHandle == NULL)
    {
        return;
    }

    trans.buf   = &logMessage[0U];
    trans.count = sizeMessage;

    /* Log the message on the UART CLI console: */
    /* Blocking Mode: */
    UART_write (gCLI.cfg.cliUartHandle, &trans);
}

/**
 *  @b Description
 *  @n
 *      This is the function which is used to initialize and setup the CLI
 *
 *  @param[in]  ptrCLICfg
 *      Pointer to the CLI configuration
 *
 *  \ingroup CLI_UTIL_EXTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t CLI_open (CLI_Cfg* ptrCLICfg)
{
    uint32_t        index;

    /* Sanity Check: Validate the arguments */
    if (ptrCLICfg == NULL)
        return -1;

    /* Initialize the CLI MCB: */
    memset ((void*)&gCLI, 0, sizeof(CLI_MCB));

    /* Copy over the configuration: */
    memcpy ((void *)&gCLI.cfg, (void *)ptrCLICfg, sizeof(CLI_Cfg));

    /* Cycle through and determine the number of supported CLI commands: */
    for (index = 0; index < CLI_MAX_CMD; index++)
    {
        /* Do we have a valid entry? */
        if (gCLI.cfg.tableEntry[index].cmd == NULL)
        {
            /* NO: This is the last entry */
            break;
        }
        else
        {
            /* YES: Increment the number of CLI commands */
            gCLI.numCLICommands = gCLI.numCLICommands + 1;
        }
    }

    /* Is the mmWave Extension enabled? */
    if (gCLI.cfg.enableMMWaveExtension == 1U)
    {
        /* YES: Initialize the CLI Extension: */
        if (CLI_MMWaveExtensionInit (ptrCLICfg) < 0)
            return -1;
    }

    /* Do we have a CLI Prompt specified?  */
    if (gCLI.cfg.cliPrompt == NULL)
        gCLI.cfg.cliPrompt = "CLI:/>";

    /* The CLI provides a help command by default:
     * - Since we are adding this at the end of the table; a user of this module can also
     *   override this to provide its own implementation. */
    gCLI.cfg.tableEntry[gCLI.numCLICommands].cmd           = "help";
    gCLI.cfg.tableEntry[gCLI.numCLICommands].helpString    = NULL;
    gCLI.cfg.tableEntry[gCLI.numCLICommands].cmdHandlerFxn = CLI_help;

    /* Increment the number of CLI commands: */
    gCLI.numCLICommands++;

    /* CLI Banner moved here since banner will be displayed everytime in CLI_task */
    /* Do we have a banner to be displayed? */
    if (gCLI.cfg.cliBanner != NULL)
    {
        /* YES: Display the banner */
        CLI_write (gCLI.cfg.cliBanner);
    }

    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the function which is used to close the CLI module
 *
 *  \ingroup CLI_UTIL_EXTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t CLI_close (void)
{
    /* Cleanup the memory */
    memset ((void*)&gCLI, 0, sizeof(CLI_MCB));
    return 0;
}


/**************************************************************************
 ********************** CLI mmWave Extension Functions ********************
 **************************************************************************/

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the version command
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveVersion (int32_t argc, char* argv[])
{
#if defined(SOC_AWR294X)
    rlVersion_t    verArgs;
    rlReturnVal_t retVal;
    uint8_t        rfPatchBuildVer, rfPatchDebugVer;
    rlRfDieIdCfg_t  dieId = { 0 };
#endif

    if(gCLI.cfg.overridePlatform == false)
    {
        /* print the platform */
#if defined(SOC_AM273X)
        CLI_write("Platform                 : AM273X\r\n");
#elif defined(SOC_AWR294X)                   
        CLI_write ("Platform                : AWR294X\r\n");
#else
        CLI_write ("Platform                : unknown\r\n");
#endif
    }
    else
    {
        CLI_write ("Platform                : %s\r\n", gCLI.cfg.overridePlatformString);
    }
#if defined(SOC_AWR294X)
    memset(&verArgs,0,sizeof(rlVersion_t));
    /* Get the version string: */
    retVal = rlDeviceGetVersion(RL_DEVICE_MAP_CASCADED_1, &verArgs);
    if (retVal < 0)
    {
        CLI_write ("Error: Unable to get the device version from mmWave link [Error %d]\r\n", retVal);
        return -1;
    }

    CLI_write ("RF F/W Version          : %02d.%02d.%02d.%02d.%02d.%02d.%02d\r\n",
                verArgs.rf.fwMajor, verArgs.rf.fwMinor, verArgs.rf.fwBuild, verArgs.rf.fwDebug,
                verArgs.rf.fwYear, verArgs.rf.fwMonth, verArgs.rf.fwDay);                    
   
    rfPatchDebugVer = ((verArgs.rf.patchBuildDebug) & 0x0F);
    rfPatchBuildVer = (((verArgs.rf.patchBuildDebug) & 0xF0) >> 4);
    
    CLI_write ("RF F/W Patch            : %02d.%02d.%02d.%02d.%02d.%02d.%02d\r\n",
                verArgs.rf.patchMajor, verArgs.rf.patchMinor, rfPatchBuildVer, rfPatchDebugVer,
                verArgs.rf.patchYear, verArgs.rf.patchMonth, verArgs.rf.patchDay);            
    CLI_write ("mmWaveLink Version      : %02d.%02d.%02d.%02d\r\n",
                verArgs.mmWaveLink.major, verArgs.mmWaveLink.minor,
                verArgs.mmWaveLink.build, verArgs.mmWaveLink.debug);

    /* Get the die ID: */
    retVal = rlGetRfDieId(RL_DEVICE_MAP_CASCADED_1, &dieId);
    if (retVal < 0)
    {
        CLI_write ("Error: Unable to get the device die ID from mmWave link [Error %d]\r\n", retVal);
        return 0;
    }

    CLI_write ("Die ID Val0 : %d\r\n", dieId.dieIDHexVal0);
    CLI_write ("Die ID Val1 : %d\r\n", dieId.dieIDHexVal1);
    CLI_write ("Die ID Val2 = %d, Die ID Val3 = %d\r\n",
    dieId.dieIDHexVal2, dieId.dieIDHexVal3);

#endif

    if(gCLI.cfg.procChain == 1){
        CLI_write ("ProcChain               : DDM\r\n");
    }
    else{
        CLI_write ("ProcChain               : TDM\r\n");
    }    

    /* Display the version information on the CLI Console: */
    CLI_write ("mmWave SDK Version      : %02d.%02d.%02d.%02d\r\n",
                            MMWAVE_SDK_VERSION_MAJOR,
                            MMWAVE_SDK_VERSION_MINOR,
                            MMWAVE_SDK_VERSION_BUGFIX,
                            MMWAVE_SDK_VERSION_BUILD);
    /* Version string has been formatted successfully. */
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the flush configuration command
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveFlushCfg (int32_t argc, char* argv[])
{
    int32_t errCode;

    /* Flush the configuration in the MMWave */
    if (MMWave_flushCfg (gCLI.cfg.mmWaveHandle, &errCode) < 0)
    {
        /* Error: Flushing the configuration failed. Return the error code back to the callee */
        return errCode;
    }

    /* Reset the global configuration: */
    memset ((void*)&gCLIMMWaveControlCfg, 0, sizeof(MMWave_CtrlCfg));

    /* Reset the open configuration: */
    memset ((void*)&gCLIMMWaveOpenCfg, 0, sizeof(MMWave_OpenCfg));
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the DFE Data Output mode.
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveDataOutputMode (int32_t argc, char* argv[])
{
    uint32_t cfgMode;

    /* Sanity Check: Minimum argument check */
    if (argc != 2)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Get the configuration mode: */
    cfgMode = atoi (argv[1]);
    switch (cfgMode)
    {
        case 1U:
        {
            gCLIMMWaveControlCfg.dfeDataOutputMode = MMWave_DFEDataOutputMode_FRAME;
            break;
        }
        case 2U:
        {
            gCLIMMWaveControlCfg.dfeDataOutputMode = MMWave_DFEDataOutputMode_CONTINUOUS;
            break;
        }
        case 3U:
        {
            gCLIMMWaveControlCfg.dfeDataOutputMode = MMWave_DFEDataOutputMode_ADVANCED_FRAME;
            break;
        }
        default:
        {
            /* Error: Invalid argument. */
            CLI_write ("Error: Invalid mode.\n");
            return -1;
        }
    }

    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the channel configuration command
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveChannelCfg (int32_t argc, char* argv[])
{
    rlChanCfg_t     chCfg;

    /* Sanity Check: Minimum argument check */
    if (argc != 4)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Initialize the channel configuration: */
    memset ((void *)&chCfg, 0, sizeof(rlChanCfg_t));

    /* Populate the channel configuration: */
    chCfg.rxChannelEn = atoi (argv[1]);
    chCfg.txChannelEn = atoi (argv[2]);
    chCfg.cascading   = atoi (argv[3]);
    chCfg.cascadingPinoutCfg   = (1U << 5U); /* Disbale OSC_CLKOUT */

#ifdef SOC_AWR294X
    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveOpenCfg.chCfg, (void *)&chCfg, sizeof(rlChanCfg_t));
#else
    memcpy((void *)&gCLIMMWaveOpenCfg.frontEndCfg[0].chCfg, (void *)&chCfg, sizeof(rlChanCfg_t));
#endif
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the ADC configuration command
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveADCCfg (int32_t argc, char* argv[])
{
    rlAdcOutCfg_t   adcOutCfg;
    int32_t         retVal = 0;

    /* Sanity Check: Minimum argument check */
    if (argc != 3)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Initialize the ADC Output configuration: */
    memset ((void *)&adcOutCfg, 0, sizeof(rlAdcOutCfg_t));

    /* Populate the ADC Output configuration: */
    adcOutCfg.fmt.b2AdcBits   = atoi (argv[1]);
    adcOutCfg.fmt.b2AdcOutFmt = atoi (argv[2]);

    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveOpenCfg.adcOutCfg, (void *)&adcOutCfg, sizeof(rlAdcOutCfg_t));
    return retVal;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the profile configuration command
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveProfileCfg (int32_t argc, char* argv[])
{
    rlProfileCfg_t          profileCfg;
    uint8_t                 index;
    int32_t                 errCode;
    MMWave_ProfileHandle    profileHandle;
    MMWave_ProfileHandle*   ptrBaseCfgProfileHandle;

    /* Sanity Check: Minimum argument check */
    if (argc != 15)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Sanity Check: Profile configuration is valid only for the Frame or 
                     Advanced Frame Mode: */
    if ((gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_FRAME) &&
        (gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_ADVANCED_FRAME))
    {
        CLI_write ("Error: Configuration is valid only if the DFE Output Mode is Frame or Advanced Frame\n");
        return -1;
    }
    
    if (gCLIMMWaveControlCfg.dfeDataOutputMode == MMWave_DFEDataOutputMode_FRAME)
    {
        ptrBaseCfgProfileHandle = &gCLIMMWaveControlCfg.u.frameCfg[0].profileHandle[0U];
    }
    else
    {
        ptrBaseCfgProfileHandle = &gCLIMMWaveControlCfg.u.advancedFrameCfg[0].profileHandle[0U];
    }

    /* Initialize the profile configuration: */
    memset ((void *)&profileCfg, 0, sizeof(rlProfileCfg_t));

    /* Populate the profile configuration: */
    profileCfg.profileId             = atoi (argv[1]);

    /* Translate from GHz to [1 LSB = gCLI_mmwave_freq_scale_factor * 1e9 / 2^26 Hz] units
     * of mmwavelink format */
    profileCfg.startFreqConst        =  //(uint32_t) ((float)77 * (1U << 26) / 3.6);
                                        (uint32_t) (atof(argv[2]) * (1U << 26) /
                                            gCLI_mmwave_freq_scale_factor);

    /* Translate below times from us to [1 LSB = 10 ns] units of mmwavelink format */
    profileCfg.idleTimeConst         = (uint32_t)((float)atof(argv[3]) * 1000 / 10);
    profileCfg.adcStartTimeConst     = (uint32_t)((float)atof(argv[4]) * 1000 / 10);
    profileCfg.rampEndTime           = (uint32_t)((float)atof(argv[5]) * 1000 / 10);

    profileCfg.txOutPowerBackoffCode = atoi (argv[6]);
    profileCfg.txPhaseShifter        = atoi (argv[7]);

    /* Translate from MHz/us to [1 LSB = (gCLI_mmwave_freq_scale_factor * 1e6 * 900) / 2^26 kHz/uS]
     * units of mmwavelink format */
    profileCfg.freqSlopeConst        = (int16_t)(atof(argv[8]) * (1U << 26) /
                                              ((gCLI_mmwave_freq_scale_factor * 1e3) * 900.0));

    /* Translate from us to [1 LSB = 10 ns] units of mmwavelink format */
    profileCfg.txStartTime           = (int32_t)((float)atof(argv[9]) * 1000 / 10);

    profileCfg.numAdcSamples         = atoi (argv[10]);
    profileCfg.digOutSampleRate      = atoi (argv[11]);
    profileCfg.hpfCornerFreq1        = atoi (argv[12]);
    profileCfg.hpfCornerFreq2        = atoi (argv[13]);
    profileCfg.rxGain                = atoi (argv[14]);

    /* Search for a free space in the mmWave configuration block: */
    for (index = 0U; index < MMWAVE_MAX_PROFILE; index++)
    {
        /* Did we get a free entry? */
        if (ptrBaseCfgProfileHandle[index] == NULL)
        {
            /* YES: We can add the profile. */
            break;
        }
    }
    if (index == MMWAVE_MAX_PROFILE)
    {
        /* Error: All the profiles have been exhausted */
        return -1;
    }

    /* Add the profile to the mmWave module: */
    profileHandle = MMWave_addProfile (gCLI.cfg.mmWaveHandle, &profileCfg, &errCode);
    if (profileHandle == NULL)
    {
        /* Error: Unable to add the profile. Return the error code back */
        return errCode;
    }

    /* Record the profile: */
    ptrBaseCfgProfileHandle[index] = profileHandle;
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the chirp configuration command
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveChirpCfg (int32_t argc, char* argv[])
{
    rlChirpCfg_t            chirpCfg;
    MMWave_ProfileHandle    profileHandle;
    int32_t                 errCode;

    /* Sanity Check: Minimum argument check */
    if (argc != 9)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Sanity Check: Chirp configuration is valid only for the Frame or
                     Advanced Frame Mode: */
    if ((gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_FRAME) &&
        (gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_ADVANCED_FRAME))
    {
        CLI_write ("Error: Configuration is valid only if the DFE Output Mode is Chirp\n");
        return -1;
    }

    /* Initialize the chirp configuration: */
    memset ((void *)&chirpCfg, 0, sizeof(rlChirpCfg_t));

    /* Populate the chirp configuration: */
    chirpCfg.chirpStartIdx   = atoi (argv[1]);
    chirpCfg.chirpEndIdx     = atoi (argv[2]);
    chirpCfg.profileId       = atoi (argv[3]);

    /* Translate from Hz to number of [1 LSB = (gCLI_mmwave_freq_scale_factor * 1e9) / 2^26 Hz]
     * units of mmwavelink format */
    chirpCfg.startFreqVar    = (uint32_t) ((float)atof(argv[4]) * (1U << 26) /
                                            (gCLI_mmwave_freq_scale_factor * 1e9));

    /* Translate from KHz/us to number of [1 LSB = (gCLI_mmwave_freq_scale_factor * 1e6) * 900 /2^26 KHz/us]
     * units of mmwavelink format */
    chirpCfg.freqSlopeVar    = (uint16_t) ((float)atof(argv[5]) * (1U << 26) /
                                           ((gCLI_mmwave_freq_scale_factor * 1e6) * 900.0));

    /* Translate from us to [1 LSB = 10ns] units of mmwavelink format */
    chirpCfg.idleTimeVar     = (uint32_t)((float)atof (argv[6]) * 1000.0 / 10.0);

    /* Translate from us to [1 LSB = 10ns] units of mmwavelink format */
    chirpCfg.adcStartTimeVar = (uint32_t)((float)atof (argv[7]) * 1000.0 / 10.0);

    chirpCfg.txEnable        = atoi (argv[8]);

    /* Get the profile handle to which the chirp is to be added: */
    if (MMWave_getProfileHandle (gCLI.cfg.mmWaveHandle, chirpCfg.profileId,
                                 &profileHandle, &errCode) < 0)
    {
        /* Error: Unable to get the profile handle. Return the error code */
        return errCode;
    }

    /* Add the chirp to the profile */
    if (MMWave_addChirp (profileHandle, &chirpCfg, &errCode) == NULL)
    {
        /* Error: Unable to add the chirp. Return the error code. */
        return errCode;
    }
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the frame configuration command
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveFrameCfg (int32_t argc, char* argv[])
{
    rlFrameCfg_t    frameCfg;

    /* Sanity Check: Minimum argument check */
    if (argc != 9)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Sanity Check: Frame configuration is valid only for the Frame or
                     Advanced Frame Mode: */
    if (gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_FRAME)
    {
        CLI_write ("Error: Configuration is valid only if the DFE Output Mode is Chirp\n");
        return -1;
    }

    /* Initialize the frame configuration: */
    memset ((void *)&frameCfg, 0, sizeof(rlFrameCfg_t));

    /* Populate the frame configuration: */
    frameCfg.chirpStartIdx      = atoi (argv[1]);
    frameCfg.chirpEndIdx        = atoi (argv[2]);
    frameCfg.numLoops           = atoi (argv[3]);
    frameCfg.numFrames          = atoi (argv[4]);
    frameCfg.numAdcSamples      = atoi (argv[5]) * 2;
    frameCfg.framePeriodicity   = (uint32_t)((float)atof(argv[6]) * 1000000 / 5);
    frameCfg.triggerSelect      = atoi (argv[7]);
    frameCfg.frameTriggerDelay  = (uint32_t)((float)atof(argv[8]) * 1000000 / 5);

    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveControlCfg.u.frameCfg[0].frameCfg, (void *)&frameCfg, sizeof(rlFrameCfg_t));
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the advanced frame configuration command
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveAdvFrameCfg (int32_t argc, char* argv[])
{
    rlAdvFrameCfg_t  advFrameCfg;

    /* Sanity Check: Minimum argument check */
    if (argc != 7)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }
    
    /* Sanity Check: Frame configuration is valid only for the Frame or
                     Advanced Frame Mode: */
    if (gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_ADVANCED_FRAME)
    {
        CLI_write ("Error: Configuration is valid only if the DFE Output Mode is Advanced Frame\n");
        return -1;
    }

    /* Initialize the frame configuration: */
    memset ((void *)&advFrameCfg, 0, sizeof(rlAdvFrameCfg_t));

    /* Populate the frame configuration: */
    advFrameCfg.frameSeq.numOfSubFrames      = atoi (argv[1]);
    advFrameCfg.frameSeq.forceProfile        = atoi (argv[2]);
    advFrameCfg.frameSeq.numFrames           = atoi (argv[3]);
    advFrameCfg.frameSeq.triggerSelect       = atoi (argv[4]);
    advFrameCfg.frameSeq.frameTrigDelay      = (uint32_t)((float)atof(argv[5]) * 1000000 / 5);
    advFrameCfg.frameData.numSubFrames      = atoi (argv[6]);
    
    /* Save Configuration to use later */
    memcpy ((void *)&gCLIMMWaveControlCfg.u.advancedFrameCfg[0].frameCfg,
            (void *)&advFrameCfg, sizeof(rlAdvFrameCfg_t));
    return 0;
}


/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the subframe configuration command.
 *      Only valid when used in conjunction with the advanced frame configuration.
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveSubFrameCfg (int32_t argc, char* argv[])
{
    rlSubFrameCfg_t  subFrameCfg;
    uint8_t          subFrameNum;

    /* Sanity Check: Minimum argument check */
    if (argc != 11)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }
    
    /* Sanity Check: Sub Frame configuration is valid only for the Advanced Frame Mode: */
    if (gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_ADVANCED_FRAME)
    {
        CLI_write ("Error: Configuration is valid only if the DFE Output Mode is Advanced Frame\n");
        return -1;
    }

    /* Initialize the frame configuration: */
    memset ((void *)&subFrameCfg, 0, sizeof(rlSubFrameCfg_t));

    /* Populate the frame configuration: */
    subFrameNum                                  = (uint8_t)atoi (argv[1]);
    if (subFrameNum > gCLIMMWaveControlCfg.u.advancedFrameCfg[0].frameCfg.frameSeq.numOfSubFrames)
    {
        CLI_write ("Error: Invalid subframe number.\n");
        return -1;
    }
    subFrameCfg.forceProfileIdx     = atoi (argv[2]);
    subFrameCfg.chirpStartIdx       = atoi (argv[3]);
    subFrameCfg.numOfChirps         = atoi (argv[4]);
    subFrameCfg.numLoops            = atoi (argv[5]);
    subFrameCfg.burstPeriodicity    = (uint32_t)((float)atof(argv[6]) * 1000000 / 5);
    subFrameCfg.chirpStartIdxOffset = atoi (argv[7]);
    subFrameCfg.numOfBurst          = atoi (argv[8]);
    subFrameCfg.numOfBurstLoops     = atoi (argv[9]);
    subFrameCfg.subFramePeriodicity = (uint32_t)((float)atof(argv[10]) * 1000000 / 5);

    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveControlCfg.u.advancedFrameCfg[0].frameCfg.frameSeq.subFrameCfg[subFrameNum],
        (void *)&subFrameCfg, sizeof(rlSubFrameCfg_t));
    return 0;
}


/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the advanced Frame Data configuration command.
 *      Only valid when used in conjunction with the advanced frame configuration.
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
 
static int32_t CLI_MMWaveAdvFrameDataCfg (int32_t argc, char* argv[])
{
    rlSubFrameDataCfg_t  subFrameDataCfg;
    uint8_t          subFrameNum;

    /* Sanity Check: Minimum argument check */
    if (argc != 5)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }
    
    /* Sanity Check: Sub Frame configuration is valid only for the Advanced Frame Mode: */
    if (gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_ADVANCED_FRAME)
    {
        CLI_write ("Error: Configuration is valid only if the DFE Output Mode is Advanced Frame\n");
        return -1;
    }

    /* Initialize the frame configuration: */
    memset ((void *)&subFrameDataCfg, 0, sizeof(rlSubFrameDataCfg_t));

    /* Populate the frame configuration: */
    subFrameNum                                  = (uint8_t)atoi (argv[1]);
    if (subFrameNum > gCLIMMWaveControlCfg.u.advancedFrameCfg[0].frameCfg.frameData.numSubFrames)
    {
        CLI_write ("Error: Invalid subframe number.\n");
        return -1;
    }

    subFrameDataCfg.numAdcSamples = atoi (argv[2]) * 2 ;
    subFrameDataCfg.totalChirps   = atoi (argv[3]);
    subFrameDataCfg.numChirpsInDataPacket = atoi (argv[4]);

    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveControlCfg.u.advancedFrameCfg[0].frameCfg.frameData.subframeDataCfg[subFrameNum],
        (void *)&subFrameDataCfg, sizeof(rlSubFrameDataCfg_t));

    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the low power command
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveLowPowerCfg (int32_t argc, char* argv[])
{
    rlLowPowerModeCfg_t     lowPowerCfg;

    /* Sanity Check: Minimum argument check */
    if (argc != 3)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Initialize the channel configuration: */
    memset ((void *)&lowPowerCfg, 0, sizeof(rlLowPowerModeCfg_t));

    /* Populate the channel configuration: */
    lowPowerCfg.lpAdcMode     = atoi (argv[2]);

    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveOpenCfg.lowPowerMode, (void *)&lowPowerCfg, sizeof(rlLowPowerModeCfg_t));
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the continuous mode
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveContModeCfg (int32_t argc, char* argv[])
{
    MMWave_ContModeCfg *contCfg = &gCLIMMWaveControlCfg.u.continuousModeCfg[0];

    /* Sanity Check: Minimum argument check */
    if (argc != 10)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Sanity Check: Continuous configuration is valid only for the Continuous Mode: */
    if (gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_CONTINUOUS)
    {
        CLI_write ("Error: Configuration is valid only if the DFE Output Mode is Continuous\n");
        return -1;
    }

    /* Populate the configuration: */
    contCfg->cfg.startFreqConst        = (uint32_t) (atof(argv[1]) * (1U << 26) /
                                                     gCLI_mmwave_freq_scale_factor);
    contCfg->cfg.txOutPowerBackoffCode = (uint32_t) atoi (argv[2]);
    contCfg->cfg.txPhaseShifter        = (uint32_t) atoi (argv[3]);
    contCfg->cfg.digOutSampleRate      = (uint16_t) atoi (argv[4]);
    contCfg->cfg.hpfCornerFreq1        = (uint8_t)  atoi (argv[5]);
    contCfg->cfg.hpfCornerFreq2        = (uint8_t)  atoi (argv[6]);
    contCfg->cfg.rxGain                = (uint16_t) atoi (argv[7]);
    /*argv[8] is reserved*/
    contCfg->dataTransSize             = (uint16_t) atoi (argv[9]);
    return 0;
}


/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the LDO Bypass function .
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveSetLdoBypassConfig(int32_t argc, char *argv[])
{
    rlReturnVal_t retVal = 0;

    rlUInt8_t deviceMap = (rlUInt8_t)atoi(argv[1]);
    rlRfLdoBypassCfg_t rfLdoBypassCfgArgs = {0};

    /* Sanity Check: Minimum argument check */
    if (argc != 5)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }
    rfLdoBypassCfgArgs.ldoBypassEnable = (rlUInt16_t)atoi(argv[2]);
    rfLdoBypassCfgArgs.supplyMonIrDrop = (rlUInt8_t)atoi(argv[3]);
    rfLdoBypassCfgArgs.ioSupplyIndicator = (rlUInt8_t)atoi(argv[4]);

    retVal = rlRfSetLdoBypassConfig(deviceMap, &rfLdoBypassCfgArgs);
    return retVal;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the Apll Synth BW Config function .
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveApllSynthBwConfig(int32_t argc, char *argv[])
{
    rlReturnVal_t retVal = 0;

    rlUInt8_t deviceMap = (rlUInt8_t)atoi(argv[1]);
    rlRfApllSynthBwControl_t rfApllSynthBwCfgArgs = {0};

#ifdef SOC_AWR294X
    /* Sanity Check: Minimum argument check */
    if (argc != 9)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    rfApllSynthBwCfgArgs.synthIcpTrimVco1 = (rlUInt16_t)atoi(argv[2]);
    rfApllSynthBwCfgArgs.synthRzTrimVco1 = (rlUInt16_t)atoi(argv[3]);
    rfApllSynthBwCfgArgs.apllIcpTrim = (rlUInt16_t)atoi(argv[4]);
    rfApllSynthBwCfgArgs.apllRzTrimLpf = (rlUInt16_t)atoi(argv[5]);
    rfApllSynthBwCfgArgs.synthIcpTrimVco2 = (rlUInt16_t)atoi(argv[6]);
    rfApllSynthBwCfgArgs.apllRzTrimVco = (rlUInt16_t)atoi(argv[7]);
    rfApllSynthBwCfgArgs.synthRzTrimVco2 = (rlUInt16_t)atoi(argv[8]);

    retVal = rlRfApllSynthBwCtlConfig(deviceMap, &rfApllSynthBwCfgArgs);

#else
    /* Sanity Check: Minimum argument check */
    if (argc != 6)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    rfApllSynthBwCfgArgs.synthIcpTrim = (rlUInt16_t)atoi(argv[2]);
    rfApllSynthBwCfgArgs.synthRzTrim = (rlUInt16_t)atoi(argv[3]);
    rfApllSynthBwCfgArgs.apllIcpTrim = (rlUInt16_t)atoi(argv[4]);
    rfApllSynthBwCfgArgs.apllRzTrimLpf = (rlUInt16_t)atoi(argv[5]);

    retVal = rlRfApllSynthBwCtlConfig(deviceMap, &rfApllSynthBwCfgArgs);
#endif

    return retVal;
}

#ifdef SOC_AM273X
/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the Data Path Config function .
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveDataPathConfig(int32_t argc, char* argv[])
{
    /* Sanity Check: Minimum argument check */
    if (argc != 9)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    rlDevDataPathCfg_t dataPathCfgArgs = { 0 };
    dataPathCfgArgs.intfSel = (rlUInt8_t)atoi(argv[1]);
    dataPathCfgArgs.transferFmtPkt0 = (rlUInt8_t)atoi(argv[2]);
    dataPathCfgArgs.transferFmtPkt1 = (rlUInt8_t)atoi(argv[3]);
    dataPathCfgArgs.cqConfig = (rlUInt8_t)atoi(argv[4]);
    dataPathCfgArgs.cq0TransSize = (rlUInt8_t)atoi(argv[5]);
    dataPathCfgArgs.cq1TransSize = (rlUInt8_t)atoi(argv[6]);
    dataPathCfgArgs.cq2TransSize = (rlUInt8_t)atoi(argv[7]);
    /*(argv[8] - reserved to use later */
    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveOpenCfg.dataPathCfg, (void *)&dataPathCfgArgs, sizeof(rlDevDataPathCfg_t));

    return 0;
}
#endif

#ifdef SOC_AM273X
/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the HSI clock Config function .
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWave_hsiClockConfig(int32_t argc, char *argv[])
{
    rlDevHsiClk_t hsiClkArgs = {0};
    /* Sanity Check: Minimum argument check */
    if (argc != 3)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    hsiClkArgs.hsiClk = (rlUInt8_t)atoi(argv[1]);
    hsiClkArgs.reserved = (rlUInt8_t)atoi(argv[2]);

    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveOpenCfg.hsiClkCfg, (void *)&hsiClkArgs, sizeof(rlDevHsiClk_t));

    return 0;
}
#endif

#ifdef SOC_AM273X
/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the HSI Lane Config function .
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_hsiLaneConfig(int32_t argc, char *argv[])
{
    // CSI2 related config
    rlDevLaneEnable_t laneEnCfgArgs = {0};
    rlDevCsi2Cfg_t csi2LaneCfgArgs = {0};

    /* Sanity Check: Minimum argument check */
    if (argc != 13)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /*lane configuration*/
    laneEnCfgArgs.laneEn = (rlUInt8_t)atoi(argv[1]);
    laneEnCfgArgs.reserved = 0;

    /*CSI 2  lane configuration*/
    csi2LaneCfgArgs.lanePosPolSel = 0;

    csi2LaneCfgArgs.lanePosPolSel |= ((rlUInt8_t)atoi(argv[2]) << 0 | (rlUInt8_t)atoi(argv[4]) << 4U | (rlUInt8_t)atoi(argv[6]) << 8U | (rlUInt8_t)atoi(argv[8]) << 12U | (rlUInt8_t)atoi(argv[10]) << 16U);
    csi2LaneCfgArgs.lanePosPolSel |= ((rlUInt8_t)atoi(argv[3]) << 3 | (rlUInt8_t)atoi(argv[5]) << 7U | (rlUInt8_t)atoi(argv[7]) << 11U | (rlUInt8_t)atoi(argv[9]) << 15U | (rlUInt8_t)atoi(argv[11]) << 19U);
    csi2LaneCfgArgs.lineStartEndDis = (rlUInt8_t)atoi(argv[12]);
    csi2LaneCfgArgs.reserved1 = 0;

    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveOpenCfg.laneEnCfg, (void *)&laneEnCfgArgs, sizeof(rlDevLaneEnable_t));
    memcpy((void *)&gCLIMMWaveOpenCfg.csi2Cfg, (void *)&csi2LaneCfgArgs, sizeof(rlDevCsi2Cfg_t));

    printf("\n gCLIMMWaveOpenCfg.frontEndCfg.csi2Cfg.lanePosPolSel = 0x%x ", gCLIMMWaveOpenCfg.csi2Cfg.lanePosPolSel);

    return 0;
}
#endif

#ifdef SOC_AM273X
/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the data path clock Config function .
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_dataPathClkCfg(int32_t argc, char *argv[])
{
    // CSI2 related config
    rlDevDataPathClkCfg_t dataPathClkCfg = {0};

    /* Sanity Check: Minimum argument check */
    if (argc != 3)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }
    dataPathClkCfg.laneClkCfg = (rlUInt8_t)atoi(argv[1]); // DDR Clock
    dataPathClkCfg.dataRate = (rlUInt8_t)atoi(argv[2]);   // 600Mbps
    dataPathClkCfg.reserved = 0;

    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveOpenCfg.dataPathClkCfg, (void *)&dataPathClkCfg, sizeof(rlDevDataPathClkCfg_t));

    return 0;
}
#endif


#ifdef SOC_AM273X
/**
 *  @b Description
 *  @n
 *      This is the CLI command Handler for the data format configuration.
 *
 *  @param[in]  argc
 *      Number of detected arguments
 *  @param[in] argv
 *      Detected arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      0   -   Success
 *  @retval
 *      -1  -   Setting of the dataFormatConfig failed.
 */
static int32_t CLI_dataFmtConfig(int32_t argc, char *argv[])
{

    /* Sanity Check: Minimum argument check */
    if (argc != 3)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Save Configuration to use later */
    gCLIMMWaveOpenCfg.chInterleave = (rlUInt8_t)atoi(argv[1]);
    gCLIMMWaveOpenCfg.iqSwapSel = (rlUInt8_t)atoi(argv[2]);

    return 0;
}
#endif

#ifdef ENABLE_TEST_SOURCE
/**
 *  @b Description
 *  @n
 *      This is the CLI command Handler for the TEST SOURCE configuration. 
 *
 *  @param[in]  argc
 *      Number of detected arguments
 *  @param[in] argv
 *      Detected arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      0   -   Success
 *  @retval
 *      -1  -   Setting of the testSourceConfig failed.
 */
static int32_t CLI_testSourceConfig(int32_t argc, char* argv[])
{
    /* Similar to DFP - hardcoded the values */
    rlTestSource_t testSrcCfg = { 0 };  

    testSrcCfg.testObj[0].posX = 0;

    testSrcCfg.testObj[0].posY = 500;
    testSrcCfg.testObj[0].posZ = 0;

    testSrcCfg.testObj[0].velX = 0;
    testSrcCfg.testObj[0].velY = 0;
    testSrcCfg.testObj[0].velZ = 0;

    testSrcCfg.testObj[0].posXMin = -32700;
    testSrcCfg.testObj[0].posYMin = 0;
    testSrcCfg.testObj[0].posZMin = -32700;

    testSrcCfg.testObj[0].posXMax = 32700;
    testSrcCfg.testObj[0].posYMax = 32700;
    testSrcCfg.testObj[0].posZMax = 32700;

    testSrcCfg.testObj[0].sigLvl = 150;

    testSrcCfg.testObj[1].posX = 0;
    testSrcCfg.testObj[1].posY = 32700;
    testSrcCfg.testObj[1].posZ = 0;

    testSrcCfg.testObj[1].velX = 0;
    testSrcCfg.testObj[1].velY = 0;
    testSrcCfg.testObj[1].velZ = 0;

    testSrcCfg.testObj[1].posXMin = -32700;
    testSrcCfg.testObj[1].posYMin = 0;
    testSrcCfg.testObj[1].posZMin = -32700;

    testSrcCfg.testObj[1].posXMax = 32700;
    testSrcCfg.testObj[1].posYMax = 32700;
    testSrcCfg.testObj[1].posZMax = 32700;

    testSrcCfg.testObj[1].sigLvl = 948;

    testSrcCfg.rxAntPos[0].antPosX = 0;
    testSrcCfg.rxAntPos[0].antPosZ = 0;
    testSrcCfg.rxAntPos[1].antPosX = 32;
    testSrcCfg.rxAntPos[1].antPosZ = 0;
    testSrcCfg.rxAntPos[2].antPosX = 64;
    testSrcCfg.rxAntPos[2].antPosZ = 0;
    testSrcCfg.rxAntPos[3].antPosX = 96;
    testSrcCfg.rxAntPos[3].antPosZ = 0;

    testSrcCfg.txAntPos[0].antPosX = 0;
    testSrcCfg.txAntPos[0].antPosZ = 0;
    testSrcCfg.txAntPos[1].antPosX = 0;
    testSrcCfg.txAntPos[1].antPosZ = 0;
    testSrcCfg.txAntPos[2].antPosX = 0;
    testSrcCfg.txAntPos[2].antPosZ = 0;

    testSrcCfg.miscFunCtrl = 0;
 
    /* Save Configuration to use later */
    memcpy((void *)&gCLIMMWaveOpenCfg.frontEndCfg.testSourceConfig, (void *)&testSrcCfg, sizeof(rlTestSource_t));
    return 0;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI command Handler for enabling/disabling TEST SOURCE .
 *
 *  @param[in]  argc
 *      Number of detected arguments
 *  @param[in] argv
 *      Detected arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      0   -   Success
 *  @retval
 *      -1  -   Enabling/Disabling of the TEST SOURCE failed.
 */
static int32_t CLI_testSourceEnable(int32_t argc, char *argv[])
{
    if (argc != 2)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }
    gCLIMMWaveOpenCfg.frontEndCfg.testSourceEnable.tsEnable = (rlUInt8_t)atoi(argv[1]);
    gCLIMMWaveOpenCfg.frontEndCfg.testSourceEnable.reserved = 0;
}
#endif


#if CLI_ADDITIONAL_COMMANDS
/**
 *  @b Description
 *  @n
 *      This is the CLI command Handler for setting the async direction.
 *
 *  @param[in]  argc
 *      Number of detected arguments
 *  @param[in] argv
 *      Detected arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      0   -   Success
 *  @retval
 *      -1  -   Setting of the async direction command failed.
 */
static int32_t CLI_setAsyncEventDir(int32_t argc, char *argv[])
{
    rlReturnVal_t retVal = 0;
    rlUInt8_t deviceMap = (rlUInt8_t)atoi(argv[1]);
    rlRfDevCfg_t rfDevCfg = {0x0};

    /* Sanity Check: Minimum argument check */
    if (argc != 7)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* set global and monitoring async event direction to Host */
    /* Set the CRC type of Async event received from radarSS */

    rfDevCfg.aeDirection = (rlUInt8_t)atoi(argv[2]);
    rfDevCfg.aeControl = (rlUInt8_t)atoi(argv[3]);
    rfDevCfg.bssAnaControl = (rlUInt8_t)atoi(argv[4]);
    rfDevCfg.bssDigCtrl = (rlUInt8_t)atoi(argv[5]);
    rfDevCfg.aeCrcConfig = (rlUInt8_t)atoi(argv[6]);

    retVal = rlRfSetDeviceCfg(deviceMap, &rfDevCfg);
    if (retVal != RL_RET_CODE_OK)
    {
        printf("rlRfSetDeviceCfg failed for deviceMap %u with error code %d\n\n",
               deviceMap, retVal);
        return -1;
    }
    else
    {
        printf("rlRfSetDeviceCfg success for deviceMap %u\n\n", deviceMap);
    }
    return retVal;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI command Handler for the setting Miscellaneous configuration.
 *
 *  @param[in]  argc
 *      Number of detected arguments
 *  @param[in] argv
 *      Detected arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      0   -   Success
 *  @retval
 *      -1  -   Setting of the MiscConfig failed.
 */
static int32_t CLI_setMiscConfig(int32_t argc, char *argv[])
{
    rlReturnVal_t retVal = 0;
    rlUInt8_t deviceMap = (rlUInt8_t)atoi(argv[1]);
    rlRfMiscConf_t MiscCfg = {0};

    /* Sanity Check: Minimum argument check */
    if (argc != 3)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }
    MiscCfg.miscCtl = (rlUInt8_t)atoi(argv[2]);

    retVal = rlRfSetMiscConfig(deviceMap, &MiscCfg);
    if (retVal != RL_RET_CODE_OK)
    {
        printf("rlRfSetMiscConfig failed for deviceMap %u with error code %d\n\n",
               deviceMap, retVal);
        return -1;
    }
    else
    {
        printf("rlRfSetMiscConfig success for deviceMap %u\n\n", deviceMap);
    }
    return retVal;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI command Handler for gpADC measurement config.
 *
 *  @param[in]  argc
 *      Number of detected arguments
 *  @param[in] argv
 *      Detected arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      0   -   Success
 *  @retval
 *      -1  -   Setting of the gpADC config failed.
 */
static int32_t CLI_gpadcMeasConfig(int32_t argc, char *argv[])
{
    rlReturnVal_t retVal = 0;

    rlUInt8_t deviceMap = (rlUInt8_t)atoi(argv[1]);
    rlGpAdcCfg_t gpadcCfg = {0};
    rlUInt8_t sampleCnt = 0;

    /* Sanity Check: Minimum argument check */
    if (argc != 5)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    gpadcCfg.enable = (rlUInt8_t)atoi(argv[2]);
    gpadcCfg.bufferEnable = (rlUInt8_t)atoi(argv[3]);
    sampleCnt = (rlUInt8_t)atoi(argv[4]);
    gpadcCfg.numOfSamples[0].sampleCnt = sampleCnt;
    gpadcCfg.numOfSamples[1].sampleCnt = sampleCnt;
    gpadcCfg.numOfSamples[2].sampleCnt = sampleCnt;
    gpadcCfg.numOfSamples[3].sampleCnt = sampleCnt;
    gpadcCfg.numOfSamples[4].sampleCnt = sampleCnt;
    gpadcCfg.numOfSamples[5].sampleCnt = sampleCnt;
    // gpadcCfg.numOfSamples[6].sampleCnt = sampleCnt;

    retVal = rlSetGpAdcConfig(deviceMap, &gpadcCfg);

    if (retVal != RL_RET_CODE_OK)
    {
        printf("rlRfSetDeviceCfg failed for deviceMap %u with error code %d\n\n",
               deviceMap, retVal);
        return -1;
    }
    else
    {
        printf("rlRfSetDeviceCfg success for deviceMap %u\n\n", deviceMap);

#if 0
    rlUInt32_t timeOutCnt = 0;
    if (retVal == 0)
    {
      while (gcli_bGpadcDataRcv == 0U)
      {
        osiSleep(1); /*Sleep 1 msec*/
        timeOutCnt++;
        if (timeOutCnt > CLI_API_RF_INIT_TIMEOUT)
        {
          retVal = RL_RET_CODE_RESP_TIMEOUT;
          break;
        }
      }
#endif
    }
    return retVal;
}

  /**
    *  @b Description
    *  @n
    *      This is the CLI command Handler for power off.
    *
    *  @param[in]  argc
    *      Number of detected arguments
    *  @param[in] argv
    *      Detected arguments
    *
    *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
    *
    *  @retval
    *      0   -   Success
    *  @retval
    *      -1  -   Power Off failed.
    */

static int32_t CLI_powerOff(int32_t argc, char *argv[])
{
    rlReturnVal_t retVal = 0;

    /* Sanity Check: Minimum argument check */
    if (argc != 1)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }
#if 0
    retVal = rlDevicePowerOff();
    if (retVal != RL_RET_CODE_OK)
    {
      printf("rlDevicePowerOff failed with error code %d\n\n", retVal);
      return -1;
    }
    else
    {
      printf("rlDevicePowerOff success \n\n");
    }
#endif
    return retVal;
}

/**
 *  @b Description
 *  @n
 *      This is the CLI command Handler for programming the Filter Config.
 *
 *  @param[in]  argc
 *      Number of detected arguments
 *  @param[in] argv
 *      Detected arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      0   -   Success
 *  @retval
 *      -1  -   Power Off failed.
 */
// deviceMap profileId coeffStartIdx progFiltLen progFiltFreqShift
static int32_t CLI_progFiltConfig(int32_t argc, char *argv[])
{
    rlReturnVal_t retVal = 0;
    rlUInt8_t deviceMap = (rlUInt8_t)atoi(argv[1]);
    rlRfProgFiltConf_t progFiltCnfgArgs = {0};

    /* Sanity Check: Minimum argument check */
    if (argc != 6)
    {
        CLI_write("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    progFiltCnfgArgs.profileId = (rlUInt8_t)atoi(argv[2]);
    progFiltCnfgArgs.coeffStartIdx = (rlUInt8_t)atoi(argv[3]);
    progFiltCnfgArgs.progFiltLen = (rlUInt8_t)atoi(argv[4]);
    progFiltCnfgArgs.progFiltFreqShift = (rlUInt8_t)atoi(argv[5]);

    printf("Calling rlRfSetProgFiltConfig with \ncoeffStartIdx[%d]\nprogFiltLen[%d] GHz\nprogFiltFreqShift[%d] MHz/uS \n\n",
           progFiltCnfgArgs.coeffStartIdx, progFiltCnfgArgs.progFiltLen, progFiltCnfgArgs.progFiltFreqShift);

    retVal = rlRfSetProgFiltConfig(deviceMap, &progFiltCnfgArgs);
    if (retVal != RL_RET_CODE_OK)
    {
        printf("rlRfSetProgFiltConfig failed with error code %d\n\n", retVal);
        return -1;
    }
    else
    {
        printf("rlRfSetProgFiltConfig success \n\n");
    }

    return retVal;
}
#endif //CLI_ADDITIONAL_COMMANDS

/**
 *  @b Description
 *  @n
 *      This is the CLI Handler for the BPM configuration.
 *
 *  @param[in] argc
 *      Number of arguments
 *  @param[in] argv
 *      Arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
static int32_t CLI_MMWaveBPMCfgAdvanced (int32_t argc, char* argv[])
{   
    rlBpmChirpCfg_t         bpmChirpCfg;
    int32_t                 errCode;
       
    /* Sanity Check: Minimum argument check */
    if (argc != 4)
    {
        CLI_write ("Error: Invalid usage of the CLI command\n");
        return -1;
    }

    /* Sanity Check: BPM Chirp configuration is valid only for the Frame or
                     Advanced Frame Mode: */
    if ((gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_FRAME) &&
        (gCLIMMWaveControlCfg.dfeDataOutputMode != MMWave_DFEDataOutputMode_ADVANCED_FRAME))
    {
        CLI_write ("Error: BPM Configuration is valid only if the DFE Output Mode is frame or advanced frame\n");
        return -1;
    }

    /* Initialize the chirp configuration: */
    memset ((void *)&bpmChirpCfg, 0, sizeof(rlBpmChirpCfg_t));

    /* Populate the chirp configuration: */
    bpmChirpCfg.chirpStartIdx   = atoi (argv[1]);
    bpmChirpCfg.chirpEndIdx     = atoi (argv[2]);
    bpmChirpCfg.constBpmVal     = atoi (argv[3]);
   
    /* Add the BPM chirp configuration to the list */
    if (MMWave_addBpmChirp (gCLI.cfg.mmWaveHandle, &bpmChirpCfg, &errCode) == NULL)
    {
        /* Error: Unable to add the BPM configuration. Return the error code. */
        return errCode;
    }

    return 0;
}


/**
 *  @b Description
 *  @n
 *      This is the mmWave extension initialization API
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t CLI_MMWaveExtensionInit(CLI_Cfg* ptrCLICfg)
{
#if 0
#ifndef SOC_AM273X
  int32_t         errCode = 0 ;
#endif
#endif
    /* Sanity Check: We need the mmWave handle to work. */
    if (ptrCLICfg->mmWaveHandle == NULL)
    {
        return -1;
    }

    /* Initialize the mmWave control configuration: */
    memset ((void *)&gCLIMMWaveControlCfg, 0, sizeof(MMWave_CtrlCfg));
#if defined(SOC_AM273X) || defined(SOC_AWR294X)
    gCLI_mmwave_freq_scale_factor = 3.6; 
#endif
#if 0
//#else
    gCLI_mmwave_freq_scale_factor = SOC_getDeviceRFFreqScaleFactor(ptrCLICfg->socHandle, &errCode);
 
    if(errCode < 0)
    {
        return -1;
    }
//#endif
#endif
    return 0;
}



/**
 *  @b Description
 *  @n
 *      This is the mmWave extension handler which executes mmWave extension
 *      commands. This is invoked by the main CLI wrapper only if the extension
 *      was enabled.
 *
 *  @param[in]  argc
 *      Number of detected arguments
 *  @param[in] argv
 *      Detected arguments
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      0   -   Matching mmWave extension command found
 *  @retval
 *      -1  -   No Matching mmWave extension command
 */
int32_t CLI_MMWaveExtensionHandler(int32_t argc, char* argv[])
{
    CLI_CmdTableEntry*  ptrCLICommandEntry;
    int32_t             cliStatus;
    int32_t             retVal = 0;

    /* Get the pointer to the mmWave extension table */
    ptrCLICommandEntry = &gCLIMMWaveExtensionTable[0];

    /* Cycle through all the registered externsion CLI commands: */
    while (ptrCLICommandEntry->cmdHandlerFxn != NULL)
    {
        /* Do we have a match? */
        if (strcmp(ptrCLICommandEntry->cmd, argv[0]) == 0)
        {
            /* YES: Pass this to the CLI registered function */
            cliStatus = ptrCLICommandEntry->cmdHandlerFxn (argc, argv);
            if (cliStatus == 0)
            {
                /* Successfully executed the CLI command: */
                CLI_write ("Done\r\n");
            }
            else
            {
                /* Error: The CLI command failed to execute */
                CLI_write ("Error %d\r\n", cliStatus);
            }
            break;
        }

        /* Get the next entry: */
        ptrCLICommandEntry++;
    }

    /* Was this a valid CLI command? */
    if (ptrCLICommandEntry->cmdHandlerFxn == NULL)
    {
        /* NO: The command was not a valid CLI mmWave extension command. Setup
         * the return value correctly. */
        retVal = -1;
    }
    return retVal;
}


/**
 *  @b Description
 *  @n
 *      This is the mmWave extension handler which is invoked by the
 *      CLI Help command handler only if the extension was enabled.
 *
 *  \ingroup CLI_UTIL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Not applicable
 */
void CLI_MMWaveExtensionHelp(void)
{
    CLI_CmdTableEntry*  ptrCLICommandEntry;

    /* Get the pointer to the mmWave extension table */
    ptrCLICommandEntry = &gCLIMMWaveExtensionTable[0];

    /* Display the banner: */
    CLI_write ("****************************************************\n");
    CLI_write ("mmWave Extension Help\n");
    CLI_write ("****************************************************\n");

    /* Cycle through all the registered externsion CLI commands: */
    while (ptrCLICommandEntry->cmdHandlerFxn != NULL)
    {
        /* Display the help string*/
        CLI_write ("%s: %s\n",
                    ptrCLICommandEntry->cmd,
                   (ptrCLICommandEntry->helpString == NULL) ?
                    "No help available" :
                    ptrCLICommandEntry->helpString);

        /* Get the next entry: */
        ptrCLICommandEntry++;
    }
    return;
}

/**
 *  @b Description
 *  @n
 *      This is an API provided by the CLI mmWave extension handler to get
 *      the mmWave control configuration.
 *
 *  @param[out]  ptrCtrlCfg
 *      Pointer to the control configuration populated by the API
 *
 *  \ingroup CLI_UTIL_EXTERNAL_FUNCTION
 *
 *  @retval
 *      Not applicable
 */
void CLI_getMMWaveExtensionConfig(MMWave_CtrlCfg* ptrCtrlCfg)
{
    memcpy ((void*)ptrCtrlCfg, (void*)&gCLIMMWaveControlCfg, sizeof(MMWave_CtrlCfg));
    return;
}

/**
 *  @b Description
 *  @n
 *      This is an API provided by the CLI mmWave extension handler to get
 *      the mmWave control configuration.
 *
 *  @param[out]  ptrOpenCfg
 *      Pointer to the open configuration populated by the API
 *
 *  \ingroup CLI_UTIL_EXTERNAL_FUNCTION
 *
 *  @retval
 *      Not applicable
 */
void CLI_getMMWaveExtensionOpenConfig(MMWave_OpenCfg* ptrOpenCfg)
{
    memcpy ((void*)ptrOpenCfg, (void*)&gCLIMMWaveOpenCfg, sizeof(MMWave_OpenCfg));
    return;
}
