/*
 * Copyright (C) 2023 Texas Instruments Incorporated
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 *   Redistributions of source code must retain the above copyright
 *   notice, this list of conditions and the following disclaimer.
 *
 *   Redistributions in binary form must reproduce the above copyright
 *   notice, this list of conditions and the following disclaimer in the
 *   documentation and/or other materials provided with the
 *   distribution.
 *
 *   Neither the name of Texas Instruments Incorporated nor the names of
 *   its contributors may be used to endorse or promote products derived
 *   from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#ifndef MMW_CLI_H
#define MMW_CLI_H

#ifdef __cplusplus
extern "C" {
#endif

/* mmWave SDK Include Files: */
#include <control/mmwave/mmwave.h>
#include <drivers/uart.h>
#include <datapath/dpu/doaproc/v0/doaproc.h>
#include <drivers/soc.h>
#include "ti_drivers_config.h"
#include "FreeRTOS.h"
#include "task.h"

/**************************************************************************
 ************************* CLI Module Definitions *************************
 **************************************************************************/

#define     CLI_MAX_CMD         32

#define     CLI_MAX_ARGS        40

/* These defines need to move to common files. */
#define MMWAVE_SDK_VERSION_BUILD  1
#define MMWAVE_SDK_VERSION_BUGFIX 0
#define MMWAVE_SDK_VERSION_MINOR  4
#define MMWAVE_SDK_VERSION_MAJOR  5

/**************************************************************************
 ************************** CLI Data Structures ***************************
 **************************************************************************/

typedef void*   CLI_Handle;

/**
 * @brief   CLI command handler:
 *
 *  @param[in]  argc
 *      Number of arguments
 *  @param[in]  argv
 *      Pointer to the arguments
 *
 *  @retval
 *      Success     - 0
 *  @retval
 *      Error       - <0
 */
typedef int32_t (*CLI_CmdHandler)(int32_t argc, char* argv[]);

typedef struct CLI_CmdTableEntry_t
{
    /**
     * @brief   Command string
     */
    char*               cmd;

    /**
     * @brief   CLI Command Help string
     */
    char*               helpString;

    /**
     * @brief   Command Handler to be executed
     */
    CLI_CmdHandler      cmdHandlerFxn;
}CLI_CmdTableEntry;

typedef struct CLI_Cfg_t
{
    /**
     * @brief   CLI Prompt string (if any to be displayed)
     */
    char*               cliPrompt;

    /**
     * @brief   Optional banner string if any to be displayed on startup of the CLI
     */
    char*               cliBanner;

    /**
     * @brief   UART Handle used by the CLI
     */
    UART_Handle         UartHandle;

    /**
     * @brief   The CLI has an mmWave extension which can be enabled by this
     * field. The extension supports the well define mmWave link CLI command(s)
     * In order to use the extension the application should have initialized
     * and setup the mmWave.
     */
    uint8_t             enableMMWaveExtension;

    /**
     * @brief   The mmWave control handle which needs to be specified if
     * the mmWave extensions are being used. The CLI Utility works only
     * in the FULL configuration mode. If the handle is opened in
     * MINIMAL configuration mode the CLI mmWave extension will fail
     */
    MMWave_Handle       mmWaveHandle;

    /**
     * @brief   Task Priority: The CLI executes in the context of a task
     * which executes with this priority
     */
    uint8_t             taskPriority;

    /**
     * @brief   Flag which determines if the CLI Write should use the UART
     * in polled or blocking mode.
     */
    bool                usePolledMode;

    /**
     * @brief   Flag which determines if the CLI should override the platform
     * string reported in @ref CLI_MMWaveVersion.
     */
    bool                overridePlatform;

    /**
     * @brief   Optional platform string to be used in @ref CLI_MMWaveVersion
     */
    char*               overridePlatformString;

    /**
     * @brief   This is the table which specifies the supported CLI commands
     */
    CLI_CmdTableEntry   tableEntry[CLI_MAX_CMD];
}CLI_Cfg;

typedef struct CLI_GuiMonSel_t
{
    /*! @brief   Send list of detected objects (see @ref MmwDemo_detectedObj_t) */
    uint8_t        pointCloud;

    /*! @brief   Send Range-Doppler Features array  */
    uint8_t        RDFeatures;

    /*! @brief   Send list of detected objects (see @ref MmwDemo_detectedObj_t) in spherical coordinates */
    uint8_t        pointCloudSpherical;

    /*! @brief   Send stats */
    uint8_t        statsInfo;

} CLI_GuiMonSel;

typedef struct CLI_sigProcChainCfg_t
{
    /*! @brief  Azimuth FFT size */
    uint16_t    azimuthFftSize;

    /*! @brief  Elevation FFT size */
    uint16_t    elevationFftSize;

    /*! @brief  Motion detection mode: 1 - Major motion detection only,
     *                                  2 - Minor motion detection only */
    uint16_t    motDetMode;

    /*! @brief  MINIMUM_RANGE_BINS under consideration for gesture demo (to choose range bins above a certain value - for selecting distant region of interest) */
    uint16_t    minNumRangeBins;

    /*! @brief  MAXIMUM_RANGE_BINS under consideration for gesture demo  */
    uint16_t    maxNumRangeBins;

    /*! @brief  minimum distance (in meters) under consideration for gesture demo */
    float    minDist;
    
    /*! @brief  maximum distance (in meters) under consideration for gesture demo */
    float    maxDist;

    /*! @brief  MAX_NUM_POINTS of points based on which AoA Processing is to be done  */
    uint16_t    maxNumPoints;

    /*! @brief  Number of frames across which the chirps are collected for Minor motion detection */
    uint16_t    numFrmPerMinorMotProc;

    /*! @brief  Number of Doppler chirps per frame used for minor motion detection  */
    uint16_t    numMinorMotionChirpsPerFrame;

    /*! @brief  Number of frames to be skipped to form major motion radar cube  */
    uint8_t    isZeroDopplerRemovedMajorMot;

} CLI_sigProcChainCfg;

typedef struct CLI_MCB_t
{
    /**
     * @brief   Configuration which was used to configure the CLI module
     */
    CLI_Cfg         cfg;

    /**
     * @brief   This is the number of CLI commands which have been added to the module
     */
    uint32_t        numCLICommands;

    /**
     * @brief   CLI Task Handle:
     */
    TaskHandle_t     cliTaskHandle;

    /**
     * @brief   CLI BYTask Semaphore Handle:
     */
    SemaphoreP_Object cliBypasssemaphoreObj;
}CLI_MCB;

typedef struct CLI_presenceDetectCfg_t
{
    /*! @brief  To enable presence detect mode or not. (2-presence detect test mode (for setting the apt threshold), 1-presence detect enabled, 0-presence detect not enabled) */
    uint8_t    presenceDetectMode;

    /*! @brief  Empirical threshold based on which presence detection is done  */
    uint32_t    thresholdRange;

    /*! @brief  burst periodicity (in uS) between two chirps in presence detect mode  */
    float      burst_period;

    /*! @brief  time (in secs) after which switch to presence mode is enabled when no gesture is done for "timeToPresence"  */
    uint16_t   timeToPresence;
} CLI_presenceDetectCfg;

typedef struct {
    /*
     * @brief threshold dopAverageSink must be less than to be considered a good step
     */
    float dopAveNegThreshold;

    /*
     * @brief threshold dopAveragePeak must be greater than to be considered a good step
     */
    float dopAvePosThreshold;

    /*
     * @brief amount greater than energy val baseline energy val peaks must be to pass threshold
     */
    float energyValThresholdOffset;

    /*
     * @brief standard deviation of energy val analysis points must be less than this threshold for stable energy val
     */
    float energyValVariationThreshold;

    /*
     * @brief minor motion points with x value below this are ignored
     */
    float xLowThreshold;

    /*
     * @brief minor motion points with x value above this are ignored
     */
    float xHighThreshold;

    /*
     * @brief minor motion points with y value below this are ignored
     */
    float yLowThreshold;

    /*
     * @brief minor motion points with y value above this are ignored
     */
    float yHighThreshold;

    /*
     * @brief minor motion points with x value below this are considered steps to the front
     */
    float xLowThresholdBins;

    /*
     * @brief minor motion points with x value above this are considered steps behind
     */
    float xHighThresholdBins;

    /*
     * @brief minor motion points with y value below this are considered steps to the right
     */
    float yLowThresholdBins;

    /*
     * @brief minor motion points with y value above this are considered steps to the left
     */
    float yHighThresholdBins;

    /*
     * @brief minimum step length (in seconds) to be considered valid
     */
    float minStepLength;

    /*
     * @brief maximum step length (in seconds) to be considered valid
     */
    float maxStepLength;

    /*
     * @brief number of minor motion points to have in buffer (calculated from max step length)
     */
    uint32_t minorMotionAnalysisPoints;

    /*
     * @brief minimum number of frames between first and second energy_val peak (calculated from minimum step length)
     */
    uint32_t peakGapFrames;
} CLI_SOSOClassifierCfg;

typedef struct {
    /*
     * @brief distance TX antenna is from ground in meters
     */
    float groundDistance;

    /*
     * @brief distance TX antenna is from closest point of detection area along the ground
     */
    float closestDistance;

    /*
     * @brief distance TX antenna is from farthest point of detection area
     */
    float farthestDistance;
} CLI_TestSetupCfg;

/**************************************************************************
 *************************** Extern Definitions ***************************
 **************************************************************************/
int32_t CLI_open (CLI_Cfg* ptrCLICfg);
void    CLI_write (const char* format, ...);
int32_t CLI_close (void);
int32_t CLI_readLine(UART_Handle uartHandle, char *lineBuf, uint32_t bufSize);
void    CLI_getMMWaveExtensionConfig(MMWave_CtrlCfg* ptrCtrlCfg);
void    CLI_getMMWaveExtensionOpenConfig(MMWave_OpenCfg* ptrOpenCfg);
void    CLI_init (uint8_t taskPriority);

extern float gSocClk;

#ifdef __cplusplus
}
#endif

#endif /* MMW_CLI_H */
