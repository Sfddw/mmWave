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

#ifndef MMW_CLI_H
#define MMW_CLI_H

#ifdef __cplusplus
extern "C"
{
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

#define CLI_MAX_CMD 32

#define CLI_MAX_ARGS 40

/* These defines need to move to common files. */
#define MMWAVE_SDK_VERSION_BUILD  0
#define MMWAVE_SDK_VERSION_BUGFIX 0
#define MMWAVE_SDK_VERSION_MINOR  5
#define MMWAVE_SDK_VERSION_MAJOR  5

    /**************************************************************************
     ************************** CLI Data Structures ***************************
     **************************************************************************/

    typedef void *CLI_Handle;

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
    typedef int32_t (*CLI_CmdHandler)(int32_t argc, char *argv[]);

    typedef struct CLI_CmdTableEntry_t
    {
        /**
         * @brief   Command string
         */
        char *cmd;

        /**
         * @brief   CLI Command Help string
         */
        char *helpString;

        /**
         * @brief   Command Handler to be executed
         */
        CLI_CmdHandler cmdHandlerFxn;
    } CLI_CmdTableEntry;

    typedef struct CLI_Cfg_t
    {
        /**
         * @brief   CLI Prompt string (if any to be displayed)
         */
        char *cliPrompt;

        /**
         * @brief   Optional banner string if any to be displayed on startup of the CLI
         */
        char *cliBanner;

        /**
         * @brief   UART Handle used by the CLI
         */
        UART_Handle UartHandle;

        /**
         * @brief   The CLI has an mmWave extension which can be enabled by this
         * field. The extension supports the well define mmWave link CLI command(s)
         * In order to use the extension the application should have initialized
         * and setup the mmWave.
         */
        uint8_t enableMMWaveExtension;

        /**
         * @brief   The mmWave control handle which needs to be specified if
         * the mmWave extensions are being used. The CLI Utility works only
         * in the FULL configuration mode. If the handle is opened in
         * MINIMAL configuration mode the CLI mmWave extension will fail
         */
        MMWave_Handle mmWaveHandle;

        /**
         * @brief   Task Priority: The CLI executes in the context of a task
         * which executes with this priority
         */
        uint8_t taskPriority;

        /**
         * @brief   Flag which determines if the CLI Write should use the UART
         * in polled or blocking mode.
         */
        bool usePolledMode;

        /**
         * @brief   Flag which determines if the CLI should override the platform
         * string reported in @ref CLI_MMWaveVersion.
         */
        bool overridePlatform;

        /**
         * @brief   Optional platform string to be used in @ref CLI_MMWaveVersion
         */
        char *overridePlatformString;

        /**
         * @brief   This is the table which specifies the supported CLI commands
         */
        CLI_CmdTableEntry tableEntry[CLI_MAX_CMD];
    } CLI_Cfg;

    typedef struct CLI_GuiMonSel_t
    {
        /*! @brief   Send list of detected objects (see @ref MmwDemo_detectedObj_t) */
        uint8_t pointCloud;

        /*! @brief   Send Range-Doppler Features array  */
        uint8_t RDFeatures;

        /*! @brief   Send list of detected objects (see @ref MmwDemo_detectedObj_t) in spherical coordinates */
        uint8_t pointCloudSpherical;

        /*! @brief   Send stats */
        uint8_t statsInfo;

    } CLI_GuiMonSel;

    typedef struct CLI_sigProcChainCfg_t
    {
        /*! @brief  Azimuth FFT size */
        uint16_t azimuthFftSize;

        /*! @brief  Elevation FFT size */
        uint16_t elevationFftSize;

        /*! @brief  Motion detection mode: 1 - Major motion detection only,
         *                                  2 - Minor motion detection only */
        uint16_t motDetMode;

        /*! @brief  MINIMUM_RANGE_BINS under consideration for gesture demo (to choose range bins above a certain value - for selecting distant region of interest) */
        uint16_t minNumRangeBins;

        /*! @brief  MAXIMUM_RANGE_BINS under consideration for gesture demo  */
        uint16_t maxNumRangeBins;

        /*! @brief  minimum distance (in meters) under consideration for gesture demo */
        float minDist;

        /*! @brief  maximum distance (in meters) under consideration for gesture demo */
        float maxDist;

        /*! @brief  MAX_NUM_POINTS of points based on which AoA Processing is to be done  */
        uint16_t maxNumPoints;

        /*! @brief  Number of frames across which the chirps are collected for Minor motion detection */
        uint16_t numFrmPerMinorMotProc;

        /*! @brief  Number of Doppler chirps per frame used for minor motion detection  */
        uint16_t numMinorMotionChirpsPerFrame;

        /*! @brief  Number of frames to be skipped to form major motion radar cube  */
        uint8_t isZeroDopplerRemovedMajorMot;

    } CLI_sigProcChainCfg;

    typedef struct CLI_MCB_t
    {
        /**
         * @brief   Configuration which was used to configure the CLI module
         */
        CLI_Cfg cfg;

        /**
         * @brief   This is the number of CLI commands which have been added to the module
         */
        uint32_t numCLICommands;

        /**
         * @brief   CLI Task Handle:
         */
        TaskHandle_t cliTaskHandle;

        /**
         * @brief   CLI BYTask Semaphore Handle:
         */
        SemaphoreP_Object cliBypasssemaphoreObj;
    } CLI_MCB;

    typedef struct CLI_presenceDetectCfg_t
    {
        /*! @brief  To enable presence detect mode or not. (2-presence detect test mode (for setting the apt threshold), 1-presence detect enabled, 0-presence detect not enabled) */
        uint8_t presenceDetectMode;

        /*! @brief  Empirical threshold based on which presence detection is done  */
        uint32_t thresholdRange;

        /*! @brief  burst periodicity (in uS) between two chirps in presence detect mode  */
        float burst_period;

        /*! @brief  time (in secs) after which switch to presence mode is enabled when no gesture is done for "timeToPresence"  */
        uint16_t timeToPresence;
    } CLI_presenceDetectCfg;

    /**************************************************************************
     *************************** Extern Definitions ***************************
     **************************************************************************/
    int32_t CLI_open(CLI_Cfg *ptrCLICfg);
    void    CLI_write(const char *format, ...);
    int32_t CLI_close(void);
    int32_t CLI_readLine(UART_Handle uartHandle, char *lineBuf, uint32_t bufSize);
    void    CLI_getMMWaveExtensionConfig(MMWave_CtrlCfg *ptrCtrlCfg);
    void    CLI_getMMWaveExtensionOpenConfig(MMWave_OpenCfg *ptrOpenCfg);
    void    CLI_init(uint8_t taskPriority);

#ifdef __cplusplus
}
#endif

#endif /* MMW_CLI_H */
