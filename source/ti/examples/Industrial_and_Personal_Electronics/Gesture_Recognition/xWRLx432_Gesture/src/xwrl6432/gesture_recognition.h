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
#ifndef MMW_MSS_H
#define MMW_MSS_H

#include <drivers/uart.h>
#include <kernel/dpl/SemaphoreP.h>
#include "mmw_cli.h"
#include "FreeRTOS.h"
#include "task.h"

#include <datapath/dpu/rangeproc/v0/rangeprochwa.h>
#include <datapath/dpu/dopplerproc/v0/dopplerprochwa.h>
#include <datapath/dpu/aoaproc/v0/aoaprochwa.h>
#include <datapath/dpu/cfarproc/v0/cfarprochwa.h>

#include <common/mmwave_error.h>
#include <common/syscommon.h>
#include <control/mmwave/mmwave.h>
#include <datapath/dpif/dpif_pointcloud.h>
#include <alg/featExtract/rangeDopplerBased/featExtract.h>
#include <alg/classifier/gestureClassifier/classifier.h>
#include "classifier_prepost_proc.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define DPC_TASK_PRI          (5U)
#define ADC_FILEREAD_TASK_PRI (4U)
#define TLV_TASK_PRI          (3U)
#define CLI_TASK_PRIORITY     (1U)

#define DPC_TASK_STACK_SIZE          512
#define ADC_FILEREAD_TASK_STACK_SIZE 256
#define TLV_TASK_STACK_SIZE          256

#define DPC_ADC_FILENAME_MAX_LEN 256
/* ATE Calibration Flash Offset macros. */
#define ATE_CALIB_FLASH_OFFSET (uint32_t)(0x80000U)
#define ATE_CALIB_DATA_VALID   (uint32_t)(0xDEADBEEFU)
#define ATE_CALIB_DATA_LENGTH  (uint8_t)(128U)

/** @brief Output packet length is a multiple of this value, must be power of 2*/
#define MMWDEMO_OUTPUT_MSG_SEGMENT_LEN 32

/** @brief Output Point cloud list size in number of list elements */
#define MMWDEMO_OUTPUT_POINT_CLOUD_LIST_MAX_SIZE 100

    /** @brief Selection of the gesture demo to be used*/

#define GESTURE2M_DEMO

#define NUM_ELEVATION_ELEMENTS 2
#define NUM_AZIMUTH_ELEMENTS   4

/**
 * @brief   Error Code: Out of L3 RAM during radar cube allocation.
 */
#define DPC_OBJECTDETECTION_ENOMEM__L3_RAM_RADAR_CUBE (DP_ERRNO_OBJECTDETECTION_BASE - 1)

/**
 * @brief   Error Code: Out of L3 RAM during detection matrix allocation.
 */
#define DPC_OBJECTDETECTION_ENOMEM__L3_RAM_DET_MATRIX (DP_ERRNO_OBJECTDETECTION_BASE - 2)

/**
 * @brief   Error Code: Out of Core Local RAM for generating window coefficients
 *          for HWA when doing range DPU Config.
 */
#define DPC_OBJECTDETECTION_ENOMEM__CORE_LOCAL_RAM_RANGE_HWA_WINDOW (DP_ERRNO_OBJECTDETECTION_BASE - 3)

/**
 * @brief   Error Code: Out of Core Local RAM for generating window coefficients
 *          for HWA when doing doppler DPU Config.
 */
#define DPC_OBJECTDETECTION_ENOMEM__CORE_LOCAL_RAM_DOPPLER_HWA_WINDOW (DP_ERRNO_OBJECTDETECTION_BASE - 4)

/**
 * @brief   Error Code: Out of Core Local RAM for range profile
 */
#define DPC_OBJECTDETECTION_ENOMEM__CORE_LOCAL_RAM_RANGE_PROFILE (DP_ERRNO_OBJECTDETECTION_BASE - 5)

/**
 * @brief   Error Code: Out of L3 RAM during ADC test buffer allocation allocation.
 */
#define DPC_OBJECTDETECTION_ENOMEM__L3_RAM_ADC_TEST_BUFF (DP_ERRNO_OBJECTDETECTION_BASE - 6)

/**
 * @brief   Error Code: Invalid configuration
 */
#define DPC_OBJECTDETECTION_EINVAL_CFG (DP_ERRNO_OBJECTDETECTION_BASE - 7)

/* Number of Doppler bins to zero out to avoid leakage from stationary objects affecting feature vectors*/
#ifdef LOWPOWER_DEMO
#define NUM_ZERO_DOPPLER_BINS 2
#else
#define NUM_ZERO_DOPPLER_BINS 5
#endif

/* Number of frames after which hybrid metric calculation happens*/
#define NUM_FRAMES_HYBRID_METRICS 20

#define MIN_RANGE_METERS 0.25 // Distance in meters for min range presence
#define MAX_RANGE_METERS 2.75 // Distance in meters for max range presence

#define NUM_FRAMES_PRESENCE             2
#define NUM_FRAMES_GESTURE_TO_PRESENCE1 300 // To make a switch to presence if no gesture is performed for some frames
#define NUM_FRAMES_GESTURE_TO_PRESENCE2 50 // To make a switch to presence in some frames if gesture is performed

    /**
     * @brief
     *  ADC Data Sorce Cfg
     *
     * @details
     *  The structure is used to hold all the relevant information for the
     *  ADC Data Source to the DPC.
     */
    typedef struct ADC_Data_Source_Cfg_t
    {
        /*! @brief      Source for ADC Data */
        uint8_t source;

        /*! @brief      ADC filename with full path */
        char fileName[DPC_ADC_FILENAME_MAX_LEN];

    } ADC_Data_Source_Cfg;

    /**
     * @brief
     *  ATE Calibration Data Cfg
     *
     * @details
     *  The structure is used to hold all the relevant information related to
     *  ATE Calibration.
     */
    typedef struct ATE_CalibData_s
    {
        /* Flag to indicate the calibration data is valid */
        uint32_t validityFlag;

        /* Factory Calibration data */
        uint8_t factoryCalData[ATE_CALIB_DATA_LENGTH];
    } ATE_CalibData;

    typedef struct MmwDemo_calibCfg_t
    {
        /*! @brief      Size of Calibraton data size includng header */
        uint32_t sizeOfCalibDataStorage;

        /*! @brief      Enable/Disable calibration restore process  */
        uint32_t restoreEnable;

        /*! @brief      Flash Offset to restore the data from */
        uint32_t flashOffset;
    } MmwDemo_ateCalibCfg;

    typedef struct DPC_memUsage_t
    {
        /*! @brief   Indicates number of bytes of L3 memory allocated to be used by DPC */
        uint32_t L3RamTotal;

        /*! @brief   Indicates number of bytes of L3 memory used by DPC from the allocated
         *           amount indicated through @ref DPC_ObjectDetection_InitParams */
        uint32_t L3RamUsage;

        /*! @brief   Indicates number of bytes of Core Local memory allocated to be used by DPC */
        uint32_t CoreLocalRamTotal;

        /*! @brief   Indicates number of bytes of Core Local memory used by DPC from the allocated
         *           amount indicated through @ref DPC_ObjectDetection_InitParams */
        uint32_t CoreLocalRamUsage;

        /*! @brief   Indicates number of bytes of system heap allocated */
        uint32_t SystemHeapTotal;

        /*! @brief   Indicates number of bytes of system heap used at the end of PreStartCfg */
        uint32_t SystemHeapUsed;

        /*! @brief   Indicates number of bytes of system heap used by DCP at the end of PreStartCfg */
        uint32_t SystemHeapDPCUsed;
    } DPC_memUsage;

    /*
     * @brief Memory Configuration used during init API
     */
    typedef struct DPC_ObjectDetection_MemCfg_t
    {
        /*! @brief   Start address of memory provided by the application
         *           from which DPC will allocate.
         */
        void *addr;

        /*! @brief   Size limit of memory allowed to be consumed by the DPC */
        uint32_t size;
    } DPC_ObjectDetection_MemCfg;

    /*
     * @brief Memory pool object to manage memory based on @ref DPC_ObjectDetection_MemCfg_t.
     */
    typedef struct MemPoolObj_t
    {
        /*! @brief Memory configuration */
        DPC_ObjectDetection_MemCfg cfg;

        /*! @brief   Pool running adress.*/
        uintptr_t currAddr;

        /*! @brief   Pool max address. This pool allows setting address to desired
         *           (e.g for rewinding purposes), so having a running maximum
         *           helps in finding max pool usage
         */
        uintptr_t maxCurrAddr;
    } MemPoolObj;

    /**
     * @brief
     *  Message for reporting detected objects from data path.
     *
     * @details
     *  The structure defines the message body for detected objects from from data path.
     */
    typedef struct MmwDemo_output_message_tl_t
    {
        /*! @brief   TLV type */
        uint32_t type;

        /*! @brief   Length in bytes */
        uint32_t length;

    } MmwDemo_output_message_tl;


    /*!
     * @brief
     * Structure holds message stats information from data path.
     *
     * @details
     *  The structure holds stats information. This is a payload of the TLV message item
     *  that holds stats information.
     */
    typedef struct MmwDemo_output_message_stats_t
    {
        /*! @brief   Interframe processing time in usec */
        uint32_t interFrameProcessingTime;

        /*! @brief   Transmission time of output detection information in usec */
        uint32_t transmitOutputTime;

        /*! @brief   Current Power Sensor Readings for 1.8V, 3.3V, 1.2V and 1.2V RF rails respectively expressed in 100 uW (1LSB = 100 uW) */
        uint16_t powerMeasured[4];

        /*! @brief   Temperature Readings: Rx, Tx, PM, DIG. in C degrees, 1LSB = 1 deg C, signed */
        int16_t tempReading[4];

    } MmwDemo_output_message_stats;

    /*!
     * @brief
     * Structure holds calibration save configuration used during sensor open.
     *
     * @details
     *  The structure holds calibration save configuration.
     */
    typedef struct MmwDemo_calibData_t
    {
        /*! @brief      Magic word for calibration data */
        uint32_t magic;

        /*! @brief      RX TX Calibration data */
        T_RL_API_FECSS_RXTX_CAL_DATA calibData;
    } MmwDemo_calibData;

    /*
     * @brief structure holds calibration save configuration.
     */
    typedef struct MmwDemo_factoryCalibCfg_t
    {
        /*! @brief      Enable/Disable calibration save process  */
        uint8_t saveEnable;

        /*! @brief      Enable/Disable calibration restore process  */
        uint8_t restoreEnable;

        /*! @brief      RX channels gain setting for factory calibration */
        uint8_t rxGain;

        /*! @brief      TX channels power back-off setting for calibration. */
        uint8_t txBackoffSel;

        /*! @brief      Flash Offset to restore the data from */
        uint32_t flashOffset;

        /*! @brief      Is RF Trimmed? */
        bool atecalibinEfuse;
    } MmwDemo_factoryCalibCfg;

    /*
     * @brief Stats structure to convey to Application timing and related information.
     */
    typedef struct DPC_ObjectDetection_Stats_t
    {
        /*! @brief   Counter which tracks the number of frame start interrupt */
        uint32_t frameStartIntCounter;

        /*! @brief   Frame start CPU time stamp */
        uint32_t frameStartTimeStamp;

        /*! @brief   Frame period in usec */
        uint32_t framePeriod_us;

        /*! @brief   Chirping time in usec */
        uint32_t chirpingTime_us;

        /*! @brief   Total active time in usec */
        uint32_t totalActiveTime_us;

        /*! @brief   Inter-frame start CPU time stamp */
        uint32_t interFrameStartTimeStamp;

        /*! @brief   Inter-frame end CPU time stamp */
        uint32_t interFrameEndTimeStamp;

        /*! @brief   UART data transfer end CPU time stamp */
        uint32_t uartTransferEndTimeStamp;

    } DPC_ObjectDetection_Stats;

    /*
     * @brief structure holds calibration save configuration.
     */
    typedef struct MmwDemo_inaCfg_t
    {
        /*! @brief      INA Die ID */
        uint16_t inaDieID;

        /*! @brief      INA ADC Configuration Register Setting */
        uint16_t adcCfgRegVal;

        /*! @brief      Maximum Current Expected in uA*/
        float maxCurrent;

        /*! @brief      Shunt Resistance in mOhm*/
        uint8_t shuntRes;

        /*! @brief      Shunt Temperature Coefficient in ppm/°C */
        uint16_t shuntTempCoeff;
    } MmwDemo_inaCfg;

    /**
     * @brief
     *  presence detect chirp params
     *
     * @details
     *  The structure is used to hold all the relevant information for low power
     *  presence detect mode (chirp parameters)
     */
    typedef struct presenceDetectParams_t
    {
        /**
         * @brief RF power ON/OFF config command data structure in presence mode
         *
         */
        T_RL_API_FECSS_RF_PWR_CFG_CMD channelCfg;

        /**
         * @brief Sensor chirp profile common config command data structure in presence mode
         *
         */
        T_RL_API_SENS_CHIRP_PROF_COMN_CFG profileComCfg;

        /**
         * @brief Sensor chirp profile common config command data structure in presence mode
         *
         */
        T_RL_API_SENS_CHIRP_PROF_TIME_CFG profileTimeCfg;

        /**
         * @brief MMWave configuration tracked by the module in presence mode
         */
        T_RL_API_SENS_FRAME_CFG frameCfg;


        /**
         * @brief Signal Chain CFG
         *
         */
        CLI_sigProcChainCfg sigProcChainCfg;

        /**
         * @brief Presence Detect CFG
         *
         */
        CLI_presenceDetectCfg presenceDetectCfg;

        /**
         * @brief ADC read from file data structure
         *
         */
        ADC_Data_Source_Cfg adcDataSourceCfg;

        /**
         * @brief Raw ADC capture enable
         *
         */
        uint8_t adcLogging;

        /**
         * @brief sensor start command data structure
         *
         */
        MMWave_StrtCfg sensorStart;

        /*! @brief  Factory calibration cofiguration for save/restore */
        MmwDemo_factoryCalibCfg factoryCalCfg;

        /*! @brief Flag: 0-Low power mode disabled, 1-Low Power mode enabled, 2-Used for testing low power mode */
        uint8_t lowPowerMode;

        float adcStartTime;
        float startFreq;
        float chirpSlope;
        float adcSamplingRate;
        float burstPeriod;

    } presenceDetectParams;

    /**
     * @brief
     *  presence detect chirp params
     *
     * @details
     *  The structure is used to hold all the relevant information for low power
     *  presence detect mode (chirp parameters)
     */
    typedef struct gestureDetectParams_t
    {
        /**
         * @brief RF power ON/OFF config command data structure in presence mode
         *
         */
        T_RL_API_FECSS_RF_PWR_CFG_CMD channelCfg;

        /**
         * @brief Sensor chirp profile common config command data structure in presence mode
         *
         */
        T_RL_API_SENS_CHIRP_PROF_COMN_CFG profileComCfg;

        /**
         * @brief Sensor chirp profile common config command data structure in presence mode
         *
         */
        T_RL_API_SENS_CHIRP_PROF_TIME_CFG profileTimeCfg;

        /**
         * @brief MMWave configuration tracked by the module in presence mode
         */
        T_RL_API_SENS_FRAME_CFG frameCfg;

        /**
         * @brief Signal Chain CFG
         *
         */
        CLI_sigProcChainCfg sigProcChainCfg;

        /**
         * @brief Presence Detect CFG
         *
         */
        CLI_presenceDetectCfg presenceDetectCfg;

        /**
         * @brief ADC read from file data structure
         *
         */
        ADC_Data_Source_Cfg adcDataSourceCfg;

        /**
         * @brief Raw ADC capture enable
         *
         */
        uint8_t adcLogging;

        /**
         * @brief sensor start command data structure
         *
         */
        MMWave_StrtCfg sensorStart;

        /*! @brief  Factory calibration cofiguration for save/restore */
        MmwDemo_factoryCalibCfg factoryCalCfg;

        float adcStartTime;
        float startFreq;
        float chirpSlope;
        float adcSamplingRate;
        float burstPeriod;

        /*! @brief Flag: 0-Low power mode disabled, 1-Low Power mode enabled, 2-Used for testing low power mode */
        uint8_t lowPowerMode;

    } gestureDetectParams;

    typedef struct HwaDmaTrigChanPoolObj_t
    {
        uint16_t dmaTrigSrcNextChan;
    } HwaDmaTrigChanPoolObj;

    /*!
     * @brief
     * Structure holds the message body to UART for the  Point Cloud
     *
     * @details
     * For each detected point, we report x,y,z, Doppler, SNR and detection mode
     */
    typedef struct MmwDemo_output_message_UARTpoint_t
    {
        /*! @brief Detected point x, in number of x units */
        int16_t x;
        /*! @brief Detected point y, in number of y units */
        int16_t y;
        /*! @brief Detected point z, in number of z units */
        int16_t z;
        /*! @brief Detected point doppler, in number of dopplerUnit */
        int16_t doppler;
        /*! @brief Range detection SNR, in number of snrUnits */
        uint8_t snr;
        /*! @brief Detected point noise value in in number of noiseUnits */
        uint8_t noise;
    } MmwDemo_output_message_UARTpoint;

    /*!
     * @brief
     * Structure holds the message body for the  Point Cloud units
     *
     * @details
     * Reporting units for range, azimuth, and doppler
     */
    typedef struct MmwDemo_output_message_point_uint_t
    {
        /*! @brief x/y/z coordinates reporting unit, in m */
        float xyzUnit;

        /*! @brief Doppler  reporting unit, in m/s */
        float dopplerUnit;

        /*! @brief SNR  reporting unit, dB */
        float snrUint;

        /*! @brief Noise reporting unit, dB */
        float noiseUint;

        /*! @brief number of detected points in major motion mode */
        uint16_t numDetectedPoints[2];

    } MmwDemo_output_message_point_unit;

    /*!
     * @brief
     * Structure holds the message body to UART for the  Point Cloud
     *
     * @details
     * For each detected point, we report x,y,z, Doppler, SNR and detection mode
     */
    typedef struct MmwDemo_output_message_UARTpointCloud_t
    {
        MmwDemo_output_message_tl         header;
        MmwDemo_output_message_point_unit pointUint;
        MmwDemo_output_message_UARTpoint  point[MMWDEMO_OUTPUT_POINT_CLOUD_LIST_MAX_SIZE];
    } MmwDemo_output_message_UARTpointCloud;

    typedef struct DPC_ObjectDetection_ExecuteResult_t
    {
        /*! @brief      Number of detected objects - Major motion */
        uint16_t numObjOutMajor;

        /*! @brief      Number of detected objects - Minor motion */
        uint16_t numObjOutMinor;

        /*! @brief      Total Number of detected objects */
        uint32_t numObjOut;

        /*! @brief      Detected objects output list of @ref numObjOut elements */
        DPIF_PointCloudCartesian *objOut;

        /*! @brief      Detected objects side information (snr + noise) output list,
         *              of @ref numObjOut elements */
        DPIF_PointCloudSideInfo *objOutSideInfo;

        /*! @brief      Range Azimuth Heatmap [0] - for Major and [1] - for Minor Motion*/
        uint32_t *rngAzHeatMap[2];

        /*! @brief      Range Doppler Heatmap */
        uint32_t *rngDopplerHeatMap;

    } DPC_ObjectDetection_ExecuteResult;

    typedef struct MmwDemo_antennaGeometryAnt_t
    {

        /*! @brief  row index in steps of lambda/2 */
        int8_t row;

        /*! @brief  row index in steps of lambda/2 */
        int8_t col;

    } MmwDemo_antennaGeometryAnt;

    typedef struct MmwDemo_antennaGeometryCfg_t
    {
        /*! @brief  Distance between antennas in x dimension (in meters) */
        float antDistanceXdim;
        /*! @brief  Distance between antennas in z dimension (in meters)*/
        float antDistanceZdim;
        /*! @brief  virtual antenna positions */
        MmwDemo_antennaGeometryAnt ant[SYS_COMMON_NUM_TX_ANTENNAS * SYS_COMMON_NUM_RX_CHANNEL];
    } MmwDemo_antennaGeometryCfg;

    /**
     * @brief
     *  Millimeter Wave Demo MCB
     *
     * @details
     *  The structure is used to hold all the relevant information for the
     *  Millimeter Wave demo.
     */
    typedef struct MmwDemo_MSS_MCB_t
    {

        /*! @brief      UART Logging Handle */
        UART_Handle loggingUartHandle;

        /*! @brief      UART Command Rx/Tx Handle */
        UART_Handle commandUartHandle;

        /*! @brief      This is the mmWave control handle which is used
         * to configure the BSS. */
        MMWave_Handle ctrlHandle;

        /*! @brief   Handle of the EDMA driver, used for CBUFF */
        EDMA_Handle edmaHandle;

        /*! @brief   Number of EDMA event Queues (tc) */
        uint8_t numEdmaEventQueues;

        /*! @brief   Rf frequency scale factor, = 2.7 for 60GHz device, = 3.6 for 76GHz device */
        double rfFreqScaleFactor;

        /*! @brief   Semaphore Object to pend main task */
        SemaphoreP_Object demoInitTaskCompleteSemHandle;

        /*! @brief   Semaphore Object to pend main task */
        SemaphoreP_Object cliInitTaskCompleteSemHandle;

        /*! @brief   Semaphore Object to pend main task */
        SemaphoreP_Object TestSemHandle;

        /*! @brief   Semaphore Object to pend main task */
        SemaphoreP_Object tlvSemHandle;

        /*! @brief   Semaphore Object to pend main task */
        SemaphoreP_Object adcFileTaskSemHandle;

        /*! @brief   Tracks the number of sensor start */
        uint32_t sensorStartCount;

        /*! @brief   Tracks the number of sensor sop */
        uint32_t sensorStopCount;

        /**
         * @brief MMWave configuration tracked by the module.
         */
        T_RL_API_SENS_FRAME_CFG frameCfg;

        /**
         * @brief sensor stop command data structure
         *
         */
        T_RL_API_SENSOR_STOP_CMD sensorStop;

        /**
         * @brief RF power ON/OFF config command data structure
         *
         */
        T_RL_API_FECSS_RF_PWR_CFG_CMD channelCfg;

        /**
         * @brief Sensor chirp profile common config command data structure
         *
         */
        T_RL_API_SENS_CHIRP_PROF_COMN_CFG profileComCfg;

        /**
         * @brief Sensor chirp profile common config command data structure
         *
         */
        T_RL_API_SENS_CHIRP_PROF_TIME_CFG profileTimeCfg;

        /**
         * @brief Front End Run Time TX CLPC calibration command
         *
         */
        T_RL_API_FECSS_RUNTIME_TX_CLPC_CAL_CMD fecTxclpcCalCmd;

        /**
         * @brief ADC read from file data structure
         *
         */
        ADC_Data_Source_Cfg adcDataSourceCfg;

        /**
         * @brief Raw ADC capture enable
         *
         */
        uint8_t adcLogging;

        /**
         * @brief sensor start command data structure
         *
         */
        MMWave_StrtCfg sensorStart;

        /**
         * @brief Gui Monitor Sel
         *
         */
        CLI_GuiMonSel guiMonSel;

        /**
         * @brief Signal Chain CFG
         *
         */
        CLI_sigProcChainCfg sigProcChainCfg;

        /**
         * @brief Cfar Cfg for major motion
         *
         */
        DPU_CFARProc_CfarCfg cfarCfg;

        /**
         * @brief Cfar Cfg for minor motion
         *
         */
        DPU_CFARProc_CfarCfg cfarMinorCfg;

        /**
         * @brief Presence Detect CFG
         *
         */
        CLI_presenceDetectCfg presenceDetectCfg;

        /*! @brief Range bins sum value used for presence detection */
        uint32_t presence_sumMagnitudeRangeBins;

        /*! @brief Variable to hold state of presence detected  0/1*/
        uint8_t presence_detected;

        gestureDetectParams gestDetectParams;

        presenceDetectParams presDetectParams;

        /**
         * @brief DPC Object detection: enabled flag: 1-enabled 0-disabled
         *
         */
        uint32_t staticClutterRemovalEnable;

        /**
         * @brief Range Select Cfg
         *
         */
        DPU_CFARProc_RangeFovCfg rangeSelCfg;

        /**
         * @brief Fov Cfg
         *
         */
        DPU_CFARProc_AoaFovCfg fovAoaCfg;

        // MmwDemo_RFParserOutParams           RFparserOutParams;
        MMWave_CtrlCfg            mmwCtrlCfg;
        MMWave_OpenCfg            mmwOpenCfg;
        uint16_t                  rxChanOffset[SYS_COMMON_NUM_RX_CHANNEL];
        DPU_RangeProcHWA_Handle   rangeProcDpuHandle;
        DPU_DopplerProcHWA_Handle dopplerProcDpuHandle;
        DPU_AoAProcHWA_Handle     aoaProcDpuHandle;

        /*! @brief  CFAR DPU handle */
        DPU_CFARProcHWA_Handle cfarProcDpuHandle;

        /* DPC configs from CLI */
        uint16_t numTxAntennas;
        uint16_t numRxAntennas;
        float    adcStartTime;
        float    startFreq;
        float    chirpSlope;
        float    adcSamplingRate;
        float    burstPeriod;
        uint32_t numRangeBins;
        uint32_t numDopplerBins;
        uint8_t  angleDimension;

        /*! @brief Flag: 0-Low power mode disabled, 1-Low Power mode enabled, 2-Used for testing low power mode */
        uint8_t lowPowerMode;

        /*! @brief Flag to control in low power mode some configuration parts to be executed only once, and not to be repeated from frame to frame */
        uint8_t oneTimeConfigDone;

        MmwDemo_ateCalibCfg mmwAteCalibCfg;

        uint8_t enableMajorMotion; // Only Major motion will be enabled for gesture demo
        uint8_t enableMinorMotion; // Minor motion will always be diabled for gesture demo
        /*! @brief  MIMO mode selection: 0-TDM-MIMO, 1-BPM-MIMO  */
        uint8_t isBpmEnabled; // BPM mode will be disabled for the gesture demo

        /* Feature extraction variables memory pool object */
        HeapP_Object CoreLocalFeatExtractHeapObj;

        /*! @brief L3 ram memory pool object */
        MemPoolObj L3RamObj;

        /*! @brief Core Local ram memory pool object */
        MemPoolObj CoreLocalRamObj;

        /*! @brief Memory Usage */
        DPC_memUsage memUsage;

        /*! @brief ADC buffer allocated in testing mode only */
        uint8_t *adcTestBuff;

        /*! @brief      Radar cube data interface for gesture demo*/
        DPIF_RadarCube radarCube[2];

        /*! @brief      Detection matrix (range-Doppler heatmap) for gesture demo */
        DPIF_DetMatrix detMatrix;

        /*! @brief      Detection matrix (range-Doppler heatmap of minor motion chirps across frames) for gesture demo */
        DPIF_DetMatrix detMatrixMinorMot;

        /*! @brief      Range profiles to be exported to GUI */
        uint32_t *rangeProfile;

        /*! @brief  Array to store range index for which Doppler FFT is to be applied */
        uint16_t *range_idx_arr;

        /*! @brief  Array to store range index for which Doppler FFT is to be applied */
        uint16_t *range_idx;

        /*! @brief  // Array to store the number of MAX POINTS for a range index for which AoA is to be applied */
        uint16_t *angle_idx_doppler_count_arr;

        /*! @brief  // Array to store the number of MAX POINTS for a range index for which AoA is to be applied */
        uint16_t *angle_idx_doppler_count;

        /*! @brief  Array to store Doppler index corresponding to range index for which Angle FFT is to be applied */
        int16_t *doppler_idx_arr; // Pointer to array of size [MAX_NUM_RANGE_BINS][MAX_NUM_POINTS];

        /*! @brief  Antenna array to store elements before applying elevation-azimuth FFT */
        cmplx32ImRe_t *antenna_array;

        /*! @brief  Range gates where max n number of points are present */
        uint16_t *rangeGatesCount;

        /*! @brief      Angle Matrix  */
        DPIF_Anglemat angleMat;

        /*! @brief      To store the maximum value from azimuth elevation heatmap  */
        uint32_t *maxVal_elev_azim;

        /*! @brief      To store the elevation index computed from maxVal_elev_azim index   */
        int16_t *elev_idx;

        /*! @brief      To store the azimuth index computed from maxVal_elev_azim index   */
        int16_t *azim_idx;

        /*! @brief      To store the maximum values of detection Matrix */
        uint32_t *detMatrixMaxIndex;

        /*! @brief      To store the extracted features */
        FeatExtract_featOutput *featOutput;

        /*! @brief      To store the array after normalizing the data */
        float *classifierInput;

        /*! @brief      To store output probability predictions from classifier */
        float *classifierProbability;

        /*! @brief      To store output class from classifier */
        uint8_t *classifierOutput;

        /*! @brief      To store output class from classifier */
        uint8_t *classifierPrevOutput;

        /*! @brief      Probability Matrix which will be used in post-processing */
        uint8_t *classifierMatrix;

        /*! @brief      DPC stats structure */
        DPC_ObjectDetection_Stats stats;

        /*! @brief      DPC reported output stats structure */
        MmwDemo_output_message_stats outStats;

        /*! @brief Token is checked in the frame start ISR, asserted to have zero value, and incremented. At the end of UART task, it is decremented */
        uint32_t interSubFrameProcToken;

        /*! @brief  This is introduced to support minor motion detection in the power saving mode */
        uint32_t frmCntrModNumFramesPerMinorMot;

        /*! @brief  This is used in testing the low power mode */
        uint64_t frameStartTimeStampSlowClk;

        /*! @brief  Factory calibration cofiguration for save/restore */
        MmwDemo_factoryCalibCfg factoryCalCfg;

        /*! @brief INA Sensor Configurations */
        MmwDemo_inaCfg inaCfg;

        /*! @brief HWA DMA trigger source channel pool */
        HwaDmaTrigChanPoolObj HwaDmaChanPoolObj;

        /*! @brief Number of used HWA param sets */
        uint8_t numUsedHwaParamSets;

        /*! @brief  Point cloud list generated by CFAR DPU */
        DPIF_PointCloudCartesianExt *cfarDetObjOut;

        /*! @brief  Point cloud list generated by AoA DPU */
        DPIF_PointCloudCartesianExt *aoaDetObjOutCartesian;

        /*! @brief  Point cloud list generated by AoA DPU (Spherical Coordinates) */
        DPIF_PointCloudSpherical *aoaDetObjOutSpherical;

        /*! @brief  Point cloud list generated by AoA DPU in minor motion*/
        DPIF_PointCloudCartesian *minorMotObjOut;

        /*! @brief  CFAR range/doppler detection list */
        DPIF_CFARRngDopDetListElement *detRngDopList;

        /*! @brief  CFAR range/doppler detection list */
        DPIF_CFARRngDopDetListElement *detRngDopListMinor;

        DPIF_DetectedRangeGates detectedRangeGates;

        /*! @brief  Point cloud list range/azimuth/elevation/doppler indices per point */
        DPIF_PointCloudRngAzimElevDopInd *dpcObjIndOut;

        /*! @brief      Run time input parameters to CFAR DPU, [0] - for major motion, [1] - for minor motion */
        DPU_CFARProcHWA_InputParams cfarRunTimeInputParams;

        /*! @brief      Pointers to DPC output data */
        DPC_ObjectDetection_ExecuteResult dpcResult;

        /*! @brief      Antenna geometry cfg as used for CFAR DPU */
        MmwDemo_antennaGeometryCfg antennaGeometryCfg;

        /*! @brief      Number of HWA loops for AoA based on the detected points for CFAR */
        uint16_t *AoAhwaNumLoops;

        /*! @brief      Board tilt angle along Y-axis for tilted gesture/point cloud demos */
        float boardTiltAngle;

        /*! @brief      Flag to check if point cloud enabled or not */
        uint8_t pointCloudEnabled;

        /*! @brief      Number of doppler chirps in  Minor motion*/
        uint8_t numDopplerChirpsMinorMot;

        /*! @brief      Number of doppler bins in  Minor motion*/
        uint8_t numDopplerBinsMinorMot;

        /*! @brief      Number of doppler  chirps in  Major motion*/
        uint8_t numDopplerChirps;

        /*! @brief      Number of doppler bins in  Major motion*/
        uint8_t log2numDopplerBins;

        /*! @brief      Number of doppler bins in  Minor motion*/
        uint8_t log2numDopplerBinsMinorMot;

        /*! @brief      Number of virtual antennas*/
        uint8_t numVirtualAntennas;

        /*! @brief      Flag to check Doppler compensations is enabled or not in AoA before angle calculation*/
        uint8_t *isDopplerPhaseCompensationEnabled;

        /*! @brief      Range resolution*/
        float range_step;

        /*! @brief      Velocity resolution*/
        float doppler_step;

        /*! @brief      Pointer to store paramAddr for minor motion*/
        uint32_t *paramAddrStore;

    } MmwDemo_MSS_MCB;

    /*!
     * @brief
     *  Message types used in Millimeter Wave Demo for the communication between
     *  target and host, on the XWRLx4xx platform. Message types are used to indicate
     *  different type detection information sent out from the target.
     *
     */
    typedef enum MmwDemo_output_message_type_e
    {
        /*! @brief   The range-Doppler based features for gesture recognition demo */
        MMWDEMO_OUTPUT_EXT_MSG_STATS              = 306,
        MMWDEMO_OUTPUT_EXT_POINT_CLOUD_CARTESIAN  = 360,
        MMWDEMO_OUTPUT_EXT_POINT_CLOUD_SPHERICAL  = 361,
        MMWDEMO_OUTPUT_EXT_POINT_CLOUD_MINOR      = 362,
        MMWDEMO_OUTPUT_EXT_RANGE_DOPPLER_MAP      = 363,
        MMWDEMO_OUTPUT_EXT_RANGE_DOPPLER_FEATURES = 350,
        MMWDEMO_OUTPUT_EXT_CLASSIFIER_OUTPUT,
        MMWDEMO_OUTPUT_EXT_PRESENCE_OUTPUT,
        MMWDEMO_OUTPUT_EXT_PRESENCE_DETECT_THRESHOLD,
        MMWDEMO_OUTPUT_EXT_MSG_MAX

    } MmwDemo_output_message_type;

#define MMWDEMO_OUTPUT_ALL_MSG_MAX (MMWDEMO_OUTPUT_EXT_MSG_MAX - MMWDEMO_OUTPUT_EXT_RANGE_DOPPLER_FEATURES + 3)

    /*!
     * @brief
     *  Message header for reporting detection information from data path.
     *
     * @details
     *  The structure defines the message header.
     */
    typedef struct MmwDemo_output_message_header_t
    {
        /*! @brief   Output buffer magic word (sync word). It is initialized to  {0x0102,0x0304,0x0506,0x0708} */
        uint16_t magicWord[4];

        /*! brief   Version: : MajorNum * 2^24 + MinorNum * 2^16 + BugfixNum * 2^8 + BuildNum   */
        uint32_t version;

        /*! @brief   Total packet length including header in Bytes */
        uint32_t totalPacketLen;

        /*! @brief   platform type */
        uint32_t platform;

        /*! @brief   Frame number */
        uint32_t frameNumber;

        /*! @brief   Time in CPU cycles when the message was created. For XWR16xx/XWR18xx: DSP CPU cycles, for XWR14xx: R4F CPU cycles */
        uint32_t timeCpuCycles;

        /*! @brief   Number of detected objects */
        uint32_t numDetectedObj;

        /*! @brief   Number of TLVs */
        uint32_t numTLVs;

        uint32_t subFrameNumber;

    } MmwDemo_output_message_header;


    int32_t mmwDemo_factoryCal(void);

    /* Debug Functions */
    extern void _MmwDemo_debugAssert(int32_t expression, const char *file, int32_t line);
#define MmwDemo_debugAssert(expression) \
    { \
        _MmwDemo_debugAssert(expression, \
                             __FILE__, \
                             __LINE__); \
        DebugP_assert(expression); \
    }

#ifdef __cplusplus
}
#endif

#endif /* MMW_MSS_H */
