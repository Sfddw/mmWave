/*
 *   @file  hwa_fftStitching.c
 *
 *   @brief
 *      Test application code for the HWA FFT1D feature
 *
 *  \par
 *  NOTE:
 *      (C) Copyright 2020-2023 Texas Instruments, Inc.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *    Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 *    Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the
 *    distribution.
 *
 *    Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 *  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 *  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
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
#include <utils/mathutils/mathutils.h>


/* mmWave driver Include Files: */
#include <kernel/dpl/ClockP.h>
#include <ti_drivers_config.h>
#include <ti_board_config.h>
#include <ti_drivers_open_close.h>
#include <ti_board_open_close.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/TaskP.h>
#include <kernel/dpl/SystemP.h>
#include <kernel/dpl/HwiP.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <drivers/hwa.h>
#include <drivers/hw_include/hw_types.h>
#include <drivers/hw_include/cslr_soc.h>
#include <drivers/edma.h>

#include <datapath/dpedma/v0/dpedmahwa.h>
#include <datapath/dpedma/v0/dpedma.h>
#include "mmw_cli.h"
#include "mmw_flash_cal.h"
#include "power_management.h"
#include "drivers/power.h"
#include "drivers/power_xwrLx4xx.h"
#include "drivers/prcm.h"

/* mmWave SDK Include Files: */
#include <control/mmwave/mmwave.h>
#include <mmwavelink/include/rl_device.h>
#include <mmwavelink/include/rl_sensor.h>
//#include <utils/testlogger/logger.h>


/* FreeRTOS Task declarations. */
#define APP_CTRL_TASK_PRI    (7U)
#define APP_CTRL_TASK_STACK_SIZE (8*1024U)

/**
 * Buffers (src and dest) are needed for mem-2-mem data transfers.
 * This define is for the MAXIMUM size and hence the maximum data
 * which could be transferred using the sample test cases below.
 */
#define hwa_src     CSL_APP_HWA_DMA0_RAM_BANK0_BASE
#define hwa_dst     CSL_APP_HWA_DMA0_RAM_BANK2_BASE
#define hwa_dst1    CSL_APP_HWA_DMA0_RAM_BANK3_BASE

#define MMWDEMO_CALIB_STORE_MAGIC            (0x7CB28DF9U)
/* Warning for src/dst from HWA MEM bank */
#define STR(X) #X
#define DEFER(M,...) M(__VA_ARGS__)
#define CUSTOM_WARNING(X) _Pragma(STR(GCC warning(X " at line " DEFER(STR,__LINE__))))
#define abs(x) ((x)<0 ? -(x) : (x))





/*
 * ISR Callback
 */
static void HWAFFT_doneCallback(void *arg);
static void EDMA_regionIsrFxn(Edma_IntrHandle intrHandle, void *args);

/**************************************************************************
 *************************** Global Variables *****************************
 **************************************************************************/

/* Task Stack variables.*/
uint8_t gMmwCtrlTskStack[APP_CTRL_TASK_STACK_SIZE] __attribute__((aligned(32)));
HwiP_Object gHwiChirpAvailableHwiObject;
HwiP_Object gHwirawADCChirpAvailableHwiObject;
HwiP_Object gHwiFrameStartHwiObject;
volatile uint32_t gChirpAvailCnt = 0;
volatile uint32_t frameCntIsr = 0;
volatile uint32_t chirpCntIsr = 0;
volatile uint32_t frameCounter = 0;

int32_t numRangeBins = 0;

/* Global Variable: This is the handle to the mmWave module */
MMWave_Handle     gMMWaveHandle;
HWA_Handle        gHwaHandle;
SemaphoreP_Object gHwaDoneSem;
SemaphoreP_Object frameDoneSem;
SemaphoreP_Object chirpDoneSem;
SemaphoreP_Object gEdmaTestDoneSem;
HWA_CommonConfig  commonCfg;
MmwDemo_calibData gFactoryCalibDataStorage __attribute__((aligned(8))) = {0};

uartCliCfg cliCfg;
I2C_Handle i2cHandle;
uint16_t powerMeasured[4] = {0};

uint32_t numPeaks = 0;

uint32_t peak1DMag[MAX_NUM_PEAKS] = {0};
int16_t peak1DLoc[MAX_NUM_PEAKS] = {-1};
float peak1DDistance[MAX_NUM_PEAKS] = {0};
float peaksSnr[MAX_NUM_PEAKS] = {0};
float peaksNoise[MAX_NUM_PEAKS] = {0};

float rangeResolution = 0;

uint32_t rangeProfile[1024] = {0};

volatile int16_t refIndex = -1;

Range_Sensing_Output uartTlv;

MmwDemo_output_message_stats statsOutput;

volatile unsigned long long demoStartTime = 0;
volatile unsigned long long demoEndTime = 0;
double demoTimeus,frmPrdus;
volatile unsigned long long slpTimeus;
/**************************************************************************
 ************************** Extern Definitions ****************************
 **************************************************************************/
extern void Mmwave_ctrlTask(void* args);
extern void Mmwave_populateDefaultChirpControlCfg (MMWave_CtrlCfg* ptrCtrlCfg);
extern void Mmwave_populateDefaultCalibrationCfg (MMWave_CalibrationCfg* ptrCalibrationCfg);
extern void Mmwave_populateDefaultOpenCfg (MMWave_OpenCfg* ptrOpenCfg);


static void mmwDemoFrameStartISR(void *arg)
{
   demoStartTime = PRCMSlowClkCtrGet();

   SemaphoreP_post(&frameDoneSem);
   frameCntIsr += 1;
}

static void ripple_chirpAvailInterrupCallBackFunc(uintptr_t arg)
{
    SemaphoreP_post(&chirpDoneSem);
    chirpCntIsr += 1;
}
void edma_interrupt_transfer(void)
{
     uint32_t            baseAddr, regionId;
        int32_t             status = SystemP_SUCCESS;
      uint32_t            loopCnt = 0;
      uint32_t            dstBuffPtr;
      int16_t             *srcBuffPtr;
      EDMACCPaRAMEntry   edmaParam;
      Edma_IntrObject     intrObj;
      uint32_t            dmaCh, tcc, param;

      baseAddr = EDMA_getBaseAddr(gEdmaHandle[0]);
      DebugP_assert(baseAddr != 0);

      regionId = EDMA_getRegionId(gEdmaHandle[0]);
      DebugP_assert(regionId < SOC_EDMA_NUM_REGIONS);

      dmaCh = EDMA_RESOURCE_ALLOC_ANY;
      status = EDMA_allocDmaChannel(gEdmaHandle[0], &dmaCh);
      DebugP_assert(status == SystemP_SUCCESS);

      tcc = EDMA_RESOURCE_ALLOC_ANY;
      status = EDMA_allocTcc(gEdmaHandle[0], &tcc);
      DebugP_assert(status == SystemP_SUCCESS);

      param = EDMA_RESOURCE_ALLOC_ANY;
      status = EDMA_allocParam(gEdmaHandle[0], &param);
      DebugP_assert(status == SystemP_SUCCESS);


      srcBuffPtr = (int16_t *)(0x55060000);
      dstBuffPtr = hwa_src;

      /* Request channel */
      EDMAConfigureChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
           dmaCh, tcc, param, 0);

      /* Program Param Set */
      EDMACCPaRAMEntry_init(&edmaParam);
      edmaParam.srcAddr       = (uint32_t) (srcBuffPtr);
      edmaParam.destAddr      = (uint32_t) (dstBuffPtr);
      edmaParam.aCnt          = (uint16_t) (cliCfg.chirpComnCfg.h_NumOfAdcSamples * sizeof(int16_t));
      edmaParam.bCnt          = (uint16_t) 1;
      edmaParam.cCnt          = (uint16_t) 1;
      edmaParam.srcBIdx       = (int16_t) 0;
      edmaParam.destBIdx      = (int16_t) 0;
      edmaParam.linkAddr      = (0xFFFFU);
      edmaParam.opt          =  (EDMA_OPT_TCINTEN_MASK | EDMA_OPT_ITCINTEN_MASK |
              ((((uint32_t)tcc) << EDMA_OPT_TCC_SHIFT) & EDMA_OPT_TCC_MASK));

      EDMASetPaRAM(baseAddr, param, &edmaParam);

      status = SemaphoreP_constructBinary(&gEdmaTestDoneSem, 0);
      DebugP_assert(SystemP_SUCCESS == status);

      /* Register interrupt */
      intrObj.tccNum = tcc;
      intrObj.cbFxn  = &EDMA_regionIsrFxn;
      intrObj.appData = (void *) &gEdmaTestDoneSem;
      status = EDMA_registerIntr(gEdmaHandle[0], &intrObj);
      DebugP_assert(status == SystemP_SUCCESS);

      /*
       * Transfer is done in A sync mode
       * Number of triggers required are B_COUNT * C_COUNT
       */
      for(loopCnt = 0; loopCnt < (1 * 1); loopCnt++)
      {
          EDMAEnableTransferRegion(
              baseAddr, regionId, dmaCh, EDMA_TRIG_MODE_MANUAL);

          SemaphoreP_pend(&gEdmaTestDoneSem, SystemP_WAIT_FOREVER);
      }

      status = EDMA_unregisterIntr(gEdmaHandle[0], &intrObj);
      SemaphoreP_destruct(&gEdmaTestDoneSem);
      DebugP_assert(status == SystemP_SUCCESS);

      /* Free channel */
      EDMAFreeChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
          dmaCh, EDMA_TRIG_MODE_MANUAL, tcc,0);
      status = EDMA_freeDmaChannel(gEdmaHandle[0], &dmaCh);
      DebugP_assert(status == SystemP_SUCCESS);
      status = EDMA_freeTcc(gEdmaHandle[0], &tcc);
      DebugP_assert(status == SystemP_SUCCESS);
      status = EDMA_freeParam(gEdmaHandle[0], &param);
      DebugP_assert(status == SystemP_SUCCESS);

      return;
}

int32_t mmwDemo_registerFrameStartInterrupt(void)
{
    int32_t           retVal = 0;
    int32_t           status = SystemP_SUCCESS;
    HwiP_Params       hwiPrms;

    /* Register interrupt */
    HwiP_Params_init(&hwiPrms);
    hwiPrms.intNum      = 16 + CSL_APPSS_INTR_FECSS_FRAMETIMER_FRAME_START;
    hwiPrms.callback    = mmwDemoFrameStartISR;
    hwiPrms.args        = NULL;
    status              = HwiP_construct(&gHwiFrameStartHwiObject, &hwiPrms);

    if(SystemP_SUCCESS != status)
    {
        retVal = SystemP_FAILURE;
    }
    else
    {
        HwiP_enableInt((uint32_t)CSL_APPSS_INTR_FECSS_FRAMETIMER_FRAME_START);
    }

    return retVal;
}

int32_t ripple_registerChirpAvailInterrupt(void)
{
    int32_t           retVal = 0;
    int32_t           status = SystemP_SUCCESS;
    HwiP_Params       hwiPrms;


    /* Register interrupt */
    HwiP_Params_init(&hwiPrms);
    hwiPrms.intNum      = 16 + CSL_APPSS_INTR_MUXED_FECSS_CHIRP_AVAIL_IRQ_AND_ADC_VALID_START_AND_SYNC_IN;
    hwiPrms.callback    = (void*)ripple_chirpAvailInterrupCallBackFunc;
    hwiPrms.args        = NULL;
    status              = HwiP_construct(&gHwirawADCChirpAvailableHwiObject, &hwiPrms);

    if(SystemP_SUCCESS != status)
    {
        retVal = SystemP_FAILURE;
    }
    else
    {
        HwiP_enableInt((uint32_t)CSL_APPSS_INTR_MUXED_FECSS_CHIRP_AVAIL_IRQ_AND_ADC_VALID_START_AND_SYNC_IN);
    }

    return retVal;
}

void Mmwave_HwaInitConfig(void)
{
    HWA_ParamConfig     paramCfg;
    HWA_ParamConfig     paramCfg1;
    HWA_CommonConfig    commonCfg;
    uint32_t            paramIdx;
    uint32_t            numSamples = cliCfg.chirpComnCfg.h_NumOfAdcSamples; //based on h_NumOfAdcSamples in common_full.c
    int32_t             status = SystemP_SUCCESS;
    
    /* Open HWA driver */
    gHwaHandle = HWA_open(0, NULL, &status);
    if(gHwaHandle == NULL)
    {
        DebugP_log("Error: Unable to open HWA instance. Error: %d\n", status);
        DebugP_assert(gHwaHandle == NULL);
    }

    paramIdx = 0;
    memset(&paramCfg , 0, sizeof(HWA_ParamConfig));
    paramCfg.triggerMode = HWA_TRIG_MODE_SOFTWARE;
    paramCfg.accelMode = HWA_ACCELMODE_FFT;
    paramCfg.source.srcAddr = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(hwa_src);
    paramCfg.source.srcSign = HWA_SAMPLES_SIGNED;
    paramCfg.source.srcAcnt = (numSamples/2)- 1U;
    paramCfg.source.srcAIdx = 2 * sizeof(int16_t);
    paramCfg.source.srcBcnt = 1U;
    paramCfg.source.srcBIdx = sizeof(int16_t);
    paramCfg.source.srcWidth = HWA_SAMPLES_WIDTH_16BIT;
    paramCfg.source.srcScale = 0x8;
    paramCfg.source.srcRealComplex = HWA_SAMPLES_FORMAT_REAL;
    paramCfg.source.srcConjugate = HWA_FEATURE_BIT_DISABLE;
    paramCfg.source.bpmEnable = HWA_FEATURE_BIT_DISABLE;
    paramCfg.dest.dstAddr = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(hwa_dst);
    paramCfg.dest.dstSkipInit = 0U;
    paramCfg.dest.dstAcnt = 1024 - 1U;
    paramCfg.dest.dstAIdx = 4 *sizeof(int32_t);
    paramCfg.dest.dstBIdx = 2 *sizeof(int32_t);
    paramCfg.dest.dstRealComplex = HWA_SAMPLES_FORMAT_COMPLEX;
    paramCfg.dest.dstWidth = HWA_SAMPLES_WIDTH_32BIT;
    paramCfg.dest.dstSign = HWA_SAMPLES_SIGNED;
    paramCfg.dest.dstScale = 0;
    paramCfg.dest.dstConjugate = HWA_FEATURE_BIT_DISABLE;
    paramCfg.accelModeArgs.fftMode.fftEn = HWA_FEATURE_BIT_ENABLE;
    paramCfg.accelModeArgs.fftMode.fftSize = 10;
    paramCfg.accelModeArgs.fftMode.butterflyScaling = 0x0;
    paramCfg.accelModeArgs.fftMode.windowEn = HWA_FEATURE_BIT_DISABLE;
    paramCfg.accelModeArgs.fftMode.windowStart = 0U;
    paramCfg.accelModeArgs.fftMode.winSymm = HWA_FFT_WINDOW_NONSYMMETRIC;
    paramCfg.complexMultiply.mode = HWA_COMPLEX_MULTIPLY_MODE_DISABLE;
    paramCfg.accelModeArgs.fftMode.magLogEn = HWA_FFT_MODE_MAGNITUDE_LOG2_DISABLED;
    paramCfg.accelModeArgs.fftMode.fftOutMode = HWA_FFT_MODE_OUTPUT_DEFAULT;
    
    #if (abs(hwa_src - hwa_dst) < CSL_APP_HWA_BANK_SIZE)
        /* MEMACCESS config params warning */
        CUSTOM_WARNING("HWA Param src and dst addresses shall not be from same memory bank");
    #endif
    
    status += HWA_configParamSet(gHwaHandle, paramIdx, &paramCfg, NULL);
    if(SystemP_SUCCESS != status)
    {
        DebugP_log("Error: HWA_configParamSet failed with error: %d!!\r\n", status);
    }

    memset(&paramCfg1 , 0, sizeof(HWA_ParamConfig));
    paramCfg1.triggerMode = HWA_TRIG_MODE_IMMEDIATE;
    paramCfg1.accelMode = HWA_ACCELMODE_FFT;
    paramCfg1.source.srcAddr = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(hwa_dst);
    paramCfg1.source.srcSign = HWA_SAMPLES_SIGNED;
    paramCfg1.source.srcAcnt = 2 - 1;
    paramCfg1.source.srcAIdx = 2 * sizeof(int32_t);
    paramCfg1.source.srcBcnt = 1024-1;
    paramCfg1.source.srcBIdx = 4 * sizeof(int32_t);
    paramCfg1.source.srcWidth = HWA_SAMPLES_WIDTH_32BIT;
    paramCfg1.source.srcRealComplex = HWA_SAMPLES_FORMAT_COMPLEX;
    paramCfg1.source.srcConjugate = HWA_FEATURE_BIT_DISABLE;
    paramCfg1.source.bpmEnable = HWA_FEATURE_BIT_DISABLE;
    paramCfg1.source.srcScale = 0x8;
    paramCfg1.dest.dstAddr = HWADRV_ADDR_TRANSLATE_CPU_TO_HWA(hwa_dst1);
    paramCfg1.dest.dstSkipInit = 0U;
    paramCfg1.dest.dstAcnt = 2-1;
    paramCfg1.dest.dstAIdx = 2 * sizeof(int32_t) * 1024;
    paramCfg1.dest.dstBIdx = 2 * sizeof(int32_t);
    paramCfg1.dest.dstRealComplex = HWA_SAMPLES_FORMAT_COMPLEX;
    paramCfg1.dest.dstWidth = HWA_SAMPLES_WIDTH_32BIT;
    paramCfg1.dest.dstSign = HWA_SAMPLES_SIGNED;
    paramCfg1.dest.dstScale = 0x8;
    paramCfg1.dest.dstConjugate = HWA_FEATURE_BIT_DISABLE;
    paramCfg1.accelModeArgs.fftMode.fftEn = HWA_FEATURE_BIT_ENABLE;
    paramCfg1.accelModeArgs.fftMode.fftSize = 1;
    paramCfg1.accelModeArgs.fftMode.butterflyScaling = 0x0;
    paramCfg1.accelModeArgs.fftMode.windowEn = HWA_FEATURE_BIT_DISABLE;
    paramCfg1.accelModeArgs.fftMode.windowStart = 0U;
    paramCfg1.accelModeArgs.fftMode.winSymm = HWA_FFT_WINDOW_NONSYMMETRIC;
    paramCfg1.complexMultiply.mode = HWA_COMPLEX_MULTIPLY_MODE_FFT_STITCHING;
    paramCfg1.complexMultiply.cmpMulArgs.twidFactorPattern = 0;
    paramCfg1.accelModeArgs.fftMode.magLogEn = HWA_FFT_MODE_MAGNITUDE_LOG2_DISABLED;
    paramCfg1.accelModeArgs.fftMode.fftOutMode = HWA_FFT_MODE_OUTPUT_DEFAULT;

    status += HWA_configParamSet(gHwaHandle, paramIdx+1, &paramCfg1, NULL);
    if(SystemP_SUCCESS != status)
    {
       DebugP_log("Error: HWA_configParamSet failed with error: %d!!\r\n", status);
    }


    if(SystemP_SUCCESS == status)
    {
        /* Init Common Params */
        memset(&commonCfg, 0, sizeof(HWA_CommonConfig));
        commonCfg.configMask = HWA_COMMONCONFIG_MASK_PARAMSTARTIDX |
                                        HWA_COMMONCONFIG_MASK_PARAMSTOPIDX |
                                        HWA_COMMONCONFIG_MASK_NUMLOOPS |
                                        HWA_COMMONCONFIG_MASK_TWIDDITHERENABLE |
                                        HWA_COMMONCONFIG_MASK_LFSRSEED;

        commonCfg.paramStartIdx = 0U;
        commonCfg.paramStopIdx = 1U;
        commonCfg.numLoops = 1U;
        commonCfg.fftConfig.twidDitherEnable = HWA_FEATURE_BIT_DISABLE;
        commonCfg.fftConfig.lfsrSeed = 0x1234567;

        status = HWA_configCommon(gHwaHandle, &commonCfg);
        if(status != SystemP_SUCCESS)
        {
            DebugP_log("Error: HWA_configCommon failed with error: %d\r\n", status);
        }
    }

    if(SystemP_SUCCESS == status)
    {
        /* Enable done interrupt */
        status = SemaphoreP_constructBinary(&gHwaDoneSem, 0);
        DebugP_assert(status == SystemP_SUCCESS);
        status = HWA_enableDoneInterrupt(gHwaHandle, HWAFFT_doneCallback, &gHwaDoneSem);
        if(status != SystemP_SUCCESS)
        {
            DebugP_log("Error: HWA_enableDoneInterrupt failed with error: %d\r\n", status);
        }
    }

    status += HWA_enable(gHwaHandle, 1U);
    DebugP_assert(SystemP_SUCCESS == status);
}
void Hwa_CommonReConfig(void)
{
    int32_t  status = SystemP_SUCCESS;

    status += HWA_enable(gHwaHandle, 0U);

    memset(&commonCfg, 0, sizeof(HWA_CommonConfig));
            commonCfg.configMask = HWA_COMMONCONFIG_MASK_PARAMSTARTIDX |
                                            HWA_COMMONCONFIG_MASK_PARAMSTOPIDX |
                                            HWA_COMMONCONFIG_MASK_NUMLOOPS |
                                            HWA_COMMONCONFIG_MASK_TWIDDITHERENABLE |
                                            HWA_COMMONCONFIG_MASK_LFSRSEED;

    commonCfg.paramStartIdx = 0U;
    commonCfg.paramStopIdx = 1U;
    commonCfg.numLoops = 1U;
    commonCfg.fftConfig.twidDitherEnable = HWA_FEATURE_BIT_DISABLE;
    commonCfg.fftConfig.lfsrSeed = 0x1234567;

    status = HWA_configCommon(gHwaHandle, &commonCfg);
    if(status != SystemP_SUCCESS)
    {
        DebugP_log("Error: HWA_configCommon failed with error: %d\r\n", status);
    }
    if(SystemP_SUCCESS == status)
    {
       /* Enable done interrupt */
       status = SemaphoreP_constructBinary(&gHwaDoneSem, 0);
       DebugP_assert(status == SystemP_SUCCESS);
       status = HWA_enableDoneInterrupt(gHwaHandle, HWAFFT_doneCallback, &gHwaDoneSem);
       if(status != SystemP_SUCCESS)
       {
           DebugP_log("Error: HWA_enableDoneInterrupt failed with error: %d\r\n", status);
       }
    }

    status += HWA_enable(gHwaHandle, 1U);
}

void findLocalMaxima()
{
    float            rngProf;
    int32_t         *dstBuffPtr;
    uint32_t        tempLocalMax;
    uint32_t        iMag1, iMag2, iMag3;
    uint32_t       positionFlag, j, i;

    dstBuffPtr = (int32_t *)(0x5500C000);

    for (i = 0; i < MAX_NUM_PEAKS; i++)
    {
        peak1DLoc[i] = 0;
        peak1DMag[i]  = 0.0;
    }

    for(int i = 0; i < 1024; i+=1)
    {
        int32_t imag = dstBuffPtr[2 * i];
        int32_t real = dstBuffPtr[2 * i + 1];
        rngProf = sqrtf((float)((real>>2) * (real>>2)) +
                                                  (float)((imag>>2) * (imag>>2)));


        rangeProfile[i] = (uint32_t)fabs(rngProf);


        if(i == 0){
            iMag1 = rngProf;
            tempLocalMax = 0;
        }
        else if (i == 1)
        {
            iMag2 = rngProf;
            tempLocalMax = 0;
        }
        else
        {
           iMag3 = rngProf;

           if ((iMag2 > iMag1) && (iMag2 >= iMag3))
           {
               tempLocalMax = iMag2;
           }
           else
           {
               tempLocalMax = 0;
           }
           iMag1 = iMag2;
           iMag2 = iMag3;
        }
        if (tempLocalMax > peak1DMag[MAX_NUM_PEAKS - 1])
        {
            positionFlag = 0;

            for (j = MAX_NUM_PEAKS - 1; j > 0; j--)
            {
                if (tempLocalMax < peak1DMag[j - 1])
                {
                    positionFlag = j;
                    break;
                }
            }

            for (j = MAX_NUM_PEAKS - 1; j > positionFlag; j--)
            {
                peak1DMag[j]  = peak1DMag[j - 1];
                peak1DLoc[j] = peak1DLoc[j - 1];
            }

            // store the index
            peak1DMag[positionFlag]  = tempLocalMax;
            peak1DLoc[positionFlag] = i - 1;
        }


    }
}

void computeSnrNoise(int16_t peakIndex, int16_t peakNumber){
    int16_t oneWindowSize = cliCfg.rangeSensingCfg.guardCells + cliCfg.rangeSensingCfg.trainingCells;
    int16_t leftStart = -1;
    int16_t leftEnd = -1;
    int16_t rightStart = -1;
    int16_t rightEnd = -1;
    int16_t noiseCells = 0;
    float windowNoise = 0.0;

    int16_t leftMinPeak = 6;
    int16_t rightMaxPeak = 1024;

    if(peakIndex <= leftMinPeak){
        rightStart = peakIndex + cliCfg.rangeSensingCfg.guardCells + 1;
        rightEnd = peakIndex + oneWindowSize;

        for(int r = rightStart; r <= rightEnd; r++)
        {
            if(r < rightMaxPeak){
                windowNoise += rangeProfile[r];
                noiseCells += 1;
            }
            else{
                break;
            }
        }
    }
    else{
            leftStart = peakIndex - cliCfg.rangeSensingCfg.guardCells - 1;
            leftEnd = peakIndex - oneWindowSize;
            rightStart = peakIndex + cliCfg.rangeSensingCfg.guardCells + 1;
            rightEnd = peakIndex + oneWindowSize;

            for(int l = leftStart; l >= leftEnd; l--){
                if(l > leftMinPeak){
                    windowNoise += rangeProfile[l];
                    noiseCells += 1;
                }
                else{
                    break;
                }
            }

            for(int r = rightStart; r <= rightEnd; r++){
                if(r < rightMaxPeak){
                    windowNoise += rangeProfile[r];
                    noiseCells += 1;
                }
                else{
                    break;
                }
            }
    }

    float avgNoise = windowNoise/noiseCells;
    float snrLinear = 0;

    if(avgNoise == 0){
        snrLinear = 128;
    }
    else{
        snrLinear =  peak1DMag[peakNumber]/avgNoise;
    }

    peaksSnr[peakNumber] = (snrLinear * 100)/100.0;
    peaksNoise[peakNumber] = (avgNoise * 100)/100.0;

}

void computeRange(){
    float distance;
    int16_t i = 0;

    while(i < MAX_NUM_PEAKS)
    {
        distance = ((peak1DLoc[i] + 1) * rangeResolution) - cliCfg.rangeSensingCfg.rangeOffset;

        if(distance > 0){
            peak1DDistance[i] = distance;
        }
        else{
            peak1DDistance[i] = 0;
        }

        if(distance <= cliCfg.rangeSensingCfg.distanceThreshold){
            refIndex = i;
        }

        computeSnrNoise(peak1DLoc[i], i);

        i+=1;
    }
}


void rangeSensingPointCloud(uint32_t numPoints){
   uint32_t i = 0;
   uint32_t j = 0;
   int16_t numPeaks;

   if(refIndex == -1){
       numPeaks = numPoints;
   }
   else{
       numPeaks = numPoints + 1;
   }

   while(i < numPeaks)
   {
       if(i != refIndex)
       {
           uartTlv.rangeSensingOutput[j].y = (float)(peak1DDistance[i]);
           uartTlv.rangeSensingOutput[j].snr  = (float)(peaksSnr[i]);
           uartTlv.rangeSensingOutput[j].noise  = (float)(peaksNoise[i]);

           j+=1;

       }
       i+=1;
   }
   refIndex = -1;
}
void mmw_UartWrite (UART_Handle handle,
                    uint8_t *payload,
                    uint32_t payloadLength)
{
    UART_Transaction trans;

    UART_Transaction_init(&trans);

    trans.buf   = payload;
    trans.count = payloadLength;

    UART_write(handle, &trans);
}

void transmitOutput(void)
{
    UART_Handle uartHandle = gUartHandle[0];
    MmwDemo_output_message_header header;
    uint32_t tlvIdx = 0;
    uint32_t packetLen;

    MmwDemo_output_message_tl tl[10 + 320 - 300 -1];

    tlvIdx = 0;

   /* Clear message header */
    memset((void *)&header, 0, sizeof(MmwDemo_output_message_header));
   /* Header: */
    header.platform =  0xA6432;
    header.magicWord[0] = 0x0102;
    header.magicWord[1] = 0x0304;
    header.magicWord[2] = 0x0506;
    header.magicWord[3] = 0x0708;

    header.numDetectedObj = 1;
    header.version = MMWAVE_SDK_VERSION_BUILD |   //DEBUG_VERSION
            (MMWAVE_SDK_VERSION_BUGFIX << 8) |
            (MMWAVE_SDK_VERSION_MINOR << 16) |
            (MMWAVE_SDK_VERSION_MAJOR << 24);

    packetLen = sizeof(MmwDemo_output_message_header);

    if(cliCfg.guiMonitorCfg.pointCloud == 1){
        tl[tlvIdx].type = MMWDEMO_OUTPUT_MSG_LEVEL_SENSING;
        tl[tlvIdx].length = sizeof(Range_Sensing_Point) * numPeaks;
        packetLen += sizeof(MmwDemo_output_message_tl) + tl[tlvIdx].length;
        tlvIdx++;
    }

    if(cliCfg.guiMonitorCfg.rangeProfile == 1){
        tl[tlvIdx].type =  MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR;
        tl[tlvIdx].length = sizeof(uint32_t) * 1024;
        packetLen += sizeof(MmwDemo_output_message_tl) + tl[tlvIdx].length;
        tlvIdx++;
    }

    if(cliCfg.guiMonitorCfg.stats == 1){
        tl[tlvIdx].type = MMWDEMO_OUTPUT_EXT_MSG_STATS;
        tl[tlvIdx].length = sizeof(MmwDemo_output_message_stats);
        packetLen += sizeof(MmwDemo_output_message_tl) + tl[tlvIdx].length;
        tlvIdx++;

        mmwDemo_PowerMeasurement(i2cHandle, &powerMeasured[0]);
        statsOutput.interFrameProcessingTime = 0U;
        statsOutput.transmitOutputTime = 0U;
        memcpy((void*)statsOutput.powerMeasured, &powerMeasured[0], (4 * sizeof(uint16_t)));
        memset((void*)statsOutput.tempReading, 0, sizeof(statsOutput.tempReading));
    }

    header.numTLVs = tlvIdx;
    header.totalPacketLen = MMWDEMO_OUTPUT_MSG_SEGMENT_LEN *
                    ((packetLen + (MMWDEMO_OUTPUT_MSG_SEGMENT_LEN-1))/MMWDEMO_OUTPUT_MSG_SEGMENT_LEN);
    header.timeCpuCycles =  0;
    header.frameNumber = frameCounter;
    header.subFrameNumber = -1;

    if(tlvIdx != 0)
    {
        mmw_UartWrite(uartHandle, (uint8_t*)&header, sizeof(MmwDemo_output_message_header));
        tlvIdx = 0;
    }

    if(cliCfg.guiMonitorCfg.pointCloud == 1){
        mmw_UartWrite (uartHandle, (uint8_t*)&tl[tlvIdx],sizeof(MmwDemo_output_message_tl));
        mmw_UartWrite (uartHandle, (uint8_t*)&uartTlv, tl[tlvIdx].length);

        tlvIdx++;
    }

    if(cliCfg.guiMonitorCfg.rangeProfile == 1){
        mmw_UartWrite (uartHandle, (uint8_t*)&tl[tlvIdx], sizeof(MmwDemo_output_message_tl));
        mmw_UartWrite (uartHandle, (uint8_t*)&rangeProfile[0], (sizeof(uint32_t) * 1024));

        tlvIdx++;
    }

    if(cliCfg.guiMonitorCfg.stats == 1){
        mmw_UartWrite (uartHandle, (uint8_t*)&tl[tlvIdx], sizeof(MmwDemo_output_message_tl));
        mmw_UartWrite(uartHandle, (uint8_t*)&statsOutput, tl[tlvIdx].length);
        tlvIdx++;
    }

    tlvIdx = 0;

    UART_flushTxFifo(uartHandle);

    return;
}

static int32_t MmwDemo_calibSave(MmwDemo_calibData  *ptrCalibrationData)
{
    uint32_t                flashOffset;
    int32_t                 retVal = 0;

    /* Calculate the read size in bytes */
    flashOffset = cliCfg.factoryCalCfg.flashOffset;

    /* Flash calibration data */
    retVal = mmwDemo_flashWrite(flashOffset, (uint8_t *)ptrCalibrationData, sizeof(MmwDemo_calibData));
    if(retVal < 0)
    {
        /* Flash write failed */
        DebugP_logInfo("Error: MmwDemo failed flashing calibration data with error[%d].\n", retVal);
    }

    return retVal;
}

static int32_t MmwDemo_calibRestore(MmwDemo_calibData  *ptrCalibData)
{
    int32_t    retVal = 0;
    uint32_t   flashOffset;

    /* Get Flash Offset */
    flashOffset = cliCfg.factoryCalCfg.flashOffset;

    /* Read calibration data */
    if(mmwDemo_flashRead(flashOffset, (uint8_t *)ptrCalibData, sizeof(MmwDemo_calibData) )< 0)
    {
        /* Error: Failed to read from Flash */
        DebugP_logInfo("Error: MmwDemo failed when reading Factory calibration data from flash.\r\n");
        return -1;
    }

    /* Validate Calib data Magic number */
    if(ptrCalibData->magic != MMWDEMO_CALIB_STORE_MAGIC)
    {
        /* Header validation failed */
        DebugP_logInfo("Error: MmwDemo Factory calibration data header validation failed.\r\n");
        return -1;
    }

    return retVal;
}

int32_t mmwDemo_factoryCal(void)
{
    uint16_t         calRfFreq = 0U;
   MMWave_calibCfg  factoryCalCfg = {0U};
   int32_t          retVal = SystemP_SUCCESS;
   int32_t          errCode;
   MMWave_ErrorLevel   errorLevel;
   int16_t          mmWaveErrorCode;
   int16_t          subsysErrorCode;
   factoryCalCfg.isFactoryCalEnabled = true;

   factoryCalCfg.fecRFFactoryCalCmd.h_CalCtrlBitMask = 0xCEU;
   factoryCalCfg.fecRFFactoryCalCmd.c_MiscCalCtrl = 0x0U;
   factoryCalCfg.fecRFFactoryCalCmd.c_CalRxGainSel = cliCfg.factoryCalCfg.rxGain;
   factoryCalCfg.fecRFFactoryCalCmd.c_CalTxBackOffSel[0] = cliCfg.factoryCalCfg.txBackoffSel;
   factoryCalCfg.fecRFFactoryCalCmd.c_CalTxBackOffSel[1] = cliCfg.factoryCalCfg.txBackoffSel;

   calRfFreq = ((cliCfg.chirpTimingCfg.w_ChirpRfFreqStart * 1000 * 256)/(300)) + \
                   ((((cliCfg.chirpTimingCfg.xh_ChirpRfFreqSlope * 256.0)/300) * (cliCfg.chirpComnCfg.h_ChirpRampEndTime)) / 2);

   factoryCalCfg.fecRFFactoryCalCmd.xh_CalRfSlope = 0x4Du;
   factoryCalCfg.fecRFFactoryCalCmd.h_CalRfFreq = calRfFreq;
   factoryCalCfg.fecRFFactoryCalCmd.c_TxPwrCalTxEnaMask[0] = 0x1;
   factoryCalCfg.fecRFFactoryCalCmd.c_TxPwrCalTxEnaMask[1] = 0x1;
   factoryCalCfg.ptrAteCalibration = NULL;
   factoryCalCfg.isATECalibEfused  = true;

   if(cliCfg.factoryCalCfg.restoreEnable == 1U)
   {
       if(MmwDemo_calibRestore(&gFactoryCalibDataStorage) < 0)
       {
           DebugP_logInfo("Error: MmwDemo failed restoring Factory Calibration data from flash.\r\n");
       }
       factoryCalCfg.ptrFactoryCalibData = &gFactoryCalibDataStorage.calibData;
       factoryCalCfg.isFactoryCalEnabled = false;
   }

   retVal = MMWave_factoryCalibConfig(gMMWaveHandle, &factoryCalCfg, &errCode);

   if(retVal != SystemP_SUCCESS){
       MMWave_decodeError (errCode, &errorLevel, &mmWaveErrorCode, &subsysErrorCode);

      /* Error: Unable to initialize the mmWave control module */
//      ("Error: mmWave Control Initialization failed [Error code %d] [errorLevel %d] [mmWaveErrorCode %d] [subsysErrorCode %d]\n", errCode, errorLevel, mmWaveErrorCode, subsysErrorCode);
      if (mmWaveErrorCode == MMWAVE_ERFSBOOTCAL)
      {
          DebugP_logInfo("Error: Factory Calibration failure\n");
      }
      else
      {
          DebugP_logInfo("Error: Invalid Factory calibration arguments\n");
      }
   }
   if(cliCfg.factoryCalCfg.saveEnable != 0)
   {
       gFactoryCalibDataStorage.magic = MMWDEMO_CALIB_STORE_MAGIC;

       retVal =  rl_fecssRfRxTxCalDataGet(M_DFP_DEVICE_INDEX_0, &gFactoryCalibDataStorage.calibData);

       if(retVal != M_DFP_RET_CODE_OK)
       {
           DebugP_logInfo("MMW demo failed rl_fecssRfFactoryCalDataGet");
           retVal = SystemP_FAILURE;
       }

       retVal = MmwDemo_calibSave(&gFactoryCalibDataStorage);
       if(retVal < 0){
           DebugP_logInfo("Failed Calibration Save");
       }


   }
   return retVal;
}

void mmwDemo_freeDmaChannels(EDMA_Handle edmaHandle)
{
    uint32_t   index;
    uint32_t  dmaCh, tcc, pram, shadow;
    for(index = 0; index < 64; index++)
    {
        dmaCh = index;
        tcc = index;
        pram = index;
        shadow = index;
        DPEDMA_freeEDMAChannel(edmaHandle, &dmaCh, &tcc, &pram, &shadow);
    }
    for(index = 0; index < 128; index++)
    {
        shadow = index;
        DebugP_assert(EDMA_freeParam(edmaHandle, &shadow) == SystemP_SUCCESS);
    }
    return;
}

void Mmwave_Test(void)
{
    MMWave_InitCfg        initCfg;
    MMWave_CtrlCfg        ctrlCfg;
    MMWave_OpenCfg        openCfg;
    MMWave_StrtCfg        strtCfg;
    int32_t               errCode;
    MMWave_CalibrationCfg calibrationCfg;
    int32_t               retVal;
    MMWave_ErrorLevel     errorLevel;
    int16_t               mmWaveErrorCode;
    int16_t               subsysErrorCode;
    int32_t               status;
    TaskP_Params          gMmwCtrlTaskParams; /* this need not be global variable */
    TaskP_Object          gMmwCtrlTask;

    /* Initialize the configuration: */
    memset((void *)&initCfg, 0, sizeof(MMWave_InitCfg));

    /* Initialize and setup the mmWave Control module */
    gMMWaveHandle = MMWave_init(&initCfg, &errCode);
    if (gMMWaveHandle == NULL)
    {
        /* Error: Unable to initialize the mmWave control module */
        MMWave_decodeError(errCode, &errorLevel, &mmWaveErrorCode, &subsysErrorCode);

        /* Debug Message: */
        DebugP_logError("Error Level: %s mmWave: %d Subsys: %d\n",
                        (errorLevel == MMWave_ErrorLevel_ERROR) ? "Error" : "Warning",
                        mmWaveErrorCode,
                        subsysErrorCode);
        return;
    }

    DebugP_logInfo("MMWave MSS Initialization\n");

    retVal = mmwDemo_flashInit();
    if (retVal < 0)
    {
        DebugP_logInfo("Error: Flash Initialization Failed!\r\n");
        return;
    }

    /* Configuring Number of Tx Antennas as 2 and Rx Antennas as 3 */
    initCfg.fecRFPwrCfgCmd.h_RxChCtrlBitMask = 0x1U;
    initCfg.fecRFPwrCfgCmd.h_TxChCtrlBitMask = 0x1U;
    initCfg.fecRFPwrCfgCmd.c_MiscCtrl        = 1U << M_RL_RF_MISC_CTRL_RDIF_CLK;

    /* Configure the FECSS RF block power ON/OFF */
    retVal = rl_fecssRfPwrOnOff(M_DFP_DEVICE_INDEX_0, &initCfg.fecRFPwrCfgCmd);
    if (retVal != M_DFP_RET_CODE_OK)
    {
        return;
    }

    retVal = mmwDemo_factoryCal();

    if (retVal != SystemP_SUCCESS)
    {
        DebugP_logInfo("SystemP_FAILURE");
        return;
    }


    TaskP_Params_init(&gMmwCtrlTaskParams);
    gMmwCtrlTaskParams.name      = "MMWAVE CTRL TASK";
    gMmwCtrlTaskParams.stackSize = APP_CTRL_TASK_STACK_SIZE;
    gMmwCtrlTaskParams.stack     = gMmwCtrlTskStack;
    gMmwCtrlTaskParams.priority  = APP_CTRL_TASK_PRI;
    gMmwCtrlTaskParams.args      = NULL;
    gMmwCtrlTaskParams.taskMain  = Mmwave_ctrlTask;

    status = TaskP_construct(&gMmwCtrlTask, &gMmwCtrlTaskParams);
    DebugP_assert(status == SystemP_SUCCESS);

    Mmwave_populateDefaultOpenCfg(&openCfg);
    Mmwave_populateDefaultChirpControlCfg(&ctrlCfg);

    if (MMWave_open(gMMWaveHandle, &openCfg, &errCode) < 0)
    {
        DebugP_logError("Error: mmWave open failed [Error code %d]\n", errCode);
        return;
    }

    if (MMWave_config(gMMWaveHandle, &ctrlCfg, &errCode) < 0)
    {
        DebugP_logError("Error: mmWave configuration failed [Error code %d]\n", errCode);
        return;
    }

    /* Populate the calibration configuration: */
    memset((void *)&calibrationCfg, 0, sizeof(MMWave_CalibrationCfg));
    Mmwave_populateDefaultCalibrationCfg(&calibrationCfg);

    // Configuring the Start Parameter
    strtCfg.frameTrigMode     = M_RL_SENS_FRAME_SW_TRIG; // SW trigger
    strtCfg.chirpStartSigLbEn = M_RL_SENS_CT_START_SIG_LB_DIS; // Disable LoopBack
    strtCfg.frameLivMonEn     = 0; // Disable all Live Monitors
    strtCfg.frameTrigTimerVal = 0;

    if (MMWave_start(gMMWaveHandle, &calibrationCfg, &strtCfg, &errCode) < 0)
    {
        DebugP_logError("Error: mmWave start failed [Error code %d]\n", errCode);
        return;
    }

    while (1)
    {
        SemaphoreP_pend(&chirpDoneSem, SystemP_WAIT_FOREVER);

        frameCounter += 1;

        edma_interrupt_transfer();

        status += HWA_setSoftwareTrigger(gHwaHandle);

        SemaphoreP_pend(&gHwaDoneSem, SystemP_WAIT_FOREVER);

        SemaphoreP_destruct(&gHwaDoneSem);

        findLocalMaxima();

        computeRange();

        rangeSensingPointCloud(cliCfg.rangeSensingCfg.numPeaks);

        transmitOutput();

        if (cliCfg.frameCfg.h_NumOfFrames != 0)
        {
            if (frameCounter == cliCfg.frameCfg.h_NumOfFrames)
            {
                break;
            }
        }
        Hwa_CommonReConfig();
    }

    status += HWA_enable(gHwaHandle, 0U);
    DebugP_assert(SystemP_SUCCESS == status);

    status += HWA_close(gHwaHandle);
    DebugP_assert(SystemP_SUCCESS == status);

    MMWave_stop(gMMWaveHandle, &errCode);
    MMWave_close (gMMWaveHandle, &errCode);
    MMWave_deinit(gMMWaveHandle, &errCode);

    return;
}

/**
 *  @b Description
 *  @n
 *      Test implementation
 *
 *  @retval
 *      Not Applicable.
 */
void Mmwave_TestLowPower (void)
{
    MMWave_InitCfg          initCfg;
    MMWave_CtrlCfg          ctrlCfg;
    MMWave_OpenCfg          openCfg;
    MMWave_StrtCfg          strtCfg;
    int32_t                 errCode;
    MMWave_CalibrationCfg   calibrationCfg;
    int32_t                 retVal;
    MMWave_ErrorLevel       errorLevel;
    int16_t                 mmWaveErrorCode;
    int16_t                 subsysErrorCode;
    int32_t status;
    TaskP_Params gMmwCtrlTaskParams; /* this need not be global variable */
    TaskP_Object gMmwCtrlTask;

    /* Initialize the configuration: */
    memset ((void *)&initCfg, 0, sizeof(MMWave_InitCfg));

    /* Initialize and setup the mmWave Control module */
    gMMWaveHandle = MMWave_init (&initCfg, &errCode);
    if (gMMWaveHandle == NULL)
    {
        /* Error: Unable to initialize the mmWave control module */
        MMWave_decodeError (errCode, &errorLevel, &mmWaveErrorCode, &subsysErrorCode);

        /* Debug Message: */
        DebugP_logError ("Error Level: %s mmWave: %d Subsys: %d\n",
                       (errorLevel == MMWave_ErrorLevel_ERROR) ? "Error" : "Warning",
                       mmWaveErrorCode, subsysErrorCode);
        return;
    }

    retVal = mmwDemo_flashInit();
    if (retVal < 0)
    {
         DebugP_logInfo("Error: Flash Initialization Failed!\r\n");
         return;
    }

    /* Configuring Number of Tx Antennas as 2 and Rx Antennas as 3 */
    initCfg.fecRFPwrCfgCmd.h_RxChCtrlBitMask = 0x1U;
    initCfg.fecRFPwrCfgCmd.h_TxChCtrlBitMask = 0x1U;
    initCfg.fecRFPwrCfgCmd.c_MiscCtrl = 1U << M_RL_RF_MISC_CTRL_RDIF_CLK;

    /* Configure the FECSS RF block power ON/OFF */
    retVal = rl_fecssRfPwrOnOff(M_DFP_DEVICE_INDEX_0, &initCfg.fecRFPwrCfgCmd);
    if(retVal != M_DFP_RET_CODE_OK)
    {
        return;
    }

    retVal = mmwDemo_factoryCal();

    if(retVal != SystemP_SUCCESS){
       DebugP_logInfo("SystemP_FAILURE");
       return;
    }


    TaskP_Params_init(&gMmwCtrlTaskParams);
    gMmwCtrlTaskParams.name = "MMWAVE CTRL TASK";
    gMmwCtrlTaskParams.stackSize = APP_CTRL_TASK_STACK_SIZE;
    gMmwCtrlTaskParams.stack = gMmwCtrlTskStack;
    gMmwCtrlTaskParams.priority = APP_CTRL_TASK_PRI;
    gMmwCtrlTaskParams.args = NULL;
    gMmwCtrlTaskParams.taskMain = Mmwave_ctrlTask;

    status = TaskP_construct(&gMmwCtrlTask, &gMmwCtrlTaskParams);
    DebugP_assert(status == SystemP_SUCCESS);

    Mmwave_populateDefaultOpenCfg (&openCfg);
    Mmwave_populateDefaultChirpControlCfg (&ctrlCfg);

    if (MMWave_open (gMMWaveHandle, &openCfg, &errCode) < 0)
    {
        DebugP_logError ("Error: mmWave open failed [Error code %d]\n", errCode);
        return;
    }

    if (MMWave_config (gMMWaveHandle, &ctrlCfg, &errCode) < 0)
    {
        DebugP_logError ("Error: mmWave configuration failed [Error code %d]\n", errCode);
        return;
    }

    /* Populate the calibration configuration: */
    memset ((void *)&calibrationCfg, 0, sizeof(MMWave_CalibrationCfg));
    Mmwave_populateDefaultCalibrationCfg (&calibrationCfg);

    // Configuring the Start Parameter
    strtCfg.frameTrigMode = M_RL_SENS_FRAME_SW_TRIG; // SW trigger
    strtCfg.chirpStartSigLbEn = M_RL_SENS_CT_START_SIG_LB_DIS; // Disable LoopBack
    strtCfg.frameLivMonEn = 0; //Disable all Live Monitors
    strtCfg.frameTrigTimerVal = 0;

    if (MMWave_start (gMMWaveHandle, &calibrationCfg,&strtCfg, &errCode) < 0)
    {
        DebugP_logError ("Error: mmWave start failed [Error code %d]\n", errCode);
        return;
    }

    SemaphoreP_pend(&chirpDoneSem, SystemP_WAIT_FOREVER);

    edma_interrupt_transfer();

    frameCounter += 1;

    status += HWA_setSoftwareTrigger(gHwaHandle);

    SemaphoreP_pend(&gHwaDoneSem, SystemP_WAIT_FOREVER);

    findLocalMaxima();

    computeRange();

    rangeSensingPointCloud(cliCfg.rangeSensingCfg.numPeaks);

    transmitOutput();

    demoEndTime = PRCMSlowClkCtrGet();

    demoTimeus =  (demoEndTime - demoStartTime)*(30.5);

    frmPrdus = (((cliCfg.frameCfg.w_FramePeriodicity) * (float)40000000)/1000.0) * 0.025;

    slpTimeus = (unsigned long long)(frmPrdus - demoTimeus);

    MMWave_stop (gMMWaveHandle, &errCode);
    MMWave_close (gMMWaveHandle, &errCode);
    MMWave_deinit(gMMWaveHandle, &errCode);

    SemaphoreP_destruct(&gHwaDoneSem);

    HWA_close(gHwaHandle);
    EDMA_close(gEdmaHandle[0]);

    Power_enablePolicy();
    Power_idleFunc(slpTimeus);
    Power_disablePolicy();

    return;

}

int32_t CLI_readLine(UART_Handle uartHandle, char *lineBuf, uint32_t bufSize){
    int32_t status = SystemP_FAILURE;

    if(uartHandle != NULL)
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
              if((readByte == 10) || (readByte == 13))
              {

                  lineBuf[numCharRead-1] = 0;

                  done = 1;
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
              done = 1;
          }
      }
   }
   return status;
}

void CLI_task(void)
{
    uint8_t                 cmdString[256];
    char*                   tokenizedArgs[40];
    char*                   ptrCLICommand;
    char                    delimitter[] = " \r\n";
    uint32_t                argIndex;
    int32_t                 cliStatus, status;

    int count = 0;
    while (1)
    {
        memset ((void *)&cmdString[0], 0, sizeof(cmdString));
        status = CLI_readLine(gUartHandle[0], (char*)&cmdString[0], 256);
        if(status != SystemP_SUCCESS)
        {
            DebugP_logInfo("Error reading\n");
        }

        memset ((void *)&tokenizedArgs, 0, sizeof(tokenizedArgs));
        argIndex      = 0;
        ptrCLICommand = (char*)&cmdString[0];

        if (cmdString[0]=='%' || cmdString[1]=='%')
        {
            continue;
        }

        cliStatus = -1;

        while (1)
        {
            tokenizedArgs[argIndex] = strtok(ptrCLICommand, delimitter);
            if (tokenizedArgs[argIndex] == NULL)
                break;

            argIndex++;
            if (argIndex >= 40)
                break;

            ptrCLICommand = NULL;
        }

        if (argIndex == 0)
            continue;

        if(strcmp(tokenizedArgs[0], "channelCfg") == 0)
        {
            cliCfg.channelCfg.h_RxChCtrlBitMask = atoi(tokenizedArgs[1]);
            cliCfg.channelCfg.h_TxChCtrlBitMask = atoi(tokenizedArgs[2]);
            cliCfg.channelCfg.c_MiscCtrl        = atoi(tokenizedArgs[3]);
            count += 1;
        }
        else if(strcmp(tokenizedArgs[0],"chirpComnCfg") == 0)
        {
            cliCfg.chirpComnCfg.c_DigOutputSampRate = atoi(tokenizedArgs[1]);
            cliCfg.chirpComnCfg.c_DigOutputBitsSel = atoi(tokenizedArgs[2]);
            cliCfg.chirpComnCfg.c_DfeFirSel        = atoi(tokenizedArgs[3]);
            cliCfg.chirpComnCfg.h_NumOfAdcSamples  = atoi(tokenizedArgs[4]);
            cliCfg.chirpComnCfg.c_ChirpTxMimoPatSel = atoi(tokenizedArgs[5]);
            cliCfg.chirpComnCfg.h_ChirpRampEndTime  = atof(tokenizedArgs[6]);
            cliCfg.chirpComnCfg.c_ChirpRxHpfSel     = atoi(tokenizedArgs[7]);

            count += 1;
        }
        else if(strcmp(tokenizedArgs[0], "chirpTimingCfg") == 0)
        {
           cliCfg.chirpTimingCfg.h_ChirpIdleTime = atof(tokenizedArgs[1]);
           cliCfg.chirpTimingCfg.h_ChirpAdcStartTime = atoi(tokenizedArgs[2]);
           cliCfg.chirpTimingCfg.xh_ChirpTxStartTime       = atof(tokenizedArgs[3]);
           cliCfg.chirpTimingCfg.xh_ChirpRfFreqSlope = atof(tokenizedArgs[4]);
           cliCfg.chirpTimingCfg.w_ChirpRfFreqStart = atof(tokenizedArgs[5]);

           count += 1;
        }

        else if(strcmp(tokenizedArgs[0], "frameCfg") == 0)
        {
            cliCfg.frameCfg.h_NumOfChirpsInBurst = atoi(tokenizedArgs[1]);
            cliCfg.frameCfg.c_NumOfChirpsAccum = atoi(tokenizedArgs[2]);
            cliCfg.frameCfg.w_BurstPeriodicity     = atof(tokenizedArgs[3]);
            cliCfg.frameCfg.h_NumOfBurstsInFrame  = atoi(tokenizedArgs[4]);
            cliCfg.frameCfg.w_FramePeriodicity = atof(tokenizedArgs[5]);
            cliCfg.frameCfg.h_NumOfFrames  = atoi(tokenizedArgs[6]);

            count += 1;
        }
        else if(strcmp(tokenizedArgs[0], "factoryCalibCfg") == 0)
        {
            cliCfg.factoryCalCfg.saveEnable = (uint32_t) atoi(tokenizedArgs[1]);
            cliCfg.factoryCalCfg.restoreEnable = (uint32_t) atoi(tokenizedArgs[2]);
            cliCfg.factoryCalCfg.rxGain = (uint32_t) atoi(tokenizedArgs[3]);
            cliCfg.factoryCalCfg.txBackoffSel = (uint32_t)(2 * atoi(tokenizedArgs[4]));
            sscanf(tokenizedArgs[5], "0x%x", &cliCfg.factoryCalCfg.flashOffset);

            count += 1;

        }
        else if(strcmp(tokenizedArgs[0], "rangeSensingCfg") == 0)
        {
            cliCfg.rangeSensingCfg.numPeaks = atoi(tokenizedArgs[1]);
            cliCfg.rangeSensingCfg.rangeOffset = atof(tokenizedArgs[2]);
            cliCfg.rangeSensingCfg.guardCells = atoi(tokenizedArgs[3]);
            cliCfg.rangeSensingCfg.trainingCells = (atoi(tokenizedArgs[4]));
            cliCfg.rangeSensingCfg.distanceThreshold = atof(tokenizedArgs[5]);

            numPeaks = cliCfg.rangeSensingCfg.numPeaks;

            count += 1;

        }
        else if(strcmp(tokenizedArgs[0], "guiMonitor") == 0){
            cliCfg.guiMonitorCfg.pointCloud = atoi(tokenizedArgs[1]);
            cliCfg.guiMonitorCfg.rangeProfile = atoi(tokenizedArgs[2]);
            cliCfg.guiMonitorCfg.stats = atoi(tokenizedArgs[6]);

            count += 1;
        }
        else if(strcmp(tokenizedArgs[0], "lowPowerCfg") == 0)
        {
            cliCfg.lowPowerCfg.isLowPower = atoi(tokenizedArgs[1]);

            count += 1;
        }

        if(count == 8)
        {

            rangeResolution = (3e8 * ((100.0/cliCfg.chirpComnCfg.c_DigOutputSampRate) * 1.e6)) /
                    (2.f * (cliCfg.chirpTimingCfg.xh_ChirpRfFreqSlope * 1.e12) * 2048);
            break;
        }


    }

}


void Mmwave_1DSensing(void* args)
{
    int32_t status = SystemP_SUCCESS;

    Drivers_open();
    Board_driversOpen();
    i2cHandle = gI2cHandle[CONFIG_I2C0];
    SensorConfig(i2cHandle);

    CLI_task();

    status = SemaphoreP_constructBinary(&frameDoneSem,0);
    DebugP_assert(SystemP_SUCCESS == status);

    status = SemaphoreP_constructBinary(&chirpDoneSem,0);
    DebugP_assert(SystemP_SUCCESS == status);

    if(ripple_registerChirpAvailInterrupt() != 0){
            DebugP_log("Failed to register Chirp Available interrupt\n");
            DebugP_assert(0);
    }

    if(mmwDemo_registerFrameStartInterrupt() != 0)
    {
            DebugP_log("Failed to register frame start interrupts\n");
            DebugP_assert(0);
    }

    if(cliCfg.lowPowerCfg.isLowPower == 1){
        while(1)
        {
            Mmwave_HwaInitConfig();

            Mmwave_TestLowPower();

            if (cliCfg.frameCfg.h_NumOfFrames != 0)
            {
                if (frameCounter == cliCfg.frameCfg.h_NumOfFrames)
                {
                    break;
                }
            }

        }
    }
    else{
        Mmwave_HwaInitConfig();

        Mmwave_Test();
    }

    Board_driversClose();
    Drivers_close();

}

/*
 * ISR Callback
 */
static void HWAFFT_doneCallback(void *arg)
{
    SemaphoreP_Object *doneSem;

    if(arg != NULL)
    {
        doneSem = (SemaphoreP_Object *)arg;
        SemaphoreP_post(doneSem);
    }

    return;
}
static void EDMA_regionIsrFxn(Edma_IntrHandle intrHandle, void *args)
{
    SemaphoreP_Object *semObjPtr = (SemaphoreP_Object *)args;
    DebugP_assert(semObjPtr != NULL);
    SemaphoreP_post(semObjPtr);
}


