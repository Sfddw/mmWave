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
#include <math.h>
#include <assert.h>
/* MCU Plus Include Files. */
#include <kernel/dpl/SemaphoreP.h>
#include <kernel/dpl/CacheP.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/HwiP.h>
#include <kernel/dpl/AddrTranslateP.h>
#include "FreeRTOS.h"
#include "task.h"
/* mmwave SDK files */
#include <control/mmwave/mmwave.h>
#include "mmw_cli.h"
#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#include "ti_board_config.h"
#include <FreeRTOS.h>
#include <task.h>
#include <semphr.h>
#include "drivers/power.h"
#include <drivers/prcm.h>
#include <utils/mathutils/mathutils.h>

#include <datapath/dpu/aoasvcproc/v0/aoasvcproc.h>

#include "source/motion_detect.h"
#include "mmw_res.h"
#include "source/dpc/dpc.h"
#include "source/mmwave_control/interrupts.h"
#include "source/calibrations/range_phase_bias_measurement.h"
#include "source/utils/mmw_demo_utils.h"

#include <datapath/dpu/zoomproc/v0/zoomproc.h>
#include "mmw_cli.h"

#define MAXSPISIZEFTDI (65536U)
extern uint32_t gpioBaseAddrLed, pinNumLed;

#define HWA_MAX_NUM_DMA_TRIG_CHANNELS 16

#define MMW_DEMO_MAJOR_MODE 0
#define MMW_DEMO_MINOR_MODE 1

#define LOW_PWR_MODE_DISABLE (0)
#define LOW_PWR_MODE_ENABLE (1)
#define LOW_PWR_TEST_MODE (2)

#define MAX_NUM_DETECTIONS          (MMWDEMO_OUTPUT_POINT_CLOUD_LIST_MAX_SIZE)

#define FRAME_REF_TIMER_CLOCK_MHZ  40

#define MMWDEMO_RFPARSER_SPEED_OF_LIGHT_IN_METERS_PER_SEC (3e8)

#define DPC_DPU_DPIF_DETMATRIX_FORMAT_2 2
#define MMW_DEMO_MAJOR_MODE 0
#define MMW_DEMO_MINOR_MODE 1

#define DPC_OBJDET_HWA_WINDOW_RAM_OFFSET 0
#define DPC_DPU_RANGEPROC_FFT_WINDOW_TYPE MATHUTILS_WIN_BLACKMAN
#define DPC_OBJDET_QFORMAT_RANGE_FFT 17
#define MMW_DEMO_TEST_ADC_BUFF_SIZE 1024  //maximum 128 real samples (int16_t), 3 Rx channels

#define MMWDEMO_RFPARSER_SPEED_OF_LIGHT_IN_METERS_PER_SEC (3e8)

extern MmwDemo_MSS_MCB gMmwMssMCB; 
extern MMWave_temperatureStats  tempStats;
extern uint8_t pgVersion;
extern float gTestMinMpdCentroid;

extern void mmwDemo_ProfileSwitchStateMachine();

/*! L3 RAM buffer for object detection DPC */
#define L3_MEM_SIZE (0x40000 + 160*1024)
extern uint8_t gMmwL3[L3_MEM_SIZE]  __attribute((section(".l3")));
/*! Local RAM buffer for object detection DPC */
#define MMWDEMO_OBJDET_CORE_LOCAL_MEM_SIZE ((8U+6U+4U+2U+8U) * 1024U)
extern uint8_t gMmwCoreLocMem[MMWDEMO_OBJDET_CORE_LOCAL_MEM_SIZE];
/*! Local RAM buffer for tracker */
#define MMWDEMO_OBJDET_CORE_LOCAL_MEM2_SIZE (25U * 1024U)
extern uint8_t gMmwCoreLocMem2[MMWDEMO_OBJDET_CORE_LOCAL_MEM2_SIZE];
/* User defined heap memory and handle */
#define MMWDEMO_OBJDET_CORE_LOCAL_MEM3_SIZE  (2*1024u)
extern uint8_t gMmwCoreLocMem3[MMWDEMO_OBJDET_CORE_LOCAL_MEM3_SIZE] __attribute__((aligned(HeapP_BYTE_ALIGNMENT)));

/* User defined heap memory and handle */
#define MMWDEMO_OBJDET_CORE_LOCAL_MEM3_SIZE  (2*1024u)
uint8_t gMmwCoreLocMem3[MMWDEMO_OBJDET_CORE_LOCAL_MEM3_SIZE] __attribute__((aligned(HeapP_BYTE_ALIGNMENT)));

void mmwDemo_dpcTask();

volatile unsigned long long test;
HWA_Handle hwaHandle;
DPU_DoaProc_HW_Resources  *hwRes;

DPU_RangeProcHWA_Config rangeProcDpuCfg;
DPU_ZoomProc_Config     zoomProcDpuCfg;

/** @brief Output Zoom peaks list size in number of elements */
uint8_t *zoomDftOut;
DPU_ZoomProc_Handle zoomProcDpuHandle;
CLI_ZoomCfg zoomCfg;
uint32_t  peak1DMag[MAX_ZOOM_PEAKS] = { 0 };
uint16_t gZoomInRbin, g1DPeakLoc[MAX_ZOOM_PEAKS], gPeakLocProc;
float peak1DDistance[MAX_ZOOM_PEAKS] = {0};
float peaksSnr[MAX_ZOOM_PEAKS] = {0};
float peaksNoise[MAX_ZOOM_PEAKS] = {0};

/*! @brief     EDMA interrupt objects for DPUs */
Edma_IntrObject     intrObj_rangeProc[2];
Edma_IntrObject  intrObj_zoomProc;
volatile int16_t refIndex = -1;

Level_Sensing_Output uartTlv;


/**
 *  @b Description
 *  @n
 *      The function allocates HWA DMA source channel from the pool
 *
 *  @param[in]  pool Handle to pool object.
 *
 *  @retval
 *      channel Allocated HWA trigger source channel
 */
uint8_t DPC_ObjDet_HwaDmaTrigSrcChanPoolAlloc(HwaDmaTrigChanPoolObj *pool)
{
    uint8_t channel = 0xFF;
    if(pool->dmaTrigSrcNextChan < HWA_MAX_NUM_DMA_TRIG_CHANNELS)
    {
        channel = pool->dmaTrigSrcNextChan;
        pool->dmaTrigSrcNextChan++;
    }
    return channel;
}

/**
 *  @b Description
 *  @n
 *      The function resets HWA DMA source channel pool
 *
 *  @param[in]  pool Handle to pool object.
 *
 *  @retval
 *      none
 */
void DPC_ObjDet_HwaDmaTrigSrcChanPoolReset(HwaDmaTrigChanPoolObj *pool)
{
    pool->dmaTrigSrcNextChan = 0;
}

/**
 *  @b Description
 *  @n
 *      Utility function for reseting memory pool.
 *
 *  @param[in]  pool Handle to pool object.
 *
 *  \ingroup DPC_OBJDET__INTERNAL_FUNCTION
 *
 *  @retval
 *      none.
 */
void DPC_ObjDet_MemPoolReset(MemPoolObj *pool)
{
    pool->currAddr = (uintptr_t)pool->cfg.addr;
    pool->maxCurrAddr = pool->currAddr;
}


/**
 *  @b Description
 *  @n
 *      Utility function for setting memory pool to desired address in the pool.
 *      Helps to rewind for example.
 *
 *  @param[in]  pool Handle to pool object.
 *  @param[in]  addr Address to assign to the pool's current address.
 *
 *  \ingroup DPC_OBJDET__INTERNAL_FUNCTION
 *
 *  @retval
 *      None
 */
static void DPC_ObjDet_MemPoolSet(MemPoolObj *pool, void *addr)
{
    pool->currAddr = (uintptr_t)addr;
    pool->maxCurrAddr = MAX(pool->currAddr, pool->maxCurrAddr);
}

/**
 *  @b Description
 *  @n
 *      Utility function for getting memory pool current address.
 *
 *  @param[in]  pool Handle to pool object.
 *
 *  \ingroup DPC_OBJDET__INTERNAL_FUNCTION
 *
 *  @retval
 *      pointer to current address of the pool (from which next allocation will
 *      allocate to the desired alignment).
 */
static void *DPC_ObjDet_MemPoolGet(MemPoolObj *pool)
{
    return((void *)pool->currAddr);
}

/**
 *  @b Description
 *  @n
 *      Utility function for getting maximum memory pool usage.
 *
 *  @param[in]  pool Handle to pool object.
 *
 *  \ingroup DPC_OBJDET__INTERNAL_FUNCTION
 *
 *  @retval
 *      Amount of pool used in bytes.
 */
uint32_t DPC_ObjDet_MemPoolGetMaxUsage(MemPoolObj *pool)
{
    return((uint32_t)(pool->maxCurrAddr - (uintptr_t)pool->cfg.addr));
}

/**
 *  @b Description
 *  @n
 *      Utility function for allocating from a static memory pool.
 *
 *  @param[in]  pool Handle to pool object.
 *  @param[in]  size Size in bytes to be allocated.
 *  @param[in]  align Alignment in bytes
 *
 *  \ingroup DPC_OBJDET__INTERNAL_FUNCTION
 *
 *  @retval
 *      pointer to beginning of allocated block. NULL indicates could not
 *      allocate.
 */
void *DPC_ObjDet_MemPoolAlloc(MemPoolObj *pool,
                              uint32_t size,
                              uint8_t align)
{
    void *retAddr = NULL;
    uintptr_t addr;

    addr = MEM_ALIGN(pool->currAddr, align);
    if ((addr + size) <= ((uintptr_t)pool->cfg.addr + pool->cfg.size))
    {
        retAddr = (void *)addr;
        pool->currAddr = addr + size;
        pool->maxCurrAddr = MAX(pool->currAddr, pool->maxCurrAddr);
    }

    return(retAddr);
}

/**
 *  @b Description
 *  @n
 *      Utility function to do a parabolic/quadratic fit on 3 input points
 *      and return the coordinates of the peak. This is used to accurately estimate
 *      range bias.
 *
 *  @param[in]  x Pointer to array of 3 elements representing the x-coordinate
 *              of the points to fit
 *  @param[in]  y Pointer to array of 3 elements representing the y-coordinate
 *              of the points to fit
 *  @param[out] xv Pointer to output x-coordinate of the peak value
 *  @param[out] yv Pointer to output y-coordinate of the peak value
 *
 *  @retval   None
 *
 */
void rangeBiasRxChPhaseMeasure_quadfit(float *x, float*y, float *xv, float *yv)
{
    float a, b, c, denom;
    float x0 = x[0];
    float x1 = x[1];
    float x2 = x[2];
    float y0 = y[0];
    float y1 = y[1];
    float y2 = y[2];

    denom = (x0 - x1)*(x0 - x2)*(x1 - x2);
    if (denom != 0.)
    {
        a = (x2 * (y1 - y0) + x1 * (y0 - y2) + x0 * (y2 - y1)) / denom;
        b = (x2*x2 * (y0 - y1) + x1*x1 * (y2 - y0) + x0*x0 * (y1 - y2)) / denom;
        c = (x1 * x2 * (x1 - x2) * y0 + x2 * x0 * (x2 - x0) * y1 + x0 * x1 * (x0 - x1) * y2) / denom;
    }
    else
    {
        *xv = x[1];
        *yv = y[1];
        return;
    }
    if (a != 0.)
    {
        *xv = -b/(2*a);
        *yv = c - b*b/(4*a);
    }
    else
    {
        *xv = x[1];
        *yv = y[1];
    }
}

void calculateSnrNoise(int16_t peakIndex, int16_t peakNumber){
    int16_t oneWindowSize = zoomCfg.guardCells + zoomCfg.trainingCells;
    int16_t leftStart = -1;
    int16_t leftEnd = -1;
    int16_t rightStart = -1;
    int16_t rightEnd = -1;
    int16_t noiseCells = 0;
    float windowNoise = 0.0;

    int16_t leftMinPeak = 6;
    int16_t rightMaxPeak = gMmwMssMCB.numRangeBins;

	// peak too close with the sensor, calculate only right side snr
    if(peakIndex <= leftMinPeak){
        rightStart = peakIndex + zoomCfg.guardCells + 1;
        rightEnd = peakIndex + oneWindowSize;

        for(int r = rightStart; r <= rightEnd; r++)
        {
            if(r < rightMaxPeak){
                windowNoise += gMmwMssMCB.rangeProfile[0][r];
                noiseCells += 1;
            }
            else{
                break;
            }
        }
    }
	// for all other scenarios, when peak is greater than leftMinPeak
    else{
        leftStart = peakIndex - zoomCfg.guardCells - 1;
        leftEnd = peakIndex - oneWindowSize;
        rightStart = peakIndex + zoomCfg.guardCells + 1;
        rightEnd = peakIndex + oneWindowSize;

        for(int l = leftStart; l >= leftEnd; l--){
            if(l > leftMinPeak){
                windowNoise += gMmwMssMCB.rangeProfile[0][l];
                noiseCells += 1;
            }
            else{
                break;
            }
        }

        for(int r = rightStart; r <= rightEnd; r++){
            if(r < rightMaxPeak){
                windowNoise += gMmwMssMCB.rangeProfile[0][r];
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

/**
*  @b Description
*  @n
*    Function to construct feature extract heap
*/
void featExtract_heapConstruct()
{
    HeapP_construct(&gMmwMssMCB.CoreLocalFeatExtractHeapObj, (void *) gMmwCoreLocMem3, MMWDEMO_OBJDET_CORE_LOCAL_MEM3_SIZE);
}

/**
*  @b Description
*  @n
*    Function to allocate memory for feature extract heap
*/
void *featExtract_malloc(uint32_t sizeInBytes)
{
    return HeapP_alloc(&gMmwMssMCB.CoreLocalFeatExtractHeapObj, sizeInBytes);
}

/**
*  @b Description
*  @n
*    Function to free memory from feature extract heap
*/
void featExtract_free(void *pFree, uint32_t sizeInBytes)
{
    HeapP_free(&gMmwMssMCB.CoreLocalFeatExtractHeapObj, pFree);
}

/**
*  @b Description
*  @n
*    Function to get memory usage stats of feature extract heap object
*/
uint32_t featExtract_memUsage()
{
    uint32_t usedMemSizeInBytes;
    HeapP_MemStats heapStats;

    HeapP_getHeapStats(&gMmwMssMCB.CoreLocalFeatExtractHeapObj, &heapStats);
    usedMemSizeInBytes = sizeof(gMmwCoreLocMem3) - heapStats.availableHeapSpaceInBytes;

    return usedMemSizeInBytes;
}

/**
*  @b Description
*  @n
*    Select coordinates of active virtual antennas and calculate the size of the 2D virtual antenna pattern,
*    i.e. number of antenna rows and number of antenna columns.
*/
void MmwDemo_calcActiveAntennaGeometry()
{
    int32_t txInd, rxInd, ind;
    int32_t rowMax, colMax;
    int32_t rowMin, colMin;
    /* Select only active antennas */
    ind = 0;
    for (txInd = 0; txInd < gMmwMssMCB.numTxAntennas; txInd++)
    {
        for (rxInd = 0; rxInd < gMmwMssMCB.numRxAntennas; rxInd++)
        {
            gMmwMssMCB.activeAntennaGeometryCfg.ant[ind] = gMmwMssMCB.antennaGeometryCfg.ant[gMmwMssMCB.rxAntOrder[rxInd] + (txInd * SYS_COMMON_NUM_RX_CHANNEL)];
            ind++;
        }
    }

    /* Calculate virtual antenna 2D array size */
    ind = 0;
    rowMax = 0;
    colMax = 0;
    rowMin = 127;
    colMin = 127;
    for (txInd = 0; txInd < gMmwMssMCB.numTxAntennas; txInd++)
    {
        for (rxInd = 0; rxInd < gMmwMssMCB.numRxAntennas; rxInd++)
        {
            if (gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].row > rowMax)
            {
                rowMax = gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].row;
            }
            if (gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].col > colMax)
            {
                colMax = gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].col;
            }
            if (gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].row < rowMin)
            {
                rowMin = gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].row;
            }
            if (gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].col < colMin)
            {
                colMin = gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].col;
            }
            ind++;
        }
    }
    ind = 0;
    for (txInd = 0; txInd < gMmwMssMCB.numTxAntennas; txInd++)
    {
        for (rxInd = 0; rxInd < gMmwMssMCB.numRxAntennas; rxInd++)
        {
            gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].row -= rowMin;
            gMmwMssMCB.activeAntennaGeometryCfg.ant[ind].col -= colMin;
            ind++;
        }
    }
    gMmwMssMCB.numAntRow = rowMax - rowMin + 1;
    gMmwMssMCB.numAntCol = colMax - colMin + 1;
}

void levelSensingPointCloud(uint32_t numPoints){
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
            uartTlv.levelSensingOutput[j].y = (float)(peak1DDistance[i]);
            uartTlv.levelSensingOutput[j].snr  = (float)(peaksSnr[i]);
            uartTlv.levelSensingOutput[j].noise  = (float)(peaksNoise[i]);

            j+=1;

        }
        i+=1;
    }
    refIndex = -1;
}

/**
*  @b Description
*  @n
*    Range processing DPU Initialization
*/
void rangeProc_dpuInit()
{
    int32_t errorCode = 0;
    DPU_RangeProcHWA_InitParams initParams;
    initParams.hwaHandle = hwaHandle;

    /* generate the dpu handler*/
    gMmwMssMCB.rangeProcDpuHandle = DPU_RangeProcHWA_init(&initParams, &errorCode);
    if (gMmwMssMCB.rangeProcDpuHandle == NULL)
    {
        CLI_write("Error: RangeProc DPU initialization returned error %d\n", errorCode);
        DebugP_assert(0);
        return;
    }
}


/**
 *  @b Description
 *  @n
 *    Zoom processing DPU Initialization
 */
void zoomProc_dpuInit()
{
    int32_t                 errorCode = 0;
    DPU_ZoomProc_InitParams initParams;
    initParams.hwaHandle = hwaHandle;

    /* generate the dpu handler*/
    zoomProcDpuHandle = DPU_ZoomProc_init(&initParams, &errorCode);
    if (zoomProcDpuHandle == NULL)
    {
        CLI_write("Error: ZoomProc DPU initialization returned error %d\n", errorCode);
        DebugP_assert(0);
        return;
    }
}


/**
 *  @b Description
 *  @n
 *    Based on the configuration, set up the zoom processing DPU configurations
 */
int32_t ZoomProc_setProfile()
{
    int32_t                    retVal    = 0;
    DPU_ZoomProc_HW_Resources *pHwConfig = &zoomProcDpuCfg.hwRes;
    DPU_ZoomProc_StaticConfig *params;
    // uint32_t index;
    // uint32_t bytesPerRxChan;

    /* Rangeproc DPU */
    pHwConfig = &zoomProcDpuCfg.hwRes;
    params    = &zoomProcDpuCfg.staticCfg;

    memset((void *)&zoomProcDpuCfg, 0, sizeof(DPU_ZoomProc_Config));

    params->lowPowerMode = gMmwMssMCB.lowPowerMode;

    /* hwi configuration */
    pHwConfig = &zoomProcDpuCfg.hwRes;

    /* HWA configurations, not related to per test, common to all test */
    pHwConfig->hwaCfg.paramSetStartIdx = DPU_RANGEPROCHWA_NUM_HWA_PARAM_SETS;
    pHwConfig->hwaCfg.numParamSet      = DPU_ZOOMPROC_NUM_HWA_PARAM_SETS;

    pHwConfig->hwaCfg.dataInputMode  = DPU_ZoomProc_InputMode_HWA_INTERNAL_MEM;
    pHwConfig->hwaCfg.dmaTrigSrcChan = DPC_ObjDet_HwaDmaTrigSrcChanPoolAlloc(&gMmwMssMCB.HwaDmaChanPoolObj);

    /* edma configuration */
    pHwConfig->edmaHandle = gEdmaHandle[0];
    /* edma configuration depends on the interleave or non-interleave */

    /* adc buffer buffer, format fixed, interleave, size will change */
    params->ADCBufData.dataProperty.dataFmt                = DPIF_DATAFORMAT_REAL16;
    params->ADCBufData.dataProperty.adcBits                = 2U; // 12-bit only
    params->ADCBufData.dataProperty.numChirpsPerChirpEvent = 1U;
    params->ADCBufData.data = (void *)CSL_APP_HWA_ADCBUF_RD_U_BASE;
    
   

    zoomDftOut = (uint8_t *)DPC_ObjDet_MemPoolAlloc(&gMmwMssMCB.L3RamObj,
                                                               MMW_DEMO_TEST_ADC_BUFF_SIZE,
                                                               sizeof(uint32_t));
    if (zoomDftOut == NULL)
    {
        retVal = DPC_OBJECTDETECTION_ENOMEM__L3_RAM_ADC_TEST_BUFF;
        goto exit;
    }

    gMmwMssMCB.rangeProfile[0] = DPC_ObjDet_MemPoolAlloc(&gMmwMssMCB.L3RamObj,
                                                         gMmwMssMCB.numRangeBins * sizeof(uint32_t),
                                                         sizeof(uint32_t));
    if (gMmwMssMCB.rangeProfile[0] == NULL)
    {
        retVal = DPC_OBJECTDETECTION_ENOMEM__CORE_LOCAL_RAM_RANGE_PROFILE;
        goto exit;
    }

    pHwConfig->zoomDftOut = (cmplx32ImRe_t *)zoomDftOut;

    params->isTestMode         = false;
    params->numTxAntennas      = (uint8_t)gMmwMssMCB.numTxAntennas;
    params->numVirtualAntennas = (uint8_t)(gMmwMssMCB.numTxAntennas * gMmwMssMCB.numRxAntennas);
    params->numRangeBins       = gMmwMssMCB.numRangeBins;
    params->numChirpsPerFrame  = 1; // gMmwMssMCB.frameCfg.h_NumOfBurstsInFrame * gMmwMssMCB.frameCfg.h_NumOfChirpsInBurst;

    params->freqRes            = (gMmwMssMCB.adcSamplingRate * 1.0e6) / (gMmwMssMCB.profileComCfg.h_NumOfAdcSamples);
    params->zoomRngFactor      = (float)((3.0e8) / (2.0 * (gMmwMssMCB.chirpSlope * 1.0e12)));
    params->interpFactor       = (zoomCfg.zoomInSize >> mathUtils_ceilLog2(gMmwMssMCB.profileComCfg.h_NumOfAdcSamples));
    params->numDftBins         = (2 * zoomCfg.numRbinsZoomOneSide * params->interpFactor);
    params->zoomFftSize        = zoomCfg.zoomInSize;
    params->zoomSamplesOneSide = zoomCfg.numRbinsZoomOneSide;
    gPeakLocProc               = g1DPeakLoc[0]; // 0
    params->peakLoc            = (uint16_t *)&gPeakLocProc;

    if ((params->numTxAntennas == 1) && (gMmwMssMCB.frameCfg.h_NumOfBurstsInFrame != 1))
    {
        retVal = DPC_OBJECTDETECTION_EINVAL_CFG;
        goto exit;
    }
    if ((params->numTxAntennas == 1) && (gMmwMssMCB.isBpmEnabled))
    {
        retVal = DPC_OBJECTDETECTION_EINVAL_CFG;
        goto exit;
    }

    params->ADCBufData.dataProperty.numAdcSamples = gMmwMssMCB.profileComCfg.h_NumOfAdcSamples;
    params->ADCBufData.dataProperty.interleave    = DPIF_RXCHAN_NON_INTERLEAVE_MODE;

    /* Data Input EDMA */
    pHwConfig->edmaInCfg.dataIn.channel       = DPC_OBJDET_DPU_ZOOMPROC_EDMAIN_CH;
    pHwConfig->edmaInCfg.dataIn.channelShadow = DPC_OBJDET_DPU_ZOOMPROC_EDMAIN_SHADOW;
    pHwConfig->edmaInCfg.dataIn.eventQueue    = DPC_OBJDET_DPU_ZOOMPROC_EDMAIN_EVENT_QUE;

    pHwConfig->edmaInCfg.dataInSignature.channel       = DPC_OBJDET_DPU_ZOOMPROC_EDMAIN_SIG_CH;
    pHwConfig->edmaInCfg.dataInSignature.channelShadow = DPC_OBJDET_DPU_ZOOMPROC_EDMAIN_SIG_SHADOW;
    pHwConfig->edmaInCfg.dataInSignature.eventQueue    = DPC_OBJDET_DPU_ZOOMPROC_EDMAIN_SIG_EVENT_QUE;

    pHwConfig->intrObj = &intrObj_zoomProc;

    /* Data Output EDMA */
    pHwConfig->edmaOutCfg.dataOutZoom.channel       = DPC_OBJDET_DPU_ZOOMPROC_EDMAOUT_CH;
    pHwConfig->edmaOutCfg.dataOutZoom.channelShadow = DPC_OBJDET_DPU_ZOOMPROC_EDMAOUT_SIG_SHADOW;
    pHwConfig->edmaOutCfg.dataOutZoom.eventQueue    = DPC_OBJDET_DPU_ZOOMPROC_EDMAOUT_EVENT_QUE;

    pHwConfig->zoomDftOutSize = params->numDftBins * sizeof(cmplx32ImRe_t);

    gZoomInRbin           = 0; // to be updated based on 1D FFT or predefined peak bin number
    pHwConfig->zoomInRbin = (uint16_t *)&gZoomInRbin;

    /* For point cloud compression over UART: set the cloud point units and reciprocal values */
    gMmwMssMCB.pointCloudToUart.pointUint.xyzUnit     = (params->freqRes * params->zoomRngFactor * params->numRangeBins) / 32768.0; // (params->rangeStep * params->numRangeBins) / 32768.0;
    gMmwMssMCB.pointCloudToUart.pointUint.dopplerUnit = 0; //(params->dopplerStep * params->numDopplerBins/2) / 32768.0;
    gMmwMssMCB.pointCloudToUart.pointUint.snrUint     = 0.25;
    gMmwMssMCB.pointCloudToUart.pointUint.noiseUint   = 1.0;
    gMmwMssMCB.pointCloudUintRecip.xyzUnit            = 1. / gMmwMssMCB.pointCloudToUart.pointUint.xyzUnit;
    gMmwMssMCB.pointCloudUintRecip.dopplerUnit        = 0; // 1. / gMmwMssMCB.pointCloudToUart.pointUint.dopplerUnit;
    gMmwMssMCB.pointCloudUintRecip.snrUint            = 1. / gMmwMssMCB.pointCloudToUart.pointUint.snrUint; // scale 0.1 since in the CFAR DPU structure it is in 0.1 dB
    gMmwMssMCB.pointCloudUintRecip.noiseUint          = 1. / gMmwMssMCB.pointCloudToUart.pointUint.noiseUint; // scale 0.1 since in the CFAR DPU structure it is in 0.1 dB

exit:
    return retVal;
}


/**
 *  @b Description
 *  @n
 *        Function configuring zoom processing DPU
 */
void mmwDemo_zoomProcConfig()
{
    int32_t retVal = 0;

    retVal = ZoomProc_setProfile();
    if (retVal < 0)
    {
        CLI_write("Error in setting up zoom profile:%d \n", retVal);
        DebugP_assert(0);
    }

    retVal = DPU_ZoomProc_config(zoomProcDpuHandle, &zoomProcDpuCfg);
    if (retVal < 0)
    {
        CLI_write("Error: Zoom DPU config return error:%d \n", retVal);
        DebugP_assert(0);
    }
}

/**
 *  @b Description
 *  @n
 *      Function to determine three highest local maxima,
 *      from the 1D range FFT output. This is then used as
 *      the zoom in range bin, by the zoomproc DPU.
 */
void mmwDemo_FindLocalMaxima()
{

    cmplx32ImRe_t *rngProfPtr;
    float          rngProf;
    uint32_t        tempLocalMax;
    uint32_t        iMag1, iMag2, iMag3;
    uint32_t       positionFlag, i, j;
    // int16_t  peak1DMag[3]; //Array for magnitudes of top 3 peaks

    for (i = 0; i < MAX_ZOOM_PEAKS; i++)
    {
        g1DPeakLoc[i] = 0;
        peak1DMag[i]  = 0.0;
    }

    rngProfPtr = (cmplx32ImRe_t *)gMmwMssMCB.radarCube[0].data;

    for (i = 0; i < gMmwMssMCB.numRangeBins; i++)
    {
        if(gMmwMssMCB.frameCfg.c_NumOfChirpsAccum != 0){
            rngProf = sqrtf((float)((rngProfPtr->real>>6) * (rngProfPtr->real>>6)) +
                                           (float)((rngProfPtr->imag>>6) * (rngProfPtr->imag>>6)));
        }

        else{
            rngProf = sqrtf((float)((rngProfPtr->real) * (rngProfPtr->real)) +
                                           (float)((rngProfPtr->imag) * (rngProfPtr->imag)));
        }

        gMmwMssMCB.rangeProfile[0][i] = (uint32_t)fabs(rngProf);
		
        if (i == 0)
        {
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

            // local maxima check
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

        if (tempLocalMax > peak1DMag[MAX_ZOOM_PEAKS - 1])
        {
            positionFlag = 0;

            for (j = MAX_ZOOM_PEAKS - 1; j > 0; j--)
            {
                if (tempLocalMax < peak1DMag[j - 1])
                {
                    positionFlag = j;
                    break;
                }
            }

            // Push existing indices back by one to make room for new index
            for (j = MAX_ZOOM_PEAKS - 1; j > positionFlag; j--)
            {
                peak1DMag[j]  = peak1DMag[j - 1];
                g1DPeakLoc[j] = g1DPeakLoc[j - 1];
            }

            // store the index
            peak1DMag[positionFlag]  = tempLocalMax;
            g1DPeakLoc[positionFlag] = i - 1;
        }

        rngProfPtr++;
	}
}

/**
*  @b Description
*  @n
*    Based on the configuration, set up the range processing DPU configurations
*/
int32_t RangeProc_configParser()
{

    int32_t retVal = 0;
    DPU_RangeProcHWA_HW_Resources *pHwConfig = &rangeProcDpuCfg.hwRes;
    DPU_RangeProcHWA_StaticConfig  * params;
    uint32_t index;
    uint32_t bytesPerRxChan;

    /* Rangeproc DPU */
    pHwConfig = &rangeProcDpuCfg.hwRes;
    params = &rangeProcDpuCfg.staticCfg;

    memset((void *)&rangeProcDpuCfg, 0, sizeof(DPU_RangeProcHWA_Config));

    params->enableMajorMotion = gMmwMssMCB.enableMajorMotion;
    params->enableMinorMotion = gMmwMssMCB.enableMinorMotion;

    params->numFramesPerMinorMotProc = gMmwMssMCB.sigProcChainCfg.numFrmPerMinorMotProc;
    params->numMinorMotionChirpsPerFrame = gMmwMssMCB.sigProcChainCfg.numMinorMotionChirpsPerFrame;
    params->frmCntrModNumFramesPerMinorMot = gMmwMssMCB.frmCntrModNumFramesPerMinorMot;
    params->lowPowerMode = gMmwMssMCB.lowPowerMode;

    gMmwMssMCB.frmCntrModNumFramesPerMinorMot++;
    if(gMmwMssMCB.frmCntrModNumFramesPerMinorMot == gMmwMssMCB.sigProcChainCfg.numFrmPerMinorMotProc)
    {
        gMmwMssMCB.frmCntrModNumFramesPerMinorMot = 0;
    }

    /* hwi configuration */
    pHwConfig = &rangeProcDpuCfg.hwRes;

    /* HWA configurations, not related to per test, common to all test */
    pHwConfig->hwaCfg.paramSetStartIdx = 0;
    pHwConfig->hwaCfg.numParamSet = DPU_RANGEPROCHWA_NUM_HWA_PARAM_SETS;
    pHwConfig->hwaCfg.hwaWinRamOffset  = DPC_OBJDET_HWA_WINDOW_RAM_OFFSET;
    pHwConfig->hwaCfg.hwaWinSym = 1;
    pHwConfig->hwaCfg.dataInputMode = DPU_RangeProcHWA_InputMode_ISOLATED;
    pHwConfig->hwaCfg.dmaTrigSrcChan[0] = DPC_ObjDet_HwaDmaTrigSrcChanPoolAlloc(&gMmwMssMCB.HwaDmaChanPoolObj);
    pHwConfig->hwaCfg.dmaTrigSrcChan[1] = DPC_ObjDet_HwaDmaTrigSrcChanPoolAlloc(&gMmwMssMCB.HwaDmaChanPoolObj);


    /* edma configuration */
    pHwConfig->edmaHandle  = gEdmaHandle[0];
    /* edma configuration depends on the interleave or non-interleave */

    /* windowing buffer is fixed, size will change*/
    params->windowSize = sizeof(uint32_t) * ((gMmwMssMCB.profileComCfg.h_NumOfAdcSamples +1 ) / 2); //symmetric window, for real samples
    params->window =  (int32_t *)DPC_ObjDet_MemPoolAlloc(&gMmwMssMCB.CoreLocalRamObj,
                                                         params->windowSize,
                                                         sizeof(uint32_t));
    if (params->window == NULL)
    {
        retVal = DPC_OBJECTDETECTION_ENOMEM__CORE_LOCAL_RAM_RANGE_HWA_WINDOW;
        goto exit;
    }

    /* adc buffer buffer, format fixed, interleave, size will change */
    params->ADCBufData.dataProperty.dataFmt = DPIF_DATAFORMAT_REAL16;
    params->ADCBufData.dataProperty.adcBits = 2U; // 12-bit only
    params->ADCBufData.dataProperty.numChirpsPerChirpEvent = 1U;
    params->ADCBufData.data = (void *)CSL_APP_HWA_ADCBUF_RD_U_BASE;
    params->numTxAntennas = (uint8_t) gMmwMssMCB.numTxAntennas;
    params->numVirtualAntennas = (uint8_t) (gMmwMssMCB.numTxAntennas * gMmwMssMCB.numRxAntennas);
    params->numRangeBins = gMmwMssMCB.numRangeBins;
    params->numChirpsPerFrame = gMmwMssMCB.frameCfg.h_NumOfBurstsInFrame * gMmwMssMCB.frameCfg.h_NumOfChirpsInBurst;
    params->numDopplerChirpsPerFrame = params->numChirpsPerFrame/params->numTxAntennas;

    if ((params->numTxAntennas == 1) && (gMmwMssMCB.frameCfg.h_NumOfBurstsInFrame !=1))
    {
        retVal = DPC_OBJECTDETECTION_EINVAL_CFG;
        goto exit;
    }
    if ((params->numTxAntennas == 1) && (gMmwMssMCB.isBpmEnabled))
    {
        retVal = DPC_OBJECTDETECTION_EINVAL_CFG;
        goto exit;
    }

    if (params->enableMajorMotion)
    {
        params->numDopplerChirpsPerProc = params->numDopplerChirpsPerFrame;
    }
    else
    {
        params->numDopplerChirpsPerProc = params->numFramesPerMinorMotProc * params->numMinorMotionChirpsPerFrame;
    }

    params->isBpmEnabled = gMmwMssMCB.isBpmEnabled;
    /* windowing */
    params->ADCBufData.dataProperty.numRxAntennas = (uint8_t) gMmwMssMCB.numRxAntennas;
    params->ADCBufData.dataSize = gMmwMssMCB.profileComCfg.h_NumOfAdcSamples * params->ADCBufData.dataProperty.numRxAntennas * 4 ;
    params->ADCBufData.dataProperty.numAdcSamples = gMmwMssMCB.profileComCfg.h_NumOfAdcSamples;

    if (!gMmwMssMCB.oneTimeConfigDone)
    {
        mathUtils_genWindow((uint32_t *)params->window,
                            (uint32_t) params->ADCBufData.dataProperty.numAdcSamples,
                            params->windowSize/sizeof(uint32_t),
                            DPC_DPU_RANGEPROC_FFT_WINDOW_TYPE,
                            DPC_OBJDET_QFORMAT_RANGE_FFT);
    }

    params->rangeFFTtuning.fftOutputDivShift = 8;
    params->rangeFFTtuning.numLastButterflyStagesToScale = 0; /* no scaling needed as ADC is 16-bit and we have 8 bits to grow */
    params->rangeFftSize = mathUtils_pow2roundup(params->ADCBufData.dataProperty.numAdcSamples);

    bytesPerRxChan = params->ADCBufData.dataProperty.numAdcSamples * sizeof(uint16_t);
    bytesPerRxChan = (bytesPerRxChan + 15) / 16 * 16;

    for (index = 0; index < SYS_COMMON_NUM_RX_CHANNEL; index++)
    {
        params->ADCBufData.dataProperty.rxChanOffset[index] = index * bytesPerRxChan;
    }

    params->ADCBufData.dataProperty.interleave = DPIF_RXCHAN_NON_INTERLEAVE_MODE;
    /* Data Input EDMA */
    pHwConfig->edmaInCfg.dataIn.channel         = DPC_OBJDET_DPU_RANGEPROC_EDMAIN_CH;
    pHwConfig->edmaInCfg.dataIn.channelShadow[0]   = DPC_OBJDET_DPU_RANGEPROC_EDMAIN_SHADOW_PING;
    pHwConfig->edmaInCfg.dataIn.channelShadow[1]   = DPC_OBJDET_DPU_RANGEPROC_EDMAIN_SHADOW_PONG;
    pHwConfig->edmaInCfg.dataIn.eventQueue      = DPC_OBJDET_DPU_RANGEPROC_EDMAIN_EVENT_QUE;
    pHwConfig->edmaInCfg.dataInSignature.channel         = DPC_OBJDET_DPU_RANGEPROC_EDMAIN_SIG_CH;
    pHwConfig->edmaInCfg.dataInSignature.channelShadow   = DPC_OBJDET_DPU_RANGEPROC_EDMAIN_SIG_SHADOW;
    pHwConfig->edmaInCfg.dataInSignature.eventQueue      = DPC_OBJDET_DPU_RANGEPROC_EDMAIN_SIG_EVENT_QUE;
    pHwConfig->intrObj = intrObj_rangeProc;

    /* Data Output EDMA */
    pHwConfig->edmaOutCfg.path[0].evtDecim.channel = DPC_OBJDET_DPU_RANGEPROC_EVT_DECIM_PING_CH;
    pHwConfig->edmaOutCfg.path[0].evtDecim.channelShadow[0] = DPC_OBJDET_DPU_RANGEPROC_EVT_DECIM_PING_SHADOW_0;
    pHwConfig->edmaOutCfg.path[0].evtDecim.channelShadow[1] = DPC_OBJDET_DPU_RANGEPROC_EVT_DECIM_PING_SHADOW_1;
    pHwConfig->edmaOutCfg.path[0].evtDecim.eventQueue = DPC_OBJDET_DPU_RANGEPROC_EVT_DECIM_PING_EVENT_QUE;

    pHwConfig->edmaOutCfg.path[1].evtDecim.channel = DPC_OBJDET_DPU_RANGEPROC_EVT_DECIM_PONG_CH;
    pHwConfig->edmaOutCfg.path[1].evtDecim.channelShadow[0] = DPC_OBJDET_DPU_RANGEPROC_EVT_DECIM_PONG_SHADOW_0;
    pHwConfig->edmaOutCfg.path[1].evtDecim.channelShadow[1] = DPC_OBJDET_DPU_RANGEPROC_EVT_DECIM_PONG_SHADOW_1;
    pHwConfig->edmaOutCfg.path[1].evtDecim.eventQueue = DPC_OBJDET_DPU_RANGEPROC_EVT_DECIM_PONG_EVENT_QUE;

    pHwConfig->edmaOutCfg.path[0].dataOutMinor.channel = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MINOR_PING_CH;
    pHwConfig->edmaOutCfg.path[0].dataOutMinor.channelShadow = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MINOR_PING_SHADOW;
    pHwConfig->edmaOutCfg.path[0].dataOutMinor.eventQueue = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MINOR_PING_EVENT_QUE;

    pHwConfig->edmaOutCfg.path[1].dataOutMinor.channel = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MINOR_PONG_CH;
    pHwConfig->edmaOutCfg.path[1].dataOutMinor.channelShadow = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MINOR_PONG_SHADOW;
    pHwConfig->edmaOutCfg.path[1].dataOutMinor.eventQueue = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MINOR_PONG_EVENT_QUE;

    pHwConfig->edmaOutCfg.path[0].dataOutMajor.channel = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MAJOR_PING_CH;
    pHwConfig->edmaOutCfg.path[0].dataOutMajor.channelShadow = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MAJOR_PING_SHADOW;
    pHwConfig->edmaOutCfg.path[0].dataOutMajor.eventQueue = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MAJOR_PING_EVENT_QUE;

    pHwConfig->edmaOutCfg.path[1].dataOutMajor.channel = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MAJOR_PONG_CH;
    pHwConfig->edmaOutCfg.path[1].dataOutMajor.channelShadow = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MAJOR_PONG_SHADOW;
    pHwConfig->edmaOutCfg.path[1].dataOutMajor.eventQueue = DPC_OBJDET_DPU_RANGEPROC_EDMAOUT_MAJOR_PONG_EVENT_QUE;

    /* Radar cube Minor Motion*/
    if (params->enableMinorMotion)
    {
        gMmwMssMCB.radarCube[1].dataSize = params->numRangeBins * params->numVirtualAntennas * sizeof(cmplx16ReIm_t) * params->numDopplerChirpsPerProc;
        gMmwMssMCB.radarCube[1].data  = (cmplx16ImRe_t *) DPC_ObjDet_MemPoolAlloc(&gMmwMssMCB.L3RamObj,
                                                                                     gMmwMssMCB.radarCube[1].dataSize,
                                                                                     sizeof(uint32_t));
        if(gMmwMssMCB.radarCube[1].data == NULL)
        {
            retVal = DPC_OBJECTDETECTION_ENOMEM__L3_RAM_RADAR_CUBE;
            goto exit;
        }

    }
    else
    {
        gMmwMssMCB.radarCube[1].data  = NULL;
        gMmwMssMCB.radarCube[1].dataSize = 0;
    }
    gMmwMssMCB.radarCube[1].datafmt = DPIF_RADARCUBE_FORMAT_6;
    rangeProcDpuCfg.hwRes.radarCubeMinMot = gMmwMssMCB.radarCube[1];

    /* Radar cube Major Motion*/
    if (params->enableMajorMotion)
    {

        gMmwMssMCB.radarCube[0].dataSize = params->numRangeBins * params->numVirtualAntennas * sizeof(cmplx32ReIm_t) * params->numDopplerChirpsPerProc;
        gMmwMssMCB.radarCube[0].data  = (cmplx32ImRe_t *) DPC_ObjDet_MemPoolAlloc(&gMmwMssMCB.L3RamObj,
                                                                               gMmwMssMCB.radarCube[0].dataSize,
                                                                               2 * sizeof(uint32_t));
        if(gMmwMssMCB.radarCube[0].data == NULL)
        {
            retVal = DPC_OBJECTDETECTION_ENOMEM__L3_RAM_RADAR_CUBE;
            goto exit;
        }


    }
    else
    {
        gMmwMssMCB.radarCube[0].data  = NULL;
        gMmwMssMCB.radarCube[0].dataSize = 0;
    }
    gMmwMssMCB.radarCube[0].datafmt = DPIF_RADARCUBE_FORMAT_6;
    rangeProcDpuCfg.hwRes.radarCube = gMmwMssMCB.radarCube[0];

exit:
    return retVal;
}

/**
*  @b Description
*  @n
*        Function configuring range processing DPU
*/
void mmwDemo_rangeProcConfig()
{
    int32_t retVal = 0;

    retVal = RangeProc_configParser();
    if (retVal < 0)
    {
        CLI_write("Error in setting up range profile:%d \n", retVal);
        DebugP_assert(0);
    }

    retVal = DPU_RangeProcHWA_config(gMmwMssMCB.rangeProcDpuHandle, &rangeProcDpuCfg);
    if (retVal < 0)
    {
        CLI_write("Error: RANGE DPU config return error:%d \n", retVal);
		DebugP_assert(0);
    }
}

/*For debugging purposes*/
#if 0
volatile int16_t gTest1Tx[16][4];
volatile uint32_t gTest1TxCntr=0;
#endif

/**
*  @b Description
*  @n
*        Function initiliazing all indvidual DPUs
*/
void DPC_Init()
{
    /* hwa, edma, and DPU initialization*/

    /* Register Frame Start Interrupt */
    if(mmwDemo_registerFrameStartInterrupt() != 0){
        CLI_write("Error: Failed to register frame start interrupts\n");
        DebugP_assert(0);
    }
/*For debugging purposes*/
#if 0
    if(mmwDemo_registerChirpAvailableInterrupts() != 0){
        CLI_write("Failed to register chirp available interrupts\n");
        DebugP_assert(0);
    }
    mmwDemo_registerChirpInterrupt();
    mmwDemo_registerBurstInterrupt();
#endif
    int32_t status = SystemP_SUCCESS;

    /* Shared memory pool */
    gMmwMssMCB.L3RamObj.cfg.addr = (void *)&gMmwL3[0];
    gMmwMssMCB.L3RamObj.cfg.size = sizeof(gMmwL3);

    /* Local memory pool */
    gMmwMssMCB.CoreLocalRamObj.cfg.addr = (void *)&gMmwCoreLocMem[0];
    gMmwMssMCB.CoreLocalRamObj.cfg.size = sizeof(gMmwCoreLocMem);

    /* Memory pool for the tracker */
    HeapP_construct(&gMmwMssMCB.CoreLocalTrackerHeapObj, (void *) gMmwCoreLocMem2, MMWDEMO_OBJDET_CORE_LOCAL_MEM2_SIZE);

    /* Memory pool for the feature extraction */
    featExtract_heapConstruct();

    hwaHandle = HWA_open(0, NULL, &status);
    if (hwaHandle == NULL)
    {
        CLI_write("Error: Unable to open the HWA Instance err:%d\n", status);
        DebugP_assert(0);
    }

    rangeProc_dpuInit();
    zoomProc_dpuInit();
}

/**
*  @b Description
*  @n

*        Function configuring all DPUs
*/
void DPC_Config()
{

    /*TODO Cleanup: MMWLPSDK-237*/
    
    DPC_ObjDet_MemPoolReset(&gMmwMssMCB.L3RamObj);
    DPC_ObjDet_MemPoolReset(&gMmwMssMCB.CoreLocalRamObj);
    DPC_ObjDet_HwaDmaTrigSrcChanPoolReset(&gMmwMssMCB.HwaDmaChanPoolObj);


    /*Allocate memory for point cloud */
    gMmwMssMCB.cfarDetObjOut = (DPIF_PointCloudCartesianExt *) DPC_ObjDet_MemPoolAlloc(&gMmwMssMCB.L3RamObj,
                                                                                       MAX_NUM_DETECTIONS * sizeof(DPIF_PointCloudCartesianExt),
                                                                                       sizeof(uint32_t));
    if (gMmwMssMCB.cfarDetObjOut == NULL)
    {
        CLI_write("DPC configuration: memory allocation failed\n");
        DebugP_assert(0);
    }

    gMmwMssMCB.dpcObjOut = (DPIF_PointCloudCartesian *) DPC_ObjDet_MemPoolAlloc(&gMmwMssMCB.L3RamObj,
                                                                                       MAX_NUM_DETECTIONS * sizeof(DPIF_PointCloudCartesian),
                                                                                       sizeof(uint32_t));
    if (gMmwMssMCB.dpcObjOut == NULL)
    {
        CLI_write("DPC configuration: memory allocation failed\n");
        DebugP_assert(0);
    }

    gMmwMssMCB.dpcObjSideInfo = (DPIF_PointCloudSideInfo *) DPC_ObjDet_MemPoolAlloc(&gMmwMssMCB.L3RamObj,
                                                                                       MAX_NUM_DETECTIONS * sizeof(DPIF_PointCloudSideInfo),
                                                                                       sizeof(uint32_t));
    if (gMmwMssMCB.dpcObjSideInfo == NULL)
    {
        CLI_write("DPC configuration: memory allocation failed\n");
        DebugP_assert(0);
    }
    /* Configure DPUs */
    mmwDemo_rangeProcConfig();
    mmwDemo_zoomProcConfig();

    if (!gMmwMssMCB.oneTimeConfigDone)
    {

        /* Report RAM usage */
        gMmwMssMCB.memUsage.CoreLocalRamUsage = DPC_ObjDet_MemPoolGetMaxUsage(&gMmwMssMCB.CoreLocalRamObj);
        gMmwMssMCB.memUsage.L3RamUsage = DPC_ObjDet_MemPoolGetMaxUsage(&gMmwMssMCB.L3RamObj);
        HeapP_getHeapStats(&gMmwMssMCB.CoreLocalTrackerHeapObj, &gMmwMssMCB.memUsage.trackerHeapStats);

        gMmwMssMCB.memUsage.L3RamTotal = gMmwMssMCB.L3RamObj.cfg.size;
        gMmwMssMCB.memUsage.CoreLocalRamTotal = gMmwMssMCB.CoreLocalRamObj.cfg.size;
    
        if(gMmwMssMCB.lowPowerMode == LOW_PWR_MODE_DISABLE)
        {
            DebugP_log(" ========== Memory Stats ==========\n");
            DebugP_log("%20s %12s %12s %12s\n", " ", "Size", "Used", "Free");

            DebugP_log("%20s %12d %12d %12d\n", "L3",
                      sizeof(gMmwL3),
                      gMmwMssMCB.memUsage.L3RamUsage,
                      sizeof(gMmwL3) - gMmwMssMCB.memUsage.L3RamUsage);

            DebugP_log("%20s %12d %12d %12d\n", "Local",
                      sizeof(gMmwCoreLocMem),
                      gMmwMssMCB.memUsage.CoreLocalRamUsage,
                      sizeof(gMmwCoreLocMem) - gMmwMssMCB.memUsage.CoreLocalRamUsage);
            DebugP_log("%20s %12d %12d %12d\n", "Tracker",
                      sizeof(gMmwCoreLocMem2),
                      sizeof(gMmwCoreLocMem2) - gMmwMssMCB.memUsage.trackerHeapStats.availableHeapSpaceInBytes,
                      gMmwMssMCB.memUsage.trackerHeapStats.availableHeapSpaceInBytes);
            DebugP_log("%20s %12d %12d %12d\n", "FeatExt",
                      sizeof(gMmwCoreLocMem3),
                      featExtract_memUsage(),
                      sizeof(gMmwCoreLocMem3) - featExtract_memUsage());
        }
    }

#if (CLI_REMOVAL==1)
    /* Trigger CLI init completion for one time config done */
    SemaphoreP_post(&gMmwMssMCB.dpcCfgDoneSemHandle);
#endif

}

/**
 *  @b Description
 *  @n  DPC processing chain execute function.
 *
*/
void DPC_Execute(){
    int32_t retVal;
    int32_t errCode = 0;
    int32_t i;
	uint32_t level_meas;
    DPU_ZoomProc_OutParams     outParmsZoomproc;
	uint16_t                   interpFactor;
    DPU_RangeProcHWA_OutParams outParms;
    DPC_ObjectDetection_ExecuteResult *result = &gMmwMssMCB.dpcResult;
    uint32_t numDetectedPoints[2]; //numDetectedPoints[0] - Number of points in major motion detection, numDetectedPoints[0] - Number of points in minor motion detection,
    #if (SPI_ADC_DATA_STREAMING==1)
    MCSPI_Transaction   spiTransaction;
    int32_t             transferOK;
    uint32_t totalSizeToTfr,tempSize;
    uint8_t count;
    #endif
 

    /* give initial trigger for the first frame */
    errCode = DPU_RangeProcHWA_control(gMmwMssMCB.rangeProcDpuHandle,
                 DPU_RangeProcHWA_Cmd_triggerProc, NULL, 0);
    if(errCode < 0)
    {
        CLI_write("Error: Range control execution failed [Error code %d]\n", errCode);
    }


    result->objOut = gMmwMssMCB.dpcObjOut;
    result->objOutSideInfo = gMmwMssMCB.dpcObjSideInfo;

    while(true){

        memset((void *)&outParms, 0, sizeof(DPU_RangeProcHWA_OutParams));
        retVal = DPU_RangeProcHWA_process(gMmwMssMCB.rangeProcDpuHandle, &outParms);
        if(retVal != 0){
            CLI_write("DPU_RangeProcHWA_process failed with error code %d", retVal);
            DebugP_assert(0);
        }

        /***************************ADC Streaming Via SPI***********************************************************/

        #if (SPI_ADC_DATA_STREAMING==1)

            if( gMmwMssMCB.spiADCStream == 1)
            {
                uint32_t* adc_data = (uint32_t*)adcbuffer;
                totalSizeToTfr = adcDataPerFrame;
                tempSize = adcDataPerFrame;
                count = 0;
                while(totalSizeToTfr > 0)
                {
                    if(totalSizeToTfr > MAXSPISIZEFTDI)
                    {
                        tempSize=MAXSPISIZEFTDI;
                    }
                    else
                    {
                        tempSize = totalSizeToTfr;
                    }
                    
                    MCSPI_Transaction_init(&spiTransaction);
                    spiTransaction.channel  = gConfigMcspi0ChCfg[0].chNum;
                    spiTransaction.dataSize = 32;
                    spiTransaction.csDisable = TRUE;
                    spiTransaction.count    = tempSize/4;
                    spiTransaction.txBuf    = (void *)(&adc_data[(MAXSPISIZEFTDI/4)*count]);
                    spiTransaction.rxBuf    = NULL;
                    spiTransaction.args     = NULL;

                    GPIO_pinWriteLow(gpioBaseAddrLed, pinNumLed);
                
                    transferOK = MCSPI_transfer(gMcspiHandle[CONFIG_MCSPI0], &spiTransaction);
                    
                    if(transferOK != 0)
                    {
                        CLI_write("SPI Raw Data Transfer Failed\r\n");
                    }
                    GPIO_pinWriteHigh(gpioBaseAddrLed, pinNumLed);
                    totalSizeToTfr  =   totalSizeToTfr  -   tempSize;
                    count++;
                }

            }
        #endif
    /********************************************************************/
        #if (ENABLE_GPADC==1U)
       // Read the GPADC Data

        MMWave_readGPADC(&gMmwMssMCB.GPADCVal[0],&gMmwMssMCB.GPADCVal[1]);
       //CLI_write("\r\n GPADC 1 Reading: %f\r\n",gMmwMssMCB.GPADCVal[0]);
       //CLI_write("\r\n GPADC 2 Reading: %f\r\n",gMmwMssMCB.GPADCVal[1]);
        #endif

       // Read the temperature
        MMWave_getTemperatureReport(&tempStats);
        
        #if (ENABLE_MONITORS==1)
        // If atleast one monitor is enabled.
        if(gMmwMssMCB.rfMonEnbl != 0)
        {
            // Enable Monitors configured (They have to be enabled only during frame idle time)
            MMWave_enableMonitors(gMmwMssMCB.ctrlHandle);
        }
        /* If Synth Frequency Monitor is enabled read the value*/
        if((gMmwMssMCB.sensorStart.frameLivMonEn & 0x1) == 0x1)
        {
            gMmwMssMCB.rfMonRes.synthFreqres = MMWaveMon_getSynthFreqMonres();
            #if (PRINT_MON_RES == 1)
            CLI_write("Synth Frequency monitor: %x \r\n",gMmwMssMCB.rfMonRes.synthFreqres.status);
            #endif
        }

        /* If Rx Sat Live Monitor is enabled read the value*/
        if((gMmwMssMCB.sensorStart.frameLivMonEn & 0x2) == 0x2)
        {
            /*Base Address of Rx Saturation Live Monitor Results */
            uint32_t *baseAddrRxSatLive; 
            gMmwMssMCB.rfMonRes.rxSatLiveres.rxSatLivePtr = MMWaveMon_getRxSatLiveMonres(); 
            /*Each chirp will have 1 byte data for each RX, max 4 RX is supported (4th Rx is reserved)*/
            for (int i=0; i<(gMmwMssMCB.frameCfg.h_NumOfChirpsInBurst * gMmwMssMCB.frameCfg.h_NumOfBurstsInFrame);i+=1U)
            {
                /* Incrementing Address by 32 bits */
                baseAddrRxSatLive = gMmwMssMCB.rfMonRes.rxSatLiveres.rxSatLivePtr + i;
                /*Checking Rx Saturation Live Monitor status*/
                if(*baseAddrRxSatLive==0)
                {
                    gMmwMssMCB.rfMonRes.status_rxSatLive=0x1; // No Saturation
                }
                else
                {
                    gMmwMssMCB.rfMonRes.status_rxSatLive=0x0;
                    break;
                }
            }
            #if (PRINT_MON_RES == 1)
            if(gMmwMssMCB.rfMonRes.status_rxSatLive == 0)
            {
                CLI_write("Rx Saturation Live monitor: Saturation is occurring \r\n");
            }
            else
            {
                CLI_write("Rx Saturation Live monitor: No Saturation  \r\n");
            }
            #endif
        }
        #endif
        
        /* Chirping finished start interframe processing */
        gMmwMssMCB.stats.interFrameStartTimeStamp = Cycleprofiler_getTimeStamp();
        gMmwMssMCB.stats.chirpingTime_us = (gMmwMssMCB.stats.interFrameStartTimeStamp - gMmwMssMCB.stats.frameStartTimeStamp)/FRAME_REF_TIMER_CLOCK_MHZ;

        if((gMmwMssMCB.lowPowerMode == LOW_PWR_MODE_ENABLE) || (gMmwMssMCB.lowPowerMode == LOW_PWR_TEST_MODE))
        {
            //Shutdown the FECSS after chirping
            // Retain FECSS Code Memory
            int32_t err;

            if(pgVersion==1)
            {
                PRCMSetSRAMRetention((PRCM_FEC_PD_SRAM_CLUSTER_2 | PRCM_FEC_PD_SRAM_CLUSTER_3), PRCM_SRAM_LPDS_RET);
            }
            else
            {
                PRCMSetSRAMRetention((PRCM_FEC_PD_SRAM_CLUSTER_1), PRCM_SRAM_LPDS_RET);
            }

            //Reset The FrameTimer for next frame
            HW_WR_REG32(CSL_APP_RCM_U_BASE + CSL_APP_RCM_BLOCKRESET2, 0x1c0);
            for(int i =0;i<10;i++)
            {
                test = PRCMSlowClkCtrGet();
            }
            HW_WR_REG32(CSL_APP_RCM_U_BASE + CSL_APP_RCM_BLOCKRESET2, 0x0);
            #if (ENABLE_MONITORS==1)
            // If atleast one monitor is enabled ,wait till monitors are complete
            if(gMmwMssMCB.rfMonEnbl != 0)
            {
                SemaphoreP_pend(&gMmwMssMCB.rfmonSemHandle, SystemP_WAIT_FOREVER);
            }
            #endif
            // MMW Closure in preparation for Low power state
            MMWave_stop(gMmwMssMCB.ctrlHandle,&err);
            MMWave_close(gMmwMssMCB.ctrlHandle,&err);
            MMWave_deinit(gMmwMssMCB.ctrlHandle,&err);
            /* As the Frame timer is reset, Capture the Inter Frame Start Time again */
            gMmwMssMCB.stats.interFrameStartTimeStamp = Cycleprofiler_getTimeStamp();
        }


        numDetectedPoints[MMW_DEMO_MAJOR_MODE] = 0;

        /* Trigger zoomproc DPUs subsequently */
        memset((void *)&outParmsZoomproc, 0, sizeof(DPU_ZoomProc_OutParams));

        interpFactor = (zoomCfg.zoomInSize >> mathUtils_ceilLog2(gMmwMssMCB.profileComCfg.h_NumOfAdcSamples));

        mmwDemo_FindLocalMaxima();

        for (i = 0; i < zoomCfg.numPeaksZoom + 1; i++)
        {
            gPeakLocProc = g1DPeakLoc[i];

            if (g1DPeakLoc[i] < zoomCfg.numRbinsZoomOneSide)
            {
                gZoomInRbin = 0;
            }

            else if (g1DPeakLoc[i] > (gMmwMssMCB.numRangeBins - zoomCfg.numRbinsZoomOneSide))
            {
                gZoomInRbin = (gMmwMssMCB.numRangeBins - 2 * zoomCfg.numRbinsZoomOneSide) * interpFactor;
            }

            else
            {
                gZoomInRbin = (g1DPeakLoc[i] - zoomCfg.numRbinsZoomOneSide) * interpFactor; // = 32(P-1) + K - 64
            }

            retVal = DPU_ZoomProc_process(zoomProcDpuHandle, &outParmsZoomproc);
            if (retVal != 0)
            {
                CLI_write("DPU_ZoomProc_process failed with error code %d", retVal);
                DebugP_assert(0);
            }

            level_meas = (uint32_t)roundf(outParmsZoomproc.zoomRangeMeas * 10000); // zoom meas in m rounded to fourth digit i.e., 0.1mm

            gMmwMssMCB.cfarDetObjOut[i].x        = 0;
            gMmwMssMCB.cfarDetObjOut[i].y        = level_meas / 10000.0; // zoom meas in m
            gMmwMssMCB.cfarDetObjOut[i].z        = 0;
            gMmwMssMCB.cfarDetObjOut[i].velocity = 0;

            calculateSnrNoise(gPeakLocProc, i);
            gMmwMssMCB.cfarDetObjOut[i].snr      = (float)(peaksSnr[i]);
            gMmwMssMCB.cfarDetObjOut[i].noise    = (float)(peaksNoise[i]);

            if((gMmwMssMCB.cfarDetObjOut[i].y - zoomCfg.rangeOffset) > 0){
                peak1DDistance[i] = gMmwMssMCB.cfarDetObjOut[i].y - zoomCfg.rangeOffset;
            }
            else{
                peak1DDistance[i] = 0;
            }

            if((gMmwMssMCB.cfarDetObjOut[i].y - zoomCfg.rangeOffset) <= zoomCfg.distanceThreshold){
                    refIndex = i;
            }
        }

        numDetectedPoints[MMW_DEMO_MINOR_MODE] = 0;

        result->numObjOutMajor = numDetectedPoints[MMW_DEMO_MAJOR_MODE];
        result->numObjOutMinor = numDetectedPoints[MMW_DEMO_MINOR_MODE];

        result->numObjOut = zoomCfg.numPeaksZoom;


        if(gMmwMssMCB.guiMonSel.pointCloud == 1)
        {                         
            levelSensingPointCloud(result->numObjOut);
        }
        
        /* Give initial trigger for the next frame */
        retVal = DPU_RangeProcHWA_control(gMmwMssMCB.rangeProcDpuHandle,
                    DPU_RangeProcHWA_Cmd_triggerProc, NULL, 0);
        if(retVal < 0)
        {
            CLI_write("Error: DPU_RangeProcHWA_control failed with error code %d", retVal);
            DebugP_assert(0);
        }


        /* Interframe processing finished */
        gMmwMssMCB.stats.interFrameEndTimeStamp = Cycleprofiler_getTimeStamp();
        gMmwMssMCB.outStats.interFrameProcessingTime = (gMmwMssMCB.stats.interFrameEndTimeStamp - gMmwMssMCB.stats.interFrameStartTimeStamp)/FRAME_REF_TIMER_CLOCK_MHZ;

        /* Trigger UART task to send TLVs to host */
        SemaphoreP_post(&gMmwMssMCB.tlvSemHandle);
    }
}
