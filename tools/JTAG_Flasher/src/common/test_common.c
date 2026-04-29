/*
 *   @file  qspiflash_testCommon.c
 *
 *   @brief
 *      Unit Test code for the MibSpi Driver
 *
 *  \par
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

/* BIOS/XDC Include Files. */
#include <xdc/std.h>
#include <xdc/cfg/global.h>
#include <xdc/runtime/IHeap.h>
#include <xdc/runtime/System.h>
#include <xdc/runtime/Error.h>
#include <xdc/runtime/Memory.h>
#include <ti/sysbios/BIOS.h>
#include <ti/sysbios/knl/Task.h>
#include <ti/sysbios/knl/Event.h>
#include <ti/sysbios/knl/Semaphore.h>
#include <ti/sysbios/knl/Clock.h>
#include <ti/sysbios/heaps/HeapBuf.h>
#include <ti/sysbios/heaps/HeapMem.h>
#include <ti/sysbios/knl/Event.h>
#include <ti/sysbios/family/arm/v7a/Pmu.h>

/* mmWave SK Include Files: */
#include <ti/common/sys_common.h>
#include <ti/drivers/qspiflash/qspiflash.h>
#include <ti/drivers/pinmux/pinmux.h>
#include <ti/drivers/osal/HwiP.h>
#include <ti/drivers/esm/esm.h>

/* TOP RCM register file */
#include <ti/drivers/soc/include/reg_toprcm.h>
#include <ti/drivers/soc/soc.h>
#include <ti/drivers/dma/dma.h>

/* MCPI logger include files */
#include <ti/utils/testlogger/logger.h>

#define TEST_DATA_LENGTH 4096U
#define APP_SIZE_MAX_KB  384U
#define APP_SIZE_MAX     (uint32_t)(APP_SIZE_MAX_KB * 1024U)


    /**
     * @brief
     *  Initialize the MCPI Log Message Buffer
     */
    MCPI_LOGBUF_INIT(9216);

/*! L3 RAM for Tx data buffer */
//#pragma DATA_SECTION(gAppL3Buff, ".l3Data");
#pragma LOCATION(gAppL3Buff, 0x51020000);
#pragma DATA_ALIGN(gAppL3Buff, 64);
uint8_t gAppL3Buff[APP_SIZE_MAX];

QSPI_Handle gQSPIDrv = (QSPI_Handle)NULL;

/* Macro used in test */
#define SWAP_BYTES_IN_HALFWORD(x) (((x & 0xff) << 8) | ((x >> 8) & 0xff))
#define SWAP_BYTES_IN_WORD(x)     (((x & 0xff) << 24) | ((x & 0xff00) << 8) | ((x & 0xff0000) >> 8) | ((x >> 24) & 0xff))

/***************** JTAG Flasher *****************/
#define FLASH_OVER_JTAG


/**************************************************************************
 *************************** QSPI Test Functions *******************************
 **************************************************************************/

/**
 *  @b Description
 *  @n
 *      This function starts a PMU counter .
 *
 *   @param[in] counter             Counter id used for benchmarking
 *
 *  @retval
 *      Not Applicable.
 */
void Test_benchmarkStart(counter)
{
    /* Initialize counter to count cycles */
    Pmu_configureCounter(counter, 0x11, FALSE);

    /* Reset PMU counter */
    Pmu_resetCount(counter);

    /* Start PMU counter */
    Pmu_startCounter(counter);
}

/**
 *  @b Description
 *  @n
 *      This function stops a PMU counter and returns the current counter value.
 *
 *   @param[in] counter             Counter id used for benchmarking
 *
 *  @retval
 *      Current PMU counter value.
 */
uint32_t Test_benchmarkStop(counter)
{
    /* Stop PMU counter */
    Pmu_stopCounter(counter);

    /* Read PMU counter */
    return (Pmu_getCount(counter));
}

/**
 *  @b Description
 *  @n
 *      System Initialization Task which initializes the various
 *      components in the system.
 *
 *   @param[in] arg0               Task Arg0
 *   @param[in] arg1               Task Arg1
 *
 *  @retval
 *      Not Applicable.
 */
void Test_initTask(UArg arg0, UArg arg1)
{
    int32_t           retVal    = 0;
    uint32_t          flashAddr = 0U;
    SPIFLASH_devID    devId;
    volatile uint32_t index, ij;
    uint32_t          testDataLen = 0U;
    uint8_t          *readDataArray;
    QSPI_Params       QSPIParams;
    QSPIFlash_Handle  QSPIFlashHandle = NULL;
    // uint32_t        dmaChan = 10;
    char name[16] = { 0 };
    char testCase[128];

    volatile uint32_t *spare3REG = (uint32_t *)0xFFFFE1F8;

    /* Write SPARE3 with 0xAAAAAAAA to notify User that application is ready and it can write
       MetaImage file content to L3 memory (0x51000000) */
    *spare3REG = 0xAAAAAAAA;

    /**************************************************************************
     * Test: MCPI_Initialize
     **************************************************************************/
    /* Initialize MCPI logger framework */
    MCPI_Initialize();

    /* Initialize the QSPI Driver */
    QSPI_init();

    /* Initialize the QSPI Flash */
    QSPIFlash_init();

    /* Open QSPI driver */
    QSPI_Params_init(&QSPIParams);

    /* Set the QSPI peripheral clock to 200MHz  */
    QSPIParams.qspiClk = 200 * 1000000U;

    /* Running at 40MHz QSPI bit rate
    * QSPI bit clock rate derives from QSPI peripheral clock(qspiClk)
    and divide clock internally down to bit clock rate
    BitClockRate = qspiClk/divisor(=5, setup by QSPI driver internally)
    */
    QSPIParams.bitRate = 40 * 1000000U;

    QSPIParams.clkMode = QSPI_CLOCK_MODE_0;


    gQSPIDrv = QSPI_open(&QSPIParams, &retVal);

    if (gQSPIDrv == NULL)
    {
        printf("QSPI_open failed with error=%d\n", retVal);
        goto Exit;
    }

    readDataArray = Memory_alloc(NULL, TEST_DATA_LENGTH, 64, NULL);
    if (readDataArray == NULL)
    {
        printf("Test array allocation failed\n");
    }
    else
    {
        printf("Test array allocation -> 0x%x\n\n", readDataArray);
    }


    /**************************************************************************
     * Test: Re-open for additional tests
     **************************************************************************/
    QSPIFlashHandle = QSPIFlash_open(gQSPIDrv, &retVal);
    if (QSPIFlashHandle == NULL)
    {
        MCPI_setFeatureTestResult("QSPIFlash re-Open API ", MCPI_TestResult_FAIL);
        goto Exit;
    }
    else
    {
        MCPI_setFeatureTestResult("QSPIFlash re-Open API ", MCPI_TestResult_PASS);
    }

    /**************************************************************************
     * Test: Read ID API test
     **************************************************************************/

    /* Get SPI Flash id */
    QSPIFlash_getDeviceID(QSPIFlashHandle, &devId);

    if (devId.Manufacture == SPANSION_DEV)
    {
        snprintf(name, 16, "%s", "SPANSION");
    }
    else if (devId.Manufacture == MACRONIX_DEV)
    {
        snprintf(name, 16, "%s", "MACRONIX");
    }
    else
    {
        snprintf(name, 16, "%s", "UNKNOWN");
    }

    /* Log device information */
    snprintf(testCase, 128, "QSPIFlash Read Id API: Manufacture %s(0x%x), device type = 0x%x, capacity = 0x%x", name, devId.Manufacture, devId.device, devId.capacity);

    if ((devId.Manufacture != 0U) && (devId.capacity != 0U))
    {
        MCPI_setFeatureTestResult(testCase, MCPI_TestResult_PASS);
    }
    else
    {
        MCPI_setFeatureTestResult(testCase, MCPI_TestResult_FAIL);
        goto Exit;
    }

    /**************************************************************************
     * Test: single write, single read
     **************************************************************************/

    flashAddr = QSPIFlash_getExtFlashAddr(QSPIFlashHandle);

    /* Set flash address for  the test */
    flashAddr   = flashAddr; // + 0x180000U;
    testDataLen = 256 * 4U;

    while (*spare3REG != 0)
        ;

    for (index = 0; index < APP_SIZE_MAX_KB; index += 4)
    {
        /* Erase a sector for 4KB size */
        QSPIFlash_sectorErase(QSPIFlashHandle, flashAddr);

        for (ij = 0; ij < 4; ij++)
        {
            QSPIFlash_singleWrite(QSPIFlashHandle, flashAddr, testDataLen, (uint8_t *)&gAppL3Buff[(index + ij) * testDataLen]);

            QSPIFlash_singleRead(QSPIFlashHandle, flashAddr, testDataLen, (uint8_t *)&readDataArray[0]);

            /* Check data */
            retVal = memcmp((void *)&gAppL3Buff[(index + ij) * testDataLen], (void *)&readDataArray[0], testDataLen);

            if (retVal == 0)
            {
                *spare3REG = 0x55555555U;
            }
            else
            {
                *spare3REG = 0x1F1F1F1FU;
                System_printf("QSPIFlash single Wr/Rd comparison failed @[%d KB] \n", index + ij);
                while (1)
                    ;
            }

            flashAddr += testDataLen;
        }
    }

#if 0
    /*** Compare whole sFLash content with L3 memory */
    flashAddr = QSPIFlash_getExtFlashAddr(QSPIFlashHandle);
    index = 0;

    for (ij = 0; ij < APP_SIZE_MAX_KB; ij++)
    {
        QSPIFlash_singleRead(QSPIFlashHandle, flashAddr, testDataLen, (uint8_t *)&readDataArray[0]);

        /* Check data */
        retVal = memcmp((void *)&gAppL3Buff[(index+ij)*testDataLen], (void *)&readDataArray[0], testDataLen) ;

        if(retVal == 0)
        {
            *spare3REG = 0x55555555U;
        }
        else
        {
            *spare3REG = 0x1F1F1F1FU;
            System_printf("sFlash comparison failed after Wr/Rd!\n");
            while(1);
        }

        flashAddr += testDataLen;
    }
#endif
Exit:
    /* Graceful shutdown */
    QSPIFlash_close(QSPIFlashHandle);
    System_printf("Debug: QSPIFlash Instance has been closed successfully\n");

    QSPI_close(gQSPIDrv);
    System_printf("Debug: QSPI has been closed successfully\n");

    System_printf("Debug: QSPIFlash Test is done!\n");

    MCPI_setTestResult();

    /* After test all done, terminate DSP by calling BIOS_exit().
        This is required by MCPI test framework script.
        MCPI test framework script waits for DSP halt,
        if DSP doesn't halt, script will wait until timeout then claim test fail.
     */
    BIOS_exit(0);

    return;
}
