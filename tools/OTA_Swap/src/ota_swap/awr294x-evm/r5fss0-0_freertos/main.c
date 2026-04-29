/*
 *  Copyright (C) 2018-2021 Texas Instruments Incorporated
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

#include <stdlib.h>
#include <stdio.h>
#include <kernel/dpl/DebugP.h>
#include "ti_drivers_config.h"
#include "ti_board_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#include "FreeRTOS.h"
#include "task.h"
#include <drivers/bootloader.h>
#include <drivers/bootloader/bootloader_can.h>
#include <drivers/bootloader/bootloader_flash.h>
#include <drivers/bootloader/bootloader_uniflash.h>
#include <drivers/hsmclient/soc/awr294x/hsmRtImg.h>

#define MAIN_TASK_PRI  (configMAX_PRIORITIES-1)

#define MAIN_TASK_SIZE (16384U/sizeof(configSTACK_DEPTH_TYPE))

#define MMWDEMO_UPDATE_TASK_STACK_SIZE (4*1024U)

#define MMWDEMO_UART_DATA_EXPORT_TASK_STACK_SIZE (4*1024U)

#define MMWDEMO_UPDATE_TASK_PRIORITY              5

#define APP_UART_BUFSIZE              (200U)
#define APP_UART_RECEIVE_BUFSIZE      (1U)

uint8_t gUartBuffer[APP_UART_BUFSIZE];
uint8_t gUartReceiveBuffer[APP_UART_RECEIVE_BUFSIZE];
volatile uint32_t gNumBytesRead = 0U, gNumBytesWritten = 0U;

#define APP_UART_ASSERT_ON_FAILURE(transferOK, transaction) \
    do { \
        if((SystemP_SUCCESS != (transferOK)) || (UART_TRANSFER_STATUS_SUCCESS != transaction.status)) \
        { \
            DebugP_assert(FALSE); /* UART TX/RX failed!! */ \
        } \
    } while(0) \

// #define VERIFY_BUF_MAX_SIZE (32*1024)
// uint8_t gVerifyBuf[VERIFY_BUF_MAX_SIZE] __attribute__((aligned(128), section(".bss")));

#define BOOTLOADER_UNIFLASH_MAX_FILE_SIZE (0x200000) /* This has to match the size of DDR section in linker.cmd */
uint8_t gUniflashFileBuf[BOOTLOADER_UNIFLASH_MAX_FILE_SIZE] __attribute__((aligned(128), section(".bss.dss_l3")));

#define BOOTLOADER_UNIFLASH_VERIFY_BUF_MAX_SIZE (32*1024)
uint8_t gUniflashVerifyBuf[BOOTLOADER_UNIFLASH_VERIFY_BUF_MAX_SIZE] __attribute__((aligned(128), section(".bss.sbl_scratch")));

uint32_t gRunApp = 1;

StackType_t gMainTaskStack[MAIN_TASK_SIZE] __attribute__((aligned(32)));
StackType_t gUpdateTskStack[MMWDEMO_UART_DATA_EXPORT_TASK_STACK_SIZE] __attribute__((aligned(32)));

StaticTask_t gMainTaskObj;
TaskHandle_t gMainTask;

StaticTask_t gUpdateTskObj;
TaskHandle_t gUpdateTsk;

void hello_world_main(void *args);
void MmwDemo_mssUpdateTask(void* args);
void mcan_enableTransceiver(void);

void MmwDemo_mssUpdateTask(void* args)
{
        /* Open drivers to open the UART driver for console */
    // Bootloader_profileReset();
    // Bootloader_socConfigurePll();
    Drivers_open();
    Board_driversOpen();
    int32_t          transferOK;
    UART_Transaction trans;

    DebugP_log("Want to update a Task(Press 1 to update):\n");
    // uint32_t offset;
    // char *p;
    // char image[256];
    // char ch[1];
    // int32_t status = SystemP_SUCCESS;
    // uint32_t fileSize = 0U;
    // uint32_t flashSize;
    // uint32_t eraseBlkSize;
    // FILE *fp;
    // gets(ch);
    /* Read 8 chars */
    gNumBytesRead = 0U;
    trans.buf   = &gUartReceiveBuffer[0U];
    trans.count = APP_UART_RECEIVE_BUFSIZE;
    transferOK = UART_read(gUartHandle[CONFIG_UART0], &trans);
    APP_UART_ASSERT_ON_FAILURE(transferOK, trans);

    /* Echo chars entered */
    gNumBytesWritten = 0U;
    trans.buf   = &gUartReceiveBuffer[0U];
    trans.count = APP_UART_RECEIVE_BUFSIZE;
    transferOK = UART_write(gUartHandle[CONFIG_UART0], &trans);
    APP_UART_ASSERT_ON_FAILURE(transferOK, trans);

    if(gUartReceiveBuffer[0U] == 49)
    {

        int32_t status = SystemP_SUCCESS;
        uint32_t done = 0U;
        uint32_t new = 0U;
        uint32_t fileSize = 0U;
        Bootloader_UniflashConfig uniflashConfig;
        Bootloader_UniflashResponseHeader respHeader;



        DebugP_log("\r\n[ CANSBL ] Starting CAN Transfer ...\r\n");

        mcan_enableTransceiver();
        Bootloader_CANInit(CONFIG_MCAN0_BASE_ADDR);

        /* Initialize the C66x subsystem as the DSS_L3 memory is used to store the file to flash */
        Bootloader_socCpuPowerOnReset(CSL_CORE_ID_C66SS0,NULL_PTR);
        while(!done)
        {
            /* CAN Receive */
            status = Bootloader_CANReceiveFile(&fileSize, gUniflashFileBuf, &gRunApp);

            if(fileSize >= BOOTLOADER_UNIFLASH_MAX_FILE_SIZE)
            {
                /* Possible overflow, send error to host side */
                status = SystemP_FAILURE;

                respHeader.magicNumber = BOOTLOADER_UNIFLASH_RESP_HEADER_MAGIC_NUMBER;
                respHeader.statusCode = BOOTLOADER_UNIFLASH_STATUSCODE_FLASH_ERROR;

                Bootloader_CANTransmitResp((uint8_t *)&respHeader);
            }

            if(status == SystemP_SUCCESS)
            {
                uniflashConfig.flashIndex = CONFIG_FLASH0;
                uniflashConfig.buf = gUniflashFileBuf;
                uniflashConfig.bufSize = 0; /* Actual fileSize will be parsed from the header */
                uniflashConfig.verifyBuf = gUniflashVerifyBuf;
                uniflashConfig.verifyBufSize = BOOTLOADER_UNIFLASH_VERIFY_BUF_MAX_SIZE;

                /* Process the flash commands and return a response */
                Bootloader_uniflashProcessFlashCommands(&uniflashConfig, &respHeader);

                status = Bootloader_CANTransmitResp((uint8_t *)&respHeader);
                /* Exit if error or timeout; Send response to host */
                DebugP_log("[ CANSBL SUCCESS ] MCAN Transfer Done.\r\n");
                done = 1U;
            }
        }
        ClockP_usleep(300);
        
        fileSize = 0U;

        /* Initialize the C66x subsystem as the DSS_L3 memory is used to store the file to flash */
        Bootloader_socCpuPowerOnReset(CSL_CORE_ID_C66SS0,NULL_PTR);
        DebugP_log("\r\n[ CANSBL ] Starting New CAN Transfer ...\r\n");
        while(!new)
        {
            /* CAN Receive */
            status = Bootloader_CANReceiveFile(&fileSize, gUniflashFileBuf, &gRunApp);

            if(fileSize >= BOOTLOADER_UNIFLASH_MAX_FILE_SIZE)
            {
                /* Possible overflow, send error to host side */
                status = SystemP_FAILURE;

                respHeader.magicNumber = BOOTLOADER_UNIFLASH_RESP_HEADER_MAGIC_NUMBER;
                respHeader.statusCode = BOOTLOADER_UNIFLASH_STATUSCODE_FLASH_ERROR;

                Bootloader_CANTransmitResp((uint8_t *)&respHeader);
            }

            if(status == SystemP_SUCCESS)
            {
                uniflashConfig.flashIndex = CONFIG_FLASH0;
                uniflashConfig.buf = gUniflashFileBuf;
                uniflashConfig.bufSize = 0; /* Actual fileSize will be parsed from the header */
                uniflashConfig.verifyBuf = gUniflashVerifyBuf;
                uniflashConfig.verifyBufSize = BOOTLOADER_UNIFLASH_VERIFY_BUF_MAX_SIZE;

                /* Process the flash commands and return a response */
                Bootloader_uniflashProcessFlashCommands(&uniflashConfig, &respHeader);

                status = Bootloader_CANTransmitResp((uint8_t *)&respHeader);
                /* Exit if error or timeout; Send response to host */
                DebugP_log("[ CANSBL SUCCESS ] MCAN Transfer Done.\r\n");
                new = 1U;
            }
        }
      
    }
    else
    {
        DebugP_log("\r\nWrite your sample which you want to execute in default ...\r\n");
       
        return;
    }

}

void freertos_main(void *args)
{
    /* Update Task */
    gUpdateTsk = xTaskCreateStatic(MmwDemo_mssUpdateTask,
                                        "mmwdemo_update_task",
                                        MMWDEMO_UPDATE_TASK_STACK_SIZE,
                                        NULL,
                                        MMWDEMO_UPDATE_TASK_PRIORITY,
                                         gUpdateTskStack,
                                        &gUpdateTskObj);

    configASSERT(gUpdateTsk!= NULL);

    vTaskDelete(NULL);
}


int main(void)
{
    /* init SOC specific modules */
    System_init();
    // Board_init();

    /* This task is created at highest priority, it should create more tasks and then delete itself */
    gMainTask = xTaskCreateStatic( freertos_main,   /* Pointer to the function that implements the task. */
                                  "freertos_main", /* Text name for the task.  This is to facilitate debugging only. */
                                  MAIN_TASK_SIZE,  /* Stack depth in units of StackType_t typically uint32_t on 32b CPUs */
                                  NULL,            /* We are not using the task parameter. */
                                  MAIN_TASK_PRI,   /* task priority, 0 is lowest priority, configMAX_PRIORITIES-1 is highest */
                                  gMainTaskStack,  /* pointer to stack base */
                                  &gMainTaskObj ); /* pointer to statically allocated task object memory */
    configASSERT(gMainTask != NULL);

    /* Start the scheduler to start the tasks executing. */
    vTaskStartScheduler();

    /* The following line should never be reached because vTaskStartScheduler()
    will only return if there was not enough FreeRTOS heap memory available to
    create the Idle and (if configured) Timer tasks.  Heap management, and
    techniques for trapping heap exhaustion, are described in the book text. */
    DebugP_assertNoLog(0);
    Drivers_close();
    System_deinit();
    return 0;
}
