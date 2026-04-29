/*
 *  Copyright (C) 2021 Texas Instruments Incorporated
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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <kernel/dpl/DebugP.h>
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#include <drivers/bootloader/bootloader_uniflash.h>

#define FILE_MAX_SIZE   (0x200000) /* This has to match the size of DSS L3 section in linker.cmd */
uint8_t gFileBuf[FILE_MAX_SIZE] __attribute__((aligned(128), section(".bss.dss_l3")));

#define VERIFY_BUF_MAX_SIZE (32*1024)
uint8_t gVerifyBuf[VERIFY_BUF_MAX_SIZE] __attribute__((aligned(128), section(".bss")));

volatile uint32_t* opstatus_addr = (volatile uint32_t *)0xC5010000;
volatile uint32_t* offset_addr = (volatile uint32_t *)0xC5010004;
volatile uint32_t* fileSize_addr = (volatile uint32_t *)0xC5010008;


int32_t sbl_jtag_uniflash_load_SBL(void)
{
    int32_t status = SystemP_SUCCESS;

    /* clear buffer to reset stale data if any */
    memset(gFileBuf, 0, FILE_MAX_SIZE);

    /* Construct the header depending on the option provided so that Bootloader_uniflashProcessCommands can be used */
    Bootloader_UniflashFileHeader uniflashHeader;

    uniflashHeader.magicNumber = BOOTLOADER_UNIFLASH_FILE_HEADER_MAGIC_NUMBER;
    uniflashHeader.offset = *offset_addr;
    uniflashHeader.actualFileSize = *fileSize_addr;
    /* Operation is FLASH */
    uniflashHeader.operationTypeAndFlags = BOOTLOADER_UNIFLASH_OPTYPE_FLASH;
    /* Load the image after the header */
    memcpy(gFileBuf, (void *)&uniflashHeader, sizeof(uniflashHeader));

    *opstatus_addr = 0x1;
    while(*opstatus_addr);

    /* Process the buffer */
    Bootloader_UniflashConfig uniflashConfig;
    Bootloader_UniflashResponseHeader respHeader;

    uniflashConfig.flashIndex = CONFIG_FLASH0;
    uniflashConfig.buf = gFileBuf;
    uniflashConfig.bufSize = *fileSize_addr;
    uniflashConfig.verifyBuf = gVerifyBuf;
    uniflashConfig.verifyBufSize = VERIFY_BUF_MAX_SIZE;

    /* Process the flash commands and return a response */
    Bootloader_uniflashProcessFlashCommands(&uniflashConfig, &respHeader);

    if(respHeader.statusCode == BOOTLOADER_UNIFLASH_STATUSCODE_SUCCESS)
    {
        status = SystemP_SUCCESS;
    }
    else
    {
        status = SystemP_FAILURE;
    }
    return status;
}

int32_t sbl_jtag_uniflash_load_Application_image(void)
{
    int32_t status = SystemP_SUCCESS;

    /* clear buffer to reset stale data if any */
    memset(gFileBuf, 0, FILE_MAX_SIZE);

    /* Construct the header depending on the option provided so that Bootloader_uniflashProcessCommands can be used */
    Bootloader_UniflashFileHeader uniflashHeader;

    uniflashHeader.magicNumber = BOOTLOADER_UNIFLASH_FILE_HEADER_MAGIC_NUMBER;
    uniflashHeader.offset = *offset_addr;
    uniflashHeader.actualFileSize = *fileSize_addr;
    /* Operation is FLASH */
    uniflashHeader.operationTypeAndFlags = BOOTLOADER_UNIFLASH_OPTYPE_FLASH;
    /* Load the image after the header */
    memcpy(gFileBuf, (void *)&uniflashHeader, sizeof(uniflashHeader));

    *opstatus_addr = 0x1;
    while(*opstatus_addr);

    /* Process the buffer */
    Bootloader_UniflashConfig uniflashConfig;
    Bootloader_UniflashResponseHeader respHeader;

    uniflashConfig.flashIndex = CONFIG_FLASH0;
    uniflashConfig.buf = gFileBuf;
    uniflashConfig.bufSize = *fileSize_addr;
    uniflashConfig.verifyBuf = gVerifyBuf;
    uniflashConfig.verifyBufSize = VERIFY_BUF_MAX_SIZE;

    /* Process the flash commands and return a response */
    Bootloader_uniflashProcessFlashCommands(&uniflashConfig, &respHeader);

    if(respHeader.statusCode == BOOTLOADER_UNIFLASH_STATUSCODE_SUCCESS)
    {
        status = SystemP_SUCCESS;
    }
    else
    {
        status = SystemP_FAILURE;
    }
    return status;
}

void sbl_jtag_uniflash_erase_all(void)
{
    int32_t status;
    DebugP_log(" [FLASH WRITER] Erasing complete flash ... \r\n");
    DebugP_log(" [FLASH WRITER] This can take few minutes, so please wait ... \r\n");

    status = Flash_eraseBlk(gFlashHandle[CONFIG_FLASH0], (uint32_t)-1);

    if(status!=SystemP_SUCCESS)
    {
        DebugP_log(" [FLASH WRITER] Erasing complete flash ... ERROR !!!\r\n");
    }
    else
    {
        DebugP_log(" [FLASH WRITER] Erasing complete flash ... SUCCESS !!!\r\n");
    }
}

int main(void)
{
    int32_t status = SystemP_SUCCESS;

    System_init();
    /* Open QSPI Driver, among others */
    Drivers_open();

    /* Open Flash drivers with QSPI instance as input */
    status = Board_driversOpen();
    if(status!=SystemP_SUCCESS)
    {
        DebugP_log(" [FLASH WRITER] Unable to open FLASH !!!\r\n");
    }

    if(status==SystemP_SUCCESS)
    {
        *opstatus_addr = 0x0;
        status = sbl_jtag_uniflash_load_SBL();
        status = sbl_jtag_uniflash_load_Application_image();

    }
    if(status != SystemP_SUCCESS)
    {
        DebugP_log("Some tests have failed!!\r\n");
    }
    else
    {
        DebugP_log("\r\n");
        DebugP_log(" [FLASH WRITER] Application exited !!!\r\n");
        DebugP_log("All tests have passed!!\r\n");
    }

    Board_driversClose();
    Drivers_close();
}
