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

#include <stdio.h>
#include <kernel/dpl/DebugP.h>
#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#include "transport.h"


#define SBL_MAX_METAIMAGE_SIZE (512U * 1024U)
/* call this API to stop the booting process and spin, do that you can connect
 * debugger, load symbols and then make the 'loop' variable as 0 to continue execution
 * with debugger connected.
 */
void loop_forever()
{
    volatile uint32_t loop = 1;
    while (loop)
        ;
}

/*
 * This is an empty project provided for all cores present in the device.
 * User can use this project to start their application by adding more SysConfig modules.
 *
 * This application does driver and board init and just prints the pass string on the console.
 * In case of the main core, the print is redirected to the UART console.
 * For all other cores, CCS prints are used.
 */

/*!
 *  @b Description
 *  @n
 *      This function download the application meta imageover over a device peripheral.
 *      It does the following:
 *      1. Erases the portion of SFLASH where the Metaimage has to be stored.
 *      2. Receives the Metaimage over transport interface.
 *      3. Stores the image into the SFLASH.
 *
 *  @param[in]  qspiFlashHandle
 *      Handle of QSPI Flash module.
 *  @param[in]  flashAddr
 *      Address of SFLASH location where the application meta image is written to.
 *
 *  \ingroup SBL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   SBL Error code
 */
int32_t SBL_imageFlasher(Flash_Handle qspiFlashHandle, uint32_t flashAddr)
{
    int32_t      totDataLen     = 0;
    int32_t      retVal         = 0;
    uint32_t     numBlocksErase = 0;
    uint32_t     index, offset;
    Flash_Attrs *attr;

    SBL_printf("Debug: Erasing SFlash...\r\n");

    attr = Flash_getAttrs(CONFIG_FLASH0);
    /* Calculate the number of blocks to erase.*/
    numBlocksErase = SBL_MAX_METAIMAGE_SIZE / (attr->blockSize);
    offset         = (flashAddr / (attr->blockSize));

    /* Erase FLASH memory*/
    for (index = 0; index < numBlocksErase; index++)
    {
        retVal = Flash_eraseBlk(qspiFlashHandle, (index + offset));
        if (retVal != 0)
        {
            goto exitImageFlasher;
        }
    }
    SBL_printf("Debug: Flash Erase complete\r\n");

    totDataLen = SBL_transportDownloadFile(qspiFlashHandle, flashAddr, SBL_MAX_METAIMAGE_SIZE);

    if (totDataLen < 0)
    {
        SBL_printf("Error: File download failed.\r\n");
        retVal = totDataLen;
    }
    else
    {
        SBL_printf("Debug: Total data written = 0x%x\r\n", totDataLen);
    }
exitImageFlasher:
    return retVal;
}

void empty_main(void *args)
{
    /* Open drivers to open the UART driver for console */
    Drivers_open();
    Board_driversOpen();

    DebugP_log("All tests have passed!!\r\n");

    /* Loop forever so that user can connect target and load desired application. */
    uint8_t downldSuccess;
    downldSuccess = SBL_imageFlasher(gFlashHandle[CONFIG_FLASH0], 0x0);
    if (downldSuccess == 0)
    {
        SBL_printf("\r\n Image Loading Successful...\r\n");
    }
    else
    {
        SBL_printf("\r\n Image Loading Failed...\r\n");
    }

    Board_driversClose();
    Drivers_close();
}
