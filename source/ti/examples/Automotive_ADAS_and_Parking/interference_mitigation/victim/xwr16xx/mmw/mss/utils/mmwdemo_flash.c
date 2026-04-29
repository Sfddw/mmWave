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

/* mmWave SDK Include Files: */
#include <ti/common/sys_common.h>
#include <ti/drivers/qspiflash/qspiflash.h>
#include "mmwdemo_flash.h"

/**************************************************************************
 **************************** Local Functions *****************************
 **************************************************************************/
typedef struct mmwDemo_Flash_t
{
    /*! @brief   QSPI driver handle */
    QSPI_Handle QSPIHandle;

    /*! @brief   QSPI flash driver handle */
    QSPIFlash_Handle QSPIFlashHandle;

    /*! @brief   Module initialized flag */
    bool initialized;
} mmwDemo_Flash;


mmwDemo_Flash gMmwDemoFlash;

/**************************************************************************
 **************************** Monitor Functions *****************************
 **************************************************************************/

/**
 *  @b Description
 *  @n
 *      The function is used to initialize QSPI and Flash interface.
 *
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t mmwDemo_flashInit(void)
{
    QSPI_Params QSPIParams;
    int32_t     retVal = 0;

    memset((void *)&gMmwDemoFlash, 0, sizeof(mmwDemo_Flash));

    /* Initialize the QSPI Driver */
    QSPI_init();

    /* Initialize the QSPI Flash */
    QSPIFlash_init();

    /* Open QSPI driver */
    QSPI_Params_init(&QSPIParams);

    /* Set the QSPI peripheral clock to 200MHz  */
    QSPIParams.qspiClk = 200 * 1000000U;

    QSPIParams.clkMode = QSPI_CLOCK_MODE_0;

    /* Running at 40MHz QSPI bit rate
     * QSPI bit clock rate derives from QSPI peripheral clock(qspiClk)
       and divide clock internally down to bit clock rate
       BitClockRate = qspiClk/divisor(=5, setup by QSPI driver internally)
     */
    QSPIParams.bitRate = 40 * 1000000U;

    gMmwDemoFlash.QSPIHandle = QSPI_open(&QSPIParams, &retVal);
    if (gMmwDemoFlash.QSPIHandle == NULL)
    {
        retVal = MMWDEMO_FLASH_EINVAL__QSPI;
        goto exit;
    }

    /* Open the QSPI Instance */
    gMmwDemoFlash.QSPIFlashHandle = QSPIFlash_open(gMmwDemoFlash.QSPIHandle, &retVal);
    if (gMmwDemoFlash.QSPIFlashHandle == NULL)
    {
        retVal = MMWDEMO_FLASH_EINVAL__QSPIFLASH;
        goto exit;
    }
    gMmwDemoFlash.initialized = true;

exit:
    return retVal;
}

/**
 *  @b Description
 *  @n
 *      The function is used to close QSPI and Flash interface.
 *
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
void mmwDemo_flashClose(void)
{
    gMmwDemoFlash.initialized = false;

    /* Graceful shutdown */
    QSPIFlash_close(gMmwDemoFlash.QSPIFlashHandle);

    QSPI_close(gMmwDemoFlash.QSPIHandle);
}

/**
 *  @b Description
 *  @n
 *      The function is used to read data from flash.
 *
 *  @param[in]  flashOffset
 *      Flash Offset to read data from
 *  @param[in]  readBuf
 *      Pointer to buffer that hold data read from flash
 *  @param[in]  size
 *      Size in bytes to be read from flash
 *
 *  @pre
 *      mmwDemo_flashInit
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t mmwDemo_flashRead(uint32_t flashOffset, uint32_t *readBuf, uint32_t size)
{
    int32_t retVal = 0;

    if (gMmwDemoFlash.initialized == true)
    {
        /* Configure in flash read mode */
        if (QSPIFlash_configMmapRead(gMmwDemoFlash.QSPIFlashHandle, FLASH_AUTO_MODE, &retVal) < 0)
        {
            retVal = MMWDEMO_FLASH_EINVAL__QSPIFLASH;
        }

        QSPIFlash_mmapRead(gMmwDemoFlash.QSPIFlashHandle,
                           (const uint32_t *)(flashOffset + QSPIFlash_getExtFlashAddr(gMmwDemoFlash.QSPIFlashHandle)),
                           (size + 7U) / 8U,
                           readBuf);
    }
    else
    {
        retVal = MMWDEMO_FLASH_EINVAL;
    }
    return retVal;
}

int32_t mmwDemo_flashSetReadMode(void)
{
    int32_t retVal = 0;

    if (gMmwDemoFlash.initialized == true)
    {
        /* Configure in flash read mode */
        if (QSPIFlash_configMmapRead(gMmwDemoFlash.QSPIFlashHandle, FLASH_AUTO_MODE, &retVal) < 0)
        {
            retVal = MMWDEMO_FLASH_EINVAL__QSPIFLASH;
        }
    }
    else
    {
        retVal = MMWDEMO_FLASH_EINVAL;
    }
    return retVal;
}

/**
 *  @b Description
 *  @n
 *      The function is used to write data to flash.
 *
 *  @param[in]  flashOffset
 *      Flash Offset to write data to
 *  @param[in]  writeBuf
 *      Pointer to buffer that hold data to be written to flash
 *  @param[in]  size
 *      Size in bytes to be written to flash
 *
 *  @pre
 *      mmwDemo_flashInit
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t mmwDemo_flashWrite(uint32_t flashOffset, uint32_t *writeBuf, uint32_t size)
{
    int32_t retVal = 0;

    if (gMmwDemoFlash.initialized == true)
    {
        mmwDemo_flashEraseOneSector(flashOffset);

        /* Configure in write read mode */
        QSPIFlash_configMmapWrite(gMmwDemoFlash.QSPIFlashHandle);

        retVal = QSPIFlash_mmapWrite(gMmwDemoFlash.QSPIFlashHandle,
                                     (const uint32_t *)(flashOffset + QSPIFlash_getExtFlashAddr(gMmwDemoFlash.QSPIFlashHandle)),
                                     (size + 7U) / 8U,
                                     writeBuf);
    }
    else
    {
        retVal = MMWDEMO_FLASH_EINVAL;
    }
    return retVal;
}

/**
 *  @b Description
 *  @n
 *      The function is used to write data to flash.
 *
 *  @param[in]  flashOffset
 *      Flash Offset to write data to
 *
 *  @pre
 *      mmwDemo_flashInit
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t mmwDemo_flashEraseOneSector(uint32_t flashOffset)
{
    int32_t retVal = 0;

    if (gMmwDemoFlash.initialized == true)
    {
        /* Erase one sector */
        QSPIFlash_sectorErase(gMmwDemoFlash.QSPIFlashHandle, flashOffset);
    }
    else
    {
        retVal = MMWDEMO_FLASH_EINVAL;
    }

    return retVal;
}
