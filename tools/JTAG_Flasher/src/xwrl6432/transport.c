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
#include <stdio.h>
#include <string.h>
#include "ti_drivers_open_close.h"
#include "transport.h"
#include "sbl.h"
#include "crc16.h"

/**************************************************************************
 ************************** Local Definitions *****************************
 **************************************************************************/
#define SBL_UART_CONSOLE           0U
#define SBL_UART_LOG_BUFF_SIZE     128U
#define SBL_XMODEM_HEADER_SIZE     3U
#define SBL_XMODEM_BUFFER_SIZE     1024U
#define SBL_XMODEM_CRC_SIZE        2U
#define SBL_XMODEM_DATABUFFER_SIZE (SBL_XMODEM_BUFFER_SIZE + SBL_XMODEM_HEADER_SIZE + SBL_XMODEM_CRC_SIZE + 1U)
#define SBL_SOH                    0x01U
#define SBL_STX                    0x02U
#define SBL_EOT                    0x04U
#define SBL_ACK                    0x06U
#define SBL_NAK                    0x15U
#define SBL_CAN                    0x18U

/**************************************************************************
 *************************** Function Definitions *************************
 **************************************************************************/
static int32_t SBL_verifyCRC(uint8_t *dataBuffer, uint32_t dataLength, uint32_t verifyCRC);
// static void SBL_discardInput(void);

void SBL_UARTsend(uint8_t *buff, uint32_t numBytes)
{
    UART_Transaction trans;
    UART_Transaction_init(&trans);
    trans.buf   = buff;
    trans.count = numBytes;
    UART_write(gUartHandle[SBL_UART_CONSOLE], &trans);
    return;
}

int32_t SBL_UARTrecv(uint8_t *buff, uint32_t numBytes)
{
    int32_t          retVal = MINUS_ONE;
    UART_Transaction trans;
    UART_Transaction_init(&trans);
    trans.buf     = buff;
    trans.count   = numBytes;
    trans.timeout = 1000u;
    retVal        = UART_read(gUartHandle[SBL_UART_CONSOLE], &trans);
    if (retVal == 0)
    {
        retVal = numBytes;
    }
    else
    {
        retVal = MINUS_ONE;
    }
    return retVal;
}
/*!
 *  @b Description
 *  @n
 *      This function is used to verify the CRC or checksum of a block of data.
 *
 *  @param[in]  dataBuffer
 *      Pointer to the data buffer.
 *  @param[in]  dataLength
 *      Size of the data buffer.
 *  @param[in]  verifyCRC
 *      Flag indicating whether CRC or checksum has to be verified.
 *
 *  \ingroup SBL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   SBL Error code
 */
// static int32_t SBL_verifyCRC(uint8_t* dataBuffer, uint32_t dataLength, uint32_t verifyCRC)
// {
// int32_t     retVal = MINUS_ONE;
// checkpoint = 5;

// if (dataLength != 0)
// {
// if (verifyCRC)
// {
// uint16_t        CRC16Bit;
// uint16_t        rxCRC;

// /* Compute the 16 bit CRC. */
// sbl_computeCrc16Cpu((uint16_t*)dataBuffer, dataLength,&CRC16Bit);

// /* Read the CRC from the packet. */
// rxCRC = (dataBuffer[dataLength] << 8U) + dataBuffer[dataLength + 1U];

// if (CRC16Bit == rxCRC)
// {
// retVal = 0;
// }
// }
// else
// {
// uint8_t     checksum = 0;
// uint32_t    index;

// /* Add all the bytes while dropping any carry overs to compute checksum. */
// for (index = 0; index < dataLength; index++)
// {
// checksum += dataBuffer[index];
// }

// /* Compare to the 8 bit checksum received in the packet */
// if (checksum == dataBuffer[dataLength])
// {
// retVal = 0;
// }
// }
// }
// return retVal;
// }

static int32_t SBL_verifyCRC(uint8_t *dataBuffer, uint32_t dataLength, uint32_t verifyCRC)
{
    int32_t retVal = MINUS_ONE;

    if (dataLength != 0)
    {
        if (verifyCRC)
        {
            uint16_t CRC16Bit;
            uint16_t rxCRC;

            /* Compute the 16 bit CRC. */
            CRC16Bit = crc16_ccitt(dataBuffer, dataLength);

            /* Read the CRC from the packet. */
            rxCRC = (dataBuffer[dataLength] << 8U) + dataBuffer[dataLength + 1U];

            if (CRC16Bit == rxCRC)
            {
                retVal = 0;
            }
        }
        else
        {
            uint8_t  checksum = 0;
            uint32_t index;

            /* Add all the bytes while dropping any carry overs to compute checksum. */
            for (index = 0; index < dataLength; index++)
            {
                checksum += dataBuffer[index];
            }

            /* Compare to the 8 bit checksum received in the packet */
            if (checksum == dataBuffer[dataLength])
            {
                retVal = 0;
            }
        }
    }
    return retVal;
}

/*!
 *  @b Description
 *  @n
 *      This function is used to discard the incoming UART stream incase an error is detected.
 *
 *  \ingroup SBL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Not Applicable.
 */
static void SBL_discardInput(void)
{
    uint8_t rxData;

    SBL_UARTrecv((uint8_t *)&rxData, 1U);
    return;
}

/*!
 *  @b Description
 *  @n
 *      This function is used to read a input character from the UART peripheral.
 *
 *  \ingroup SBL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Not Applicable.
 */
int32_t SBL_transportRead(uint8_t *buffer, uint32_t size)
{
    UART_Transaction trans;
    int32_t          retVal;

    UART_Transaction_init(&trans);
    trans.buf     = buffer;
    trans.count   = size;
    trans.timeout = 1000u;
    /* Read using the UART peripheral */
    retVal = UART_read(gUartHandle[SBL_UART_CONSOLE], &trans);

    return retVal;
}

/*!
 *  @b Description
 *  @n
 *      Takes the Formatted input string and dumps it on the UART console
 *
 *  \ingroup SBL_INTERNAL_FUNCTION
 *
 *  @retval Not Applicable
 */
void SBL_printf(const char *pcFormat, ...)
{
    UART_Transaction trans;
    uint8_t         *pcTemp = NULL;
    uint8_t          logUartBuff[SBL_UART_LOG_BUFF_SIZE + 1U];
    va_list          list;
    int32_t          iRet = 0;

    pcTemp = &logUartBuff[0U];

    UART_Transaction_init(&trans);

    va_start(list, pcFormat);
    iRet = vsnprintf((char *)pcTemp, SBL_UART_LOG_BUFF_SIZE, (const char *)pcFormat, list);
    va_end(list);

    trans.buf   = pcTemp;
    trans.count = iRet;

    if ((iRet > MINUS_ONE) && (iRet < SBL_UART_LOG_BUFF_SIZE))
    {
        UART_write(gUartHandle[SBL_UART_CONSOLE], &trans);
    }
    else
    {
        // Error
        while (1)
        {
        }
    }
    return;
}

/*!
 *  @b Description
 *  @n
 *      This function downloads the application meta image file over UART using XMODEM.
 *      The downloaded file is written to SFLASH pointed to by the flash address.
 *      XMODEM receive routine is implemented based on the following sender<->receiver handshake.
 *      NAK and CAN handshake is not shown below.
 *
 *      RECEIVER ("s -k foo.bar")       SENDER ("foo.bar open x.x minutes")
 *
 *          C
 *                                          STX 01 FE Data[1024] CRC CRC
 *          ACK
 *                                          STX 02 FD Data[1024] CRC CRC
 *          ACK
 *                                          SOH 03 FC Data[128] CRC CRC
 *          ACK
 *                                          SOH 04 FB Data[100] CPMEOF[28] CRC CRC
 *          ACK
 *                                          EOT
 *          ACK
 *
 *  @param[in]  qspiFlashHandle
 *      Handle of QSPI Flash module.
 *  @param[in]  flashAddr
 *      Address of SFLASH location where the application meta image is written to.
 *  @param[in]  maxSize
 *      Maximum size of meta image.
 *
 *  \ingroup SBL_INTERNAL_FUNCTION
 *
 *  @retval
 *      Success -   Number of bytes read.
 *  @retval
 *      Error   -   SBL Error code.
 */

int32_t SBL_transportDownloadFile(Flash_Handle qspiFlashHandle, uint32_t flashAddr, uint32_t maxSize)
{
    uint8_t   dataBuffer[1024];
    uint32_t  header[8];
    uint32_t  startAddress;
    uint32_t  imageLength;
    uint32_t  currentAddress;
    uint32_t *spareReg;
    imageLength    = 0;
    spareReg       = (uint32_t *)0x5A041C2C;
    startAddress   = (uint32_t)(0x60000000);
    currentAddress = startAddress;
    memcpy((void *)dataBuffer, (void *)(currentAddress), 1024);
    memcpy((void *)header, (void *)(currentAddress), 32);
    imageLength = header[5];


    while (flashAddr + 1024 < imageLength)
    {
        Flash_write(qspiFlashHandle, flashAddr, (uint8_t *)&dataBuffer, 1024);
        currentAddress += 1024;
        flashAddr += 1024;
        memcpy((void *)dataBuffer, (void *)(currentAddress), 1024);
    }

    Flash_write(qspiFlashHandle, flashAddr, (uint8_t *)&dataBuffer, (imageLength - flashAddr));
    *(spareReg) = (uint32_t)1431655765;
    return 0;
}
