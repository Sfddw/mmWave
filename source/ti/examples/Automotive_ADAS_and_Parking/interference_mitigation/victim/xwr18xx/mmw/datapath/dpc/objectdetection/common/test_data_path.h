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

#ifndef TEST_DATA_PATH_H_
#define TEST_DATA_PATH_H_

#ifdef __cplusplus
extern "C"
{
#endif

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

/* BIOS/XDC Include Files. */
#include <xdc/std.h>
#include <xdc/cfg/global.h>
#include <ti/common/sys_common.h>
#include <ti/drivers/edma/edma.h>
#include <ti/drivers/esm/esm.h>
#include <ti/drivers/soc/soc.h>
#include <ti/control/dpm/dpm.h>
#include <ti/drivers/osal/SemaphoreP.h>
#include <ti/control/mmwavelink/mmwavelink.h>

#include <ti/board/antenna_geometry.h>


    /*!
     *  @brief    Detected object estimated parameters
     *
     */
    typedef volatile struct ObjectDetection_Test_detectedObj_t
    {
        uint16_t rangeIdx; /*!< @brief Range index */
        int16_t  dopplerIdx; /*!< @brief Doppler index. Note that it is changed
                                  to signed integer in order to handle extended maximum velocity.
                                  Neagative values correspond to the object moving toward
                                  sensor, and positive values correspond to the
                                  object moving away from the sensor */
        int16_t detObj2dAzimIdx; /*!< @brief Detected objects azimuth index for debugging */
        int16_t detObj2dElevIdx; /*!< @brief Detected objects elevation index for debugging */
        float   detObjElevationAngle; /*!< @brief Detected object elevation angle for debugging */

        uint16_t peakVal; /*!< @brief Peak value */
        int16_t  x; /*!< @brief x - coordinate in meters. Q format depends on the range resolution */
        int16_t  y; /*!< @brief y - coordinate in meters. Q format depends on the range resolution */
        int16_t  z; /*!< @brief z - coordinate in meters. Q format depends on the range resolution */
    } ObjectDetection_Test_detectedObj;

    /**
     * @brief
     *  Data Path Information per subframe
     *
     * @details
     *  The structure is used to hold all the relevant information for
     *  the data path per subframe
     */
    typedef struct ObjectDetection_Test_SubFrameParams_t
    {
        /*! @brief   MultiObjectBeamForming en/dis */
        bool multiObjBeamFormingCfgEnabled;

        /*! @brief   Number of receive channels */
        uint32_t numRxAntennas;

        /*! @brief number of transmit antennas */
        uint32_t numTxAntennas;

        /*! @brief number of virtual antennas */
        uint32_t numVirtualAntennas;

        /*! @brief number of virtual azimuth antennas */
        uint32_t numVirtualAntAzim;

        /*! @brief number of virtual elevation antennas */
        uint32_t numVirtualAntElev;

        /*! @brief number of ADC samples */
        uint32_t numAdcSamples;

        /*! @brief  rxChan offset in ADCBuf in number of samples */
        uint32_t rxChanOffsetInSamples;

        /*! @brief Rx antenna samples in ADC buffer: 0-noninterleaved 1-interleaved */
        uint8_t isInterleavedSampInAdcBuf;

        /*! @brief (tx1+tx2)/(tx1-tx2) BPM format: 0-Disabled 1-Enabled */
        uint8_t isBpmEnabled;

        /*! @brief number of range bins */
        uint32_t numRangeBins;

        /*! @brief number of chirps per frame */
        uint32_t numChirpsPerFrame;

        /*! @brief number of Doppler chirps */
        uint32_t numDopplerChirps;

        /*! @brief number of Doppler bins */
        uint32_t numDopplerBins;

        /*! @brief number of angle bins */
        uint32_t numAngleBins;
    } ObjectDetection_Test_SubFrameParams;

#ifdef __cplusplus
}
#endif

#endif /* TEST_DATA_PATH_H_ */
