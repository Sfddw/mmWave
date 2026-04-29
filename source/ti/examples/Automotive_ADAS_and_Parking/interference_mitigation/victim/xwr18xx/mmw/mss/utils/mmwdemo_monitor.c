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
#include <ti/common/sys_common.h>
#include <ti/control/mmwavelink/mmwavelink.h>
#include "mmwdemo_monitor.h"

/**************************************************************************
 **************************** Local Functions *****************************
 **************************************************************************/


/**************************************************************************
 **************************** Monitor Functions *****************************
 **************************************************************************/
/**
 *  @b Description
 *  @n
 *      The function is the exported API which is used to configure the mmWave analog monitor.
 *
 *  @param[in]  ptrAnaMonCfg
 *      Pointer to Analog Monitor configuration.
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t mmwDemo_cfgAnalogMonitor(MmwDemo_AnaMonitorCfg *ptrAnaMonCfg)
{
    rlMonAnaEnables_t analogMonCfg;
    int32_t           retVal = 0;

    if (ptrAnaMonCfg == NULL)
    {
        /* Error: Invalid argument. */
        retVal = MINUS_ONE;
    }
    else
    {
        /* Set config structure to all zeros */
        memset((void *)&analogMonCfg, 0, sizeof(rlMonAnaEnables_t));

        /* Set/Reset Rx saturation monitor bit */
        if (ptrAnaMonCfg->rxSatMonEn)
        {
            analogMonCfg.enMask |= 0x1 << MMWDEMO_ANALOG_MONITOR_RX_SATURATION_DETECTOR;
        }

        /* Set/Reset Rx signal image band monitor bit */
        if (ptrAnaMonCfg->sigImgMonEn)
        {
            analogMonCfg.enMask |= 0x1 << MMWDEMO_ANALOG_MONITOR_RX_SIG_IMG_BAND;
        }

        /* Send analog monitor config to sensor */
        retVal = rlRfAnaMonConfig(RL_DEVICE_MAP_INTERNAL_BSS, &analogMonCfg);
    }

    return retVal;
}

/**
 *  @b Description
 *  @n
 *      The function is the exported API which is used to configure the mmWave Rx Signal and
 *      image band energy monitor.
 *
 *  @param[in]  ptrSigImgMonCfg
 *      Pointer to the Signal & image band monitor configuration.
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t mmwDemo_cfgRxSigImgMonitor(
    rlSigImgMonConf_t *ptrSigImgMonCfg)
{
    int32_t retVal = 0;

    /* Get the pointer to the control module */
    if ((ptrSigImgMonCfg == NULL) ||
        (ptrSigImgMonCfg->numSlices < 1U) ||
        (ptrSigImgMonCfg->numSlices > RL_NUM_MON_SLICES_MAX) ||
        (ptrSigImgMonCfg->timeSliceNumSamples < 4U))
    {
        /* Error: Invalid argument. */
        retVal = MINUS_ONE;
        goto exit;
    }

    retVal = rlRfRxSigImgMonConfig(RL_DEVICE_MAP_INTERNAL_BSS, ptrSigImgMonCfg);
    if (retVal != 0)
    {
        /* Error: . */
        // System_printf ("Error: rlRfRxSigImgMonConfig returns error = %d\n", retVal);
    }

exit:
    return retVal;
}

/**
 *  @b Description
 *  @n
 *      The function is the exported API which is used to configure the mmWave Rx
 *      Saturation Monitor.
 *
 *  @param[in]  ptrRxSatMonCfg
 *      Pointer to the Rx Saturation monitor configuration.
 *
 *  @retval
 *      Success -   0
 *  @retval
 *      Error   -   <0
 */
int32_t mmwDemo_cfgRxSaturationMonitor(
    rlRxSatMonConf_t *ptrRxSatMonCfg)
{
    int32_t retVal;

    /* Get the pointer to the control module */
    if (ptrRxSatMonCfg == NULL)
    {
        /* Error: Invalid argument. */
        retVal = MINUS_ONE;
        goto exit;
    }

    /* Validate parameters */
    if ((ptrRxSatMonCfg->numSlices < 1U) ||
        (ptrRxSatMonCfg->numSlices > RL_NUM_MON_SLICES_MAX) ||
        (ptrRxSatMonCfg->satMonSel < 1U) ||
        (ptrRxSatMonCfg->satMonSel > 3U) ||
        (ptrRxSatMonCfg->primarySliceDuration < 4U))
    {
        /* Error: Invalid argument. */
        retVal = MINUS_ONE;
        goto exit;
    }

    retVal = rlRfRxIfSatMonConfig(RL_DEVICE_MAP_INTERNAL_BSS, ptrRxSatMonCfg);
    if (retVal != 0)
    {
        // System_printf ("Error: rlRfRxIfSatMonConfig returns error = %d\n", retVal);
    }

exit:
    return retVal;
}
