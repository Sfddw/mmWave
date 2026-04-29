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


/* PDK Include Files */
#include <drivers/hwa.h>
#include <drivers/soc.h>

/* mmWave SDK Include Files */
#include <dpedma/v0/dpedma.h>
#include <dpedma/v0/dpedmainternal.h>

/**
 *  @b Description
 *  @n
 *     Utility function for configuring a simple EDMA transfer used for transferring
 *     a specific  32-bit word (from a table of 16 words each containing a 1-hot signature)
 *     to the HWA's DMA completion register. The counts and addresses
 *     can be obtained from HWA APIs issued for configuring HWA.
 *     This is used to implement the DMA based trigger mode
 *     of the HWACC (search for "DMA based trigger" in the HWACC spec document)
 *
 *  @param[in]  edmaHandle          EDMA driver handle.
 *  @param[in]  chanCfg             pointer to EDMA Channel configuration
 *  @param[in]  hwaHandle           HWA driver handle.
 *  @param[in]  dmaTriggerSource    HWA paramset trigger source
 *  @param[in]  isEventTriggered    true if chId is event triggered else false
 *
 *  \ingroup    DPEDMA_EXTERNAL_FUNCTION
 *
 *  @retval
 *      EDMA driver error code, see "EDMA_ERROR_CODES" in EDMA API.
 */
int32_t DPEDMAHWA_configOneHotSignature(
    EDMA_Handle     edmaHandle,
    DPEDMA_ChanCfg *chanCfg,
    HWA_Handle      hwaHandle,
    uint8_t         dmaTriggerSource,
    bool            isEventTriggered)
{
    uint32_t baseAddr; // regionId;
    // uint32_t            dmaCh, tcc, param, chType;
    EDMACCPaRAMEntry edmaParam;
    int32_t          errorCode = DPEDMA_NO_ERROR;
    // int32_t             status = SystemP_SUCCESS;
    HWA_SrcDMAConfig dmaConfig;

    if ((chanCfg == NULL) || (hwaHandle == NULL))
    {
        errorCode = DPEDMA_EINVAL;
        goto exit;
    }

    /* Get DMA trigger configuration from HWA driver */
    HWA_getDMAconfig(hwaHandle, dmaTriggerSource, &dmaConfig);

    baseAddr = EDMA_getBaseAddr(edmaHandle);
    if (baseAddr == 0)
    {
        errorCode = DPEDMA_EINVAL_EDMAADDR;
        goto exit;
    }

#if 0
    regionId = EDMA_getRegionId(edmaHandle);
    DebugP_assert(regionId < SOC_EDMA_NUM_REGIONS);

    dmaCh = chanCfg->channel;
    param = chanCfg->channel;
    chType = (uint8_t)EDMA_CHANNEL_TYPE_DMA;
    tcc = chanCfg->channel;

    status = EDMA_allocDmaChannel(edmaHandle, &dmaCh);
    DebugP_assert(status == SystemP_SUCCESS);

    //status = EDMA_allocTcc(edmaHandle, &tcc);
    //DebugP_assert(status == SystemP_SUCCESS);

    status = EDMA_allocParam(edmaHandle, &param);
    DebugP_assert(status == SystemP_SUCCESS);

    /* Request channel */
    status = EDMAConfigureChannelRegion(baseAddr, regionId, chType,
                dmaCh, tcc, param, 0);
#endif

    EDMACCPaRAMEntry_init(&edmaParam);
    edmaParam.srcAddr    = (uint32_t)SOC_virtToPhy((void *)dmaConfig.srcAddr);
    edmaParam.destAddr   = (uint32_t)SOC_virtToPhy((void *)dmaConfig.destAddr);
    edmaParam.aCnt       = (uint16_t)dmaConfig.aCnt;
    edmaParam.bCnt       = (uint16_t)dmaConfig.bCnt;
    edmaParam.cCnt       = (uint16_t)dmaConfig.cCnt;
    edmaParam.bCntReload = (uint16_t)dmaConfig.bCnt;
    edmaParam.srcBIdx    = (int16_t)0;
    edmaParam.destBIdx   = (int16_t)0;
    edmaParam.srcCIdx    = (int16_t)0;
    edmaParam.destCIdx   = (int16_t)0;
    edmaParam.linkAddr   = 0xFFFFU;
    /*
     * (BIT-0, BIT-1)  -   Source Address Mode & destination Address Mode is by default Linear
     * (BIT-3)         -   Static Entry is by default normal
     * (BIT-8 - BIT-10)-   FIFO width is by default 8-bit
     * (BIT-11)        -   Early completion is by default false
     */
    edmaParam.opt |= (EDMA_SYNC_A);

    EDMASetPaRAM(baseAddr, chanCfg->channel, &edmaParam);

    errorCode = DPEDMA_setup_shadow_link(edmaHandle, chanCfg->channel, chanCfg->channelShadow, &edmaParam);

exit:
    return (errorCode);
}

/**
 *  @b Description
 *  @n
 *     Utility function for configuring a simple EDMA transfer used for transferring
 *     two specific 32-bit word (from a table of 16 words each containing a 1-hot signature)
 *     to the HWA's DMA completion register. The counts and addresses
 *     can be obtained from HWA APIs issued for configuring HWA.
 *     This is used to implement the DMA based trigger mode
 *     of the HWACC (search for "DMA based trigger" in the HWACC spec document)
 *
 *  @param[in]  edmaHandle          EDMA driver handle.
 *  @param[in]  chanCfg             pointer to EDMA Channel configuration
 *  @param[in]  hwaHandle           HWA driver handle.
 *  @param[in]  dmaTriggerSource1   HWA paramset trigger source 1
 *  @param[in]  dmaTriggerSource2   HWA paramset trigger source 2
 *  @param[in]  isEventTriggered    true if chId is event triggered else false
 *
 *  \ingroup    DPEDMA_EXTERNAL_FUNCTION
 *
 *  @retval
 *      EDMA driver error code, see "EDMA_ERROR_CODES" in EDMA API.
 */
int32_t DPEDMAHWA_configTwoHotSignature(
    EDMA_Handle     edmaHandle,
    DPEDMA_ChanCfg *chanCfg,
    HWA_Handle      hwaHandle,
    uint8_t         dmaTriggerSource1,
    uint8_t         dmaTriggerSource2,
    bool            isEventTriggered)
{
    uint32_t         baseAddr;
    EDMACCPaRAMEntry edmaParam;
    int32_t          errorCode = DPEDMA_NO_ERROR;
    HWA_SrcDMAConfig dmaConfig[2];

    if ((chanCfg == NULL) || (hwaHandle == NULL))
    {
        errorCode = DPEDMA_EINVAL;
        goto exit;
    }

    /* Get DMA trigger configuration from HWA driver */
    HWA_getDMAconfig(hwaHandle, dmaTriggerSource1, &dmaConfig[0]);
    HWA_getDMAconfig(hwaHandle, dmaTriggerSource2, &dmaConfig[1]);

    baseAddr = EDMA_getBaseAddr(edmaHandle);
    if (baseAddr == 0)
    {
        errorCode = DPEDMA_EINVAL_EDMAADDR;
        goto exit;
    }

    /* Program Param Set */
    EDMACCPaRAMEntry_init(&edmaParam);
    edmaParam.srcAddr    = (uint32_t)SOC_virtToPhy((void *)dmaConfig[0].srcAddr);
    edmaParam.destAddr   = (uint32_t)SOC_virtToPhy((void *)dmaConfig[0].destAddr);
    edmaParam.aCnt       = (uint16_t)dmaConfig[0].aCnt;
    edmaParam.bCnt       = (uint16_t)dmaConfig[0].bCnt * 2U;
    edmaParam.cCnt       = (uint16_t)dmaConfig[0].cCnt;
    edmaParam.bCntReload = (uint16_t)edmaParam.bCnt;
    edmaParam.srcBIdx    = (int16_t)(dmaConfig[1].srcAddr - dmaConfig[0].srcAddr);
    edmaParam.destBIdx   = (int16_t)0;
    edmaParam.srcCIdx    = (int16_t)0;
    edmaParam.destCIdx   = (int16_t)0;
    edmaParam.linkAddr   = 0xFFFFU;
    /*
     * (BIT-0, BIT-1)  -   Source Address Mode & destination Address Mode is by default Linear
     * (BIT-3)         -   Static Entry is by default normal
     * (BIT-8 - BIT-10)-   FIFO width is by default 8-bit
     * (BIT-11)        -   Early completion is by default false
     */
    edmaParam.opt |= (EDMA_SYNC_A);

    EDMASetPaRAM(baseAddr, chanCfg->channel, &edmaParam);

    errorCode = DPEDMA_setup_shadow_link(edmaHandle, chanCfg->channel, chanCfg->channelShadow, &edmaParam);

exit:
    return (errorCode);
}
