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

#ifndef MSS_LVDS_STREAM_H
#define MSS_LVDS_STREAM_H

#ifdef __cplusplus
extern "C"
{
#endif

#include <kernel/dpl/SemaphoreP.h>
#include <ti/utils/hsiheader/hsiheader.h>

/**
 * @brief   This is the maximum number of EDMA Channels which is used by
 * the HW Session
 */
#define MMWDEMO_LVDS_STREAM_HW_SESSION_MAX_EDMA_CHANNEL 11U

/**
 * @brief   This is the maximum number of EDMA Channels which is used by
 * the SW Session
 */
#define MMWDEMO_LVDS_STREAM_SW_SESSION_MAX_EDMA_CHANNEL 3U

    /**
     * @brief
     *  LVDS streaming user data header
     *
     * @details
     *  The LVDS SW streaming user data header.
     */
    typedef struct MmwDemo_LVDSUserDataHeader
    {
        /**
         * @brief   Frame number.
         */
        uint32_t frameNum;

        /**
         * @brief   Sub-Frame number. Always 0 when advanced frame is not enabled.
         *          Note although the subFrameNum does not need to be 16-bits (it needs to be
         *          only 8-bits), we keep it 16-bit for parsing convenience as compiler
         *          does not insert holes in this case
         */
        uint16_t subFrameNum;

        /**
         * @brief   Number of detected objects.
         */
        uint16_t detObjNum;
    } MmwDemo_LVDSUserDataHeader_t;


    /**
     * @brief
     *  LVDS streaming MCB
     *
     * @details
     *  The LVDS streaming MCB.
     */
    typedef struct MmwDemo_LVDSStream_MCB
    {
        /**
         * @brief   Handle to the CBUFF Driver
         */
        CBUFF_Handle cbuffHandle;

        /**
         * @brief   EDMA Channel Allocator Index for the HW Session
         */
        uint8_t hwSessionEDMAChannelAllocatorIndex;

        /**
         * @brief   EDMA Channel Resource Table: This is used for creating the CBUFF Session.
         */
        CBUFF_EDMAChannelCfg hwSessionEDMAChannelTable[MMWDEMO_LVDS_STREAM_HW_SESSION_MAX_EDMA_CHANNEL];

        /**
         * @brief   EDMA Channel Allocator Index for the SW Session
         */
        uint8_t swSessionEDMAChannelAllocatorIndex;

        /**
         * @brief   EDMA Channel Resource Table: This is used for creating the CBUFF Session.
         */
        CBUFF_EDMAChannelCfg swSessionEDMAChannelTable[MMWDEMO_LVDS_STREAM_SW_SESSION_MAX_EDMA_CHANNEL];

        /**
         * @brief   HW session HSI header.
         */
        HSIHeader *ptrHwSessionHSIHeader;

        /**
         * @brief   True if hw session HSI header is allocated, false otherwise
         */
        bool isHwSessionHSIHeaderAllocated;

        /**
         * @brief   SW session HSI header.
         */
        HSIHeader swSessionHSIHeader;

        /**
         * @brief   Handle to the HW CBUFF Session Handle.
         */
        CBUFF_SessionHandle hwSessionHandle;

        /**
         * @brief   Handle to the SW CBUFF Session Handle.
         */
        CBUFF_SessionHandle swSessionHandle;

        /**
         * @brief   Number of HW frame done interrupt received.
         */
        uint16_t hwFrameDoneCount;

        /**
         * @brief   Number of SW frame done interrupt received.
         */
        uint16_t swFrameDoneCount;

        /**
         * @brief   Semaphore handle to signal hw session done.
         */
        SemaphoreP_Object hwFrameDoneSemHandle;

        /**
         * @brief   Semaphore handle to signal sw session done.
         */
        SemaphoreP_Object swFrameDoneSemHandle;

        /**
         * @brief   Pointer to user data header.
         */
        MmwDemo_LVDSUserDataHeader_t *userDataHeader;
    } MmwDemo_LVDSStream_MCB_t;

    int32_t MmwDemo_LVDSStreamInit(void);
    int32_t MmwDemo_LVDSStreamHwConfig(uint8_t subFrameIndx);
    int32_t MmwDemo_LVDSStreamSwConfig(uint32_t                  numObjOut,
                                       DPIF_PointCloudCartesian *objOut,
                                       DPIF_PointCloudSideInfo  *objOutSideInfo);
    void    MmwDemo_configLVDSHwData(uint8_t subFrameIndx);
    void    MmwDemo_LVDSStreamDeleteHwSession(void);
    void    MmwDemo_LVDSStreamDeleteSwSession(void);

#ifdef __cplusplus
}
#endif

#endif
