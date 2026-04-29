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

#ifndef MMWL_IF_H
#define MMWL_IF_H

#ifdef __cplusplus
extern "C"
{
#endif

/* Bit manipulations */
#define GET_BIT_VALUE(data, noOfBits, location) ((((rlUInt32_t)(data)) >> (location)) & \
                                                 (((rlUInt32_t)((rlUInt32_t)1U << (noOfBits))) - (rlUInt32_t)1U))

/*Maximum number of different monitoring reports*/
#define MMWAVELINK_TEST_MAX_NUM_MON 40

#define MMWAVELINK_TEST_MON_TEMP       0U
#define MMWAVELINK_TEST_MON_RX_GAIN_PH 1U


    /**
     * @brief
     *  Mmwave Link Master Control Block
     *
     * @details
     *  The structure is used to hold all the relevant information for the
     *  Mmwave Link.
     */
    typedef struct MmwaveLink_MCB
    {
        /**
         * @brief   Handle to the BSS Mailbox
         */
        Mbox_Handle bssMailbox;

        /**
         * @brief   Semaphore handle for the mmWave Link
         */
        Semaphore_Handle linkSemaphore;

        /**
         * @brief   mmWave Link Spawning function
         */
        RL_P_OSI_SPAWN_ENTRY spawnFxn;

        /**
         * @brief   Status of the BSS:
         */
        volatile uint32_t bssStatus;

        /**
         * @brief   Counter which tracks of the number of times the spawn function was
         * overrun.
         */
        uint32_t spawnOverrun;
        /**
         * @brief   Handle to the CRC Channel
         */
        CRC_Handle crcHandle;
    } MmwaveLink_MCB;

    /**
     * @brief
     *  Millimeter Wave Demo statistics
     *
     * @details
     *  The structure is used to hold the statistics information for the
     *  Millimeter Wave demo
     */
    typedef struct MMWL_Stats_t
    {
        /*! @brief   Counter which tracks the number of frame trigger events from BSS */
        uint64_t frameTriggerReady;

        /*! @brief   Counter which tracks the number of failed calibration reports
         *           The event is triggered by an asynchronous event from the BSS */
        uint32_t failedTimingReports;

        /*! @brief   Counter which tracks the number of calibration reports received
         *           The event is triggered by an asynchronous event from the BSS */
        uint32_t calibrationReports;

        /*! @brief   Counter which tracks the number of sensor stop events received
         *           The event is triggered by an asynchronous event from the BSS */
        uint32_t sensorStopped;
    } MMWL_Stats;


    extern int32_t MmwaveLink_initLink(rlUInt8_t deviceType, rlUInt8_t platform);
    extern int32_t MmwaveLink_getRfBootupStatus(rlRfBootStatusCfg_t *ptrStatusCfg);
    extern int32_t MmwaveLink_getVersion(void);
    extern int32_t MmwaveLink_frameTrigger(uint8_t waitAe);
    extern int32_t MmwaveLink_Config(void);
    extern int32_t MmwaveLink_frameStop(uint8_t waitAe);
    extern void    MmwaveLink_initCfg(void);

#ifdef __cplusplus
}
#endif

#endif
