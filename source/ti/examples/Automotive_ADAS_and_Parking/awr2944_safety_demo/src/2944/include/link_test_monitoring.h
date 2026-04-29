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

#ifndef LINKTESTMON_H
#define LINKTESTMON_H

#ifdef __cplusplus
extern "C" {
#endif

/*Maximum number of different monitoring reports*/
#define MMWAVELINK_TEST_MAX_NUM_MON 40

#define MMWAVELINK_TEST_MON_TEMP       0U
#define MMWAVELINK_TEST_MON_RX_GAIN_PH 1U

/**/

#define MMWAVELINK_TESTCASE_1   1

/**
 * @brief
 *  Monitoring testcases
 *
 * @details
 *  Enumeration that describes the supported
 *  monitoring testcases
 */
typedef enum MmwaveLink_monTest_e
{
    /**
     * @brief   This test enables only RX1 and checks if the
     * corresponding reports are received only for RX1
     * Note RX is indexed from zero (RX0, RX1, RX2, RX3)
     */
    MmwaveLink_monTest_1     = 1,

    /**
     * @brief
     */
    MmwaveLink_monTest_2,

    /**
     * @brief
     */
    MmwaveLink_monTest_none

}MmwaveLink_monTest;



/* Monitoring Report Structures */
typedef struct monitoringDataAe
{
    rlMonTempReportData_t      monTempReport;
    rlMonRxGainPhRep_t         monRxGainPhRep;
    rlMonRxIfStageRep_t        monRxIfStageRep;
    rlMonTxPowRep_t            monTx0powRep;
    rlMonTxPowRep_t            monTx1powRep;
    rlMonTxPowRep_t            monTx2powRep;
    rlMonTxPowRep_t            monTx3powRep;
    rlMonTxBallBreakRep_t      monTx0BallbreakRep;
    rlMonTxBallBreakRep_t      monTx1BallbreakRep;
    rlMonTxBallBreakRep_t      monTx2BallbreakRep;
    rlMonTxBallBreakRep_t      monTx3BallbreakRep;
    rlMonAdvTxGainPhaMisRep_t  monAdvTxGainPhMisMatchRep;
    rlMonTxPhShiftRep_t        monTx0PhShiftRep;
    rlMonTxPhShiftRep_t        monTx1PhShiftRep;
    rlMonTxPhShiftRep_t        monTx2PhShiftRep;
    rlMonTxPhShiftRep_t        monTx3PhShiftRep;
    rlMonSynthFreqRep_t        monSynthFreqRep;
    rlMonExtAnaSigRep_t        monExtAnaSigRep;
    rlMonTxIntAnaSigRep_t      monTx0IntAnaSigRep;
    rlMonTxIntAnaSigRep_t      monTx1IntAnaSigRep;
    rlMonTxIntAnaSigRep_t      monTx2IntAnaSigRep;
    rlMonTxIntAnaSigRep_t      monTx3IntAnaSigRep;
    rlMonRxIntAnaSigRep_t      monRxIntAnaSigRep;
    rlMonPmclkloIntAnaSigRep_t monPmClkIntAnaSigRep;
    rlMonGpadcIntAnaSigRep_t   monGpadcIntAnaSigRep;
    rlMonPllConVoltRep_t       monPllConvVoltRep;
    rlMonDccClkFreqRep_t       monDccClkFreqRep;
    rlMonRxMixrInPwrRep_t      monRxMixrInPwrRep;
    rlRfInitComplete_t         monRfInit;
    rlMonSynthFreqNonLiveRep_t monSynthFreqNonLiveRep;
}monitoringDataAe_t;

int32_t MmwaveLink_setCalMonConfig (void);
int32_t MmwaveLink_setInitTimeCalibConfig (int8_t enAllCalib, uint8_t platformType);
int32_t MmwaveLink_setRunTimeCalibConfig (void);
void MmwaveLink_printMonitoringResult(void);
int32_t MmwaveLink_CheckMonitoringReport(uint32_t frameCnt);
int32_t MmwaveLink_monitoring(uint8_t platformType);
int32_t MmwaveLink_setRfAnaMonConfigCq (void);
int32_t MmwaveLink_setRfRxIfSatMonConfig (void);


#ifdef __cplusplus
}
#endif

#endif
