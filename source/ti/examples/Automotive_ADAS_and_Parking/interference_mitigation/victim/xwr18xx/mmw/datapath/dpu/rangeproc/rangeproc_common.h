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

/**
 *   @file  rangeproc_common.h
 *
 *   @brief
 *      Implements Common definition across rangeProc DPU.
 */

/**
 * @mainpage RangeProc DPU
 * [TOC]
 * This DPU implements range processing using hardware accelerator(HWA) and DSP.
 *
 *  @section dpu_range_intro RangeProc DPU
 *
 *  Description
 *  ----------------
 *
 *  Range Processing Unit takes RF data in ADC buffer, computes 1D FFT and saves results in
 * radarCube in the requested format.
 *
 *  Range Processing includes two DPU implementations:
 *
 *   DPU         |  runs on cores
 *  :------------|:----------------
 *  rangeProcHWA|  R4F or DSP
 *  rangeProcDSP|     DSP
 *
 *
 *  Data Interface
 *  ----------------
 *
 *  Range processing only supports 16bits complex data in ImRe format (@ref DPIF_DATAFORMAT_COMPLEX16_IMRE).\n
 *  Range processing data Input interface is defined by @ref DPIF_ADCBufData_t.\n
 *  Range processing data Output interface is define by @ref DPIF_RadarCube_t.\n
 *  The parameters for radarCube are defined in @ref DPU_RangeProcHWA_StaticConfig_t or @ref DPU_RangeProcDSP_StaticConfig_t.
 *
 *  Both rangeProcHWA and rangeProcDSP has the same data interface as described above. However rangeProcHWA
 *  supports more input and output formats. Refer to each DPU for more details.
 *
 *
 *  Antenna Coupling Signature Removal
 *  ----------------
 *
 *  Antenna coupling signature dominates the range bins close to the radar.
 *  These are the bins in the range FFT output located around DC.
 *
 *  This feature can be enabled/disabled through configuration @ref DPU_RangeProc_CalibDcRangeSigCfg_t at configure time or at run time.
 *
 *  After the feature is enabled, it does calibration for
 *  @ref DPU_RangeProc_CalibDcRangeSigCfg_t::numAvgChirps doppler chirps.
 *  During calibration, each of the specified range bins
 *  ([@ref DPU_RangeProc_CalibDcRangeSigCfg_t::negativeBinIdx,
 *  @ref DPU_RangeProc_CalibDcRangeSigCfg_t::positiveBinIdx]) for each of the
 *  virtual antennas are accumulated over the specified number of chirps ("numAvgChirps")
 *  and at the end of the period, the average is computed for each range bin
 *  and each virtual antenna combination.
 *
 *  It is assumed that no objects are present in the vicinity of the radar during
 *  this calibration period. After calibration is done, the removal starts for
 *  all subsequent frames for each range bin and virtual  antenna,  average estimate is
 *  subtracted from the corresponding received samples in real-time for subsequent processing.
 *
 *  @note The number of chirps to average(numAvgChirps) must be power of 2.
 *
 *  Interference Mitigation
 *  ----------------
 *
 *  This DPU is part of the interference mitigation lab. On both DSP and HWA based
 *  DPU, interference detection and mitigation happens on the DSP only.
 *  If enabled in rangeprochwa, data is first sent to the DSP L1 memory and then piped
 *  to HWA in this case.
 *
 *  This feature can be enabled/disabled through configuration @ref DPU_RangeProc_IntfMitgCfg_t at configure time or at run time.
 *
 *  The processing on HWA has not been changed otherwise. When interference mitigation is
 *  disabled as part of pre start config, the DPU does not allocate memory for it. On HWA,
 *  data is sent directly to HWA instead of being routed via DSP memory.
 *
 *  Refer to <a href="https://www.ti.com/lit/an/swra662/swra662.pdf">this</a> app note for more details on interference detection and mitigation.
 *
 *  RangeProc DPUs
 *  ---------------------
 *  - RangeProc using HWA \ref dpu_rangehwa
 *  - RangeProc using DSP \ref dpu_rangedsp
 *
 */
/**************************************************************************
 *************************** Include Files ********************************
 **************************************************************************/
#ifndef RANGEPROC_COMMON_H
#define RANGEPROC_COMMON_H

/* Standard Include Files. */
#include <stdint.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

/**
@defgroup DPU_RANGEPROC_EXTERNAL_FUNCTION            rangeProc DPU External Functions
@ingroup RANGE_PROC_DPU
@brief
*   The section has a list of all the exported API which the applications need to
*   invoke in order to use the rangeProc DPU
*/
/**
@defgroup DPU_RANGEPROC_EXTERNAL_DATA_STRUCTURE      rangeProc DPU External Data Structures
@ingroup RANGE_PROC_DPU
@brief
*   The section has a list of all the data structures which are exposed to the application
*/
/**
@defgroup DPU_RANGEPROC_ERROR_CODE                   rangeProc DPU Error Codes
@ingroup RANGE_PROC_DPU
@brief
*   The section has a list of all the error codes which are generated by the sampleProc DPU
*/
/**
@defgroup DPU_RANGEPROC_INTERNAL_FUNCTION            rangeProc DPU Internal Functions
@ingroup RANGE_PROC_DPU
@brief
*   The section has a list of all internal API which are not exposed to the external
*   applications.
*/
/**
@defgroup DPU_RANGEPROC_INTERNAL_DATA_STRUCTURE      rangeProc DPU Internal Data Structures
@ingroup RANGE_PROC_DPU
@brief
*   The section has a list of all internal data structures which are used internally
*   by the rangeProc DPU module.
*/
/**
@defgroup DPU_RANGEPROC_INTERNAL_DEFINITION          rangeProc DPU Internal Definitions
@ingroup RANGE_PROC_DPU
@brief
*   The section has a list of all internal definitions which are used internally
*   by the rangeProc DPU.
*/

#ifdef __cplusplus
extern "C"
{
#endif

/** @brief Maximum number of 1D FFT bins in DC range antenna signature compensation */
#define DPU_RANGEPROC_SIGNATURE_COMP_MAX_BIN_SIZE 32

    /**
     * @brief
     *  Data Path DC range signature compensation
     *
     * @details
     *  The structure contains the DC range antenna signature removeal configuration used in data path
     *
     *  \ingroup DPU_RANGEPROC_EXTERNAL_DATA_STRUCTURE
     */
    typedef struct DPU_RangeProc_CalibDcRangeSigCfg_t
    {
        /*! @brief    enabled flag:  1-enabled 0-disabled */
        uint16_t enabled;

        /*! @brief    maximum negative range bin (1D FFT index) to be compensated */
        int16_t negativeBinIdx;

        /*! @brief    maximum positive range bin (1D FFT index) to be compensated */
        int16_t positiveBinIdx;

        /*! @brief    number of chirps in the averaging phase */
        uint16_t numAvgChirps;
    } DPU_RangeProc_CalibDcRangeSigCfg;

    /**
     * @brief
     *  A structure used to hold 'interference mitigation' parameters and thresholds.
     *  \ingroup DPU_RANGEPROC_EXTERNAL_DATA_STRUCTURE
     */
    typedef struct DPU_RangeProc_IntfMitgCfg_t
    {
        /*! @brief   Enable flag for interference  */
        uint16_t enabled;
        /*! @brief   Enable flag for threshold calculation  */
        uint16_t calcThresh;
        /*! @brief   Enable flag for linear interpolation  */
        uint16_t performLinearInterp;
        /*! @brief   Threshold factor for the absolute value of the ADC data.  */
        int16_t threshFacAbs;
        /*! @brief   Threshold  factor  for the absolute value of the 'first difference' of 'ADC data'.  */
        int16_t threshFacAbsDiff;
        /*! @brief   Fractional bitwidth content of the threshAbsFac and threshFacAbsDiff.  */
        int16_t threshFacBitwidth;
        /*! @brief  Computed threshold of the absolute value of the 'ADC data'.  */
        int16_t threshAbs;
        /*! @brief  Computed threshold of the 'AbsDiff' value of the 'ADC data'.  */
        int16_t threshAbsDiff;
    } DPU_RangeProc_IntfMitgCfg;

    /**
     * @brief
     *  Data processing Unit statistics
     *
     * @details
     *  The structure is used to hold the statistics of the DPU
     *
     *  \ingroup DPU_RANGEPROC_EXTERNAL_DATA_STRUCTURE
     */
    typedef struct DPU_RangeProc_stats_t
    {
        /*! @brief total processing time during all chirps in a frame excluding EDMA waiting time*/
        uint32_t processingTime;

        /*! @brief total wait time for EDMA data transfer during all chirps in a frame*/
        uint32_t waitTime;
    } DPU_RangeProc_stats;

#ifdef __cplusplus
}
#endif

#endif
