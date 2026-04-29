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

#ifndef DSS_DATA_PATH_H
#define DSS_DATA_PATH_H

#include <ti/sysbios/knl/Semaphore.h>

#include <ti/common/mmwave_error.h>
//#include <chains/RadarReceiverHighAcc_mmSDK/mmw_HighAccDemo/common/mmw_config.h>
#include "mmw_config.h"
#include <ti/drivers/adcbuf/ADCBuf.h>
#include <ti/drivers/edma/edma.h>
/*#include <chains/RadarReceiverHighAcc_mmSDK/radarProcess.h>*/
#include "radarProcess.h"
/*#include <modules/utilities/radarOsal_malloc.h>
#include <modules/utilities/cycle_measure.h>*/
#include "radarOsal_malloc.h"
#include "cycle_measure.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define EDMA_INSTANCE_A 0
#define EDMA_INSTANCE_B 1

#define DSP_CLOCK_SPEED_IN_MHZ   (600)
#define DSP_CLOCK_USEC_PER_CYCLE (0.0016666666f)

#define MMW_TM_DEMO_EDMASCATCHBUF_SIZE (0x1000)

    extern radarOsal_heapObj gRadarOsal_heapObj[RADARMEMOSAL_HEAPTYPE_MAXNUMHEAPS];

    /*! @brief DSP cycle profiling structure to accumulate different
        processing times in chirp and frame processing periods */
    typedef struct cycleLog_t_
    {
        float chirpProcMarginCurrInusec; /*!< @brief average margin for chirp processing */
        float chirpProcMarginMaxInusec; /*!< @brief best margin for chirp processing */
        float chirpProcMarginMinInusec; /*!< @brief worst margin for chirp processing */
        float frameProcMarginCurrInusec; /*!< @brief margin for current frame processing */
        float frameProcMarginMaxInusec; /*!< @brief best margin for frame processing */
        float frameProcMarginMinInusec; /*!< @brief worst margin for frame processing */
    } cycleLog_t;

    typedef struct outputToARM_t_
    {
        MmwDemo_detOutputHdr outputHeader;
        radarProcessOutput_t outputData;
    } outputToARM_t;


    /**
     * @brief
     *  Millimeter Wave Demo Data Path Information.
     *
     * @details
     *  The structure is used to hold all the relevant information for
     *  the data path.
     */
    typedef struct MmwDemo_DSS_DataPathObj_t
    {
        /*! @brief   configuration struction for signal processing chain */
        radarProcessConfig_t radarProcConfig;

        /*! @brief   Data struction for output to ARM */
        outputToARM_t *outputDataToArm;

        /*! @brief   Size of the data struction for output to ARM */
        uint32_t sizeOutputInfo;

        /*! @brief   handle to signal processing chain */
        void *haRangehandle;

        /*! @brief   RADARDEMO_highAccuRangeProc_errorCode */
        RADARDEMO_highAccuRangeProc_errorCode rangeProcErrorCode;

        /*! @brief   RADARDEMO_highAccuRangeProc_input */
        RADARDEMO_highAccuRangeProc_input *rangeProcInput;

        /*! @brief   RADARDEMO_highAccuRangeProc_output */
        RADARDEMO_highAccuRangeProc_output *rangeProcOutput;

        /*! @brief valid Profile index */
        uint32_t validProfileIdx;

        /*! @brief   Number of receive channels */
        uint32_t numPhyRxAntennas;

        /*! @brief number of ADC samples */
        uint32_t numAdcSamples;

        /*! @brief number of chirps per frame*/
        uint32_t numChirpsPerFrame;

        /*! @brief number of transmit antennas */
        uint32_t numTxAntennas;

        /*! @brief   Chirp Threshold configuration used for ADCBUF driver */
        uint8_t chirpThreshold;

        /*! @brief   Chirp Available Semaphore: */
        Semaphore_Handle chirpSemHandle;

        /*! @brief   Counter which tracks the number of chirps detected */
        uint32_t chirpInterruptCounter;

        /*! @brief   ADCBUF handle. */
        ADCBuf_Handle adcbufHandle;

        /*! @brief   Handle of the EDMA driver. */
        EDMA_Handle edmaHandle[2];

        /*! @brief   EDMA error Information when there are errors like missing events */
        EDMA_errorInfo_t EDMA_errorInfo;

        /*! @brief EDMA transfer controller error information. */
        EDMA_transferControllerErrorInfo_t EDMA_transferControllerErrorInfo;

        /*! @brief ADCBUF Configuration */
        MmwDemo_ADCBufCfg adcBufCfg;

        /*! @brief Semaphore handle for 1D EDMA completion. */
        Semaphore_Handle EDMA_1D_InputDone_semHandle[2];

        /*! @brief pointer to ADC buffer */
        cmplx16ImRe_t *ADCdataBuf;

        /*! @brief ADCBUF input samples in L2 scratch memory, ping and pong */
        cmplx16ImRe_t *adcDataL2;

        /*! @brief ADCBUF input samples in L2 scratch memory */
        int32_t *scratchBuf;

        /*! @brief Time stamp for the end of the frame processing. */
        uint32_t frameProcDoneTimeStamp;

        /*! @brief Time stamp for the beginning of the frame. */
        uint32_t frameStartTimeStamp;

        /*! @brief Time stamp for the beginning of the chirp. */
        uint32_t chirpStartTimeStamp;

        /*! @brief Time stamp for the beginning of the chirp. */
        uint32_t chirpEndTimeStamp;

        /*! @brief chirp counter modulo number of chirps per frame */
        uint32_t chirpCount;

        /*! @brief chirp counter modulo number of chirps per frame */
        uint32_t rxAntennaCount;

        /*! @brief chirp counter modulo number of Doppler bins */
        uint32_t dopplerBinCount;

        /*! @brief  DSP cycles for chirp and interframe processing and pending
         *          on EDMA data transferes*/
        cycleLog_t cycleLog;

        /*! @brief  Used for checking that chirp processing finshed on time */
        int32_t chirpProcToken;

        /*! @brief  Used for checking that inter frame processing finshed on time */
        int32_t interFrameProcToken;
    } MmwDemo_DSS_DataPathObj;

    /**
     *  @b Description
     *  @n
     *   Initializes data path state variables for 1D processing.
     *  @retval
     *      Not Applicable.
     */
    void MmwDemo_dataPathInit1Dstate(MmwDemo_DSS_DataPathObj *obj);

    /**
     *  @b Description
     *  @n
     *   Initializes EDMA driver.
     *  @retval
     *      Not Applicable.
     */
    int32_t MmwDemo_dataPathInitEdma(MmwDemo_DSS_DataPathObj *obj);

    /**
     *  @b Description
     *  @n
     *   Configures EDMA driver for all of the data path processing.
     *  @retval
     *      Not Applicable.
     */
    int32_t MmwDemo_dataPathConfigEdma(MmwDemo_DSS_DataPathObj *obj);

    /**
     *  @b Description
     *  @n
     *   Creates heap in L2 and L3 and allocates data path buffers,
     *   The heap is destroyed at the end of the function.
     *
     *  @retval
     *      Not Applicable.
     */
    void MmwDemo_dataPathConfigBuffers(uint32_t adcBufAddress, MmwDemo_Cfg *demoCfg, MmwDemo_DSS_DataPathObj *dataPathObj);

    /**
     *  @b Description
     *  @n
     *  Wait for transfer of data corresponding to the last 2 chirps (ping/pong)
     *  to the radarCube matrix before starting interframe processing.
     *  @retval
     *      Not Applicable.
     */
    void MmwDemo_waitEndOfChirps(MmwDemo_DSS_DataPathObj *obj);


    /**
     *  @b Description
     *  @n
     *    Chirp processing. It is called from MmwDemo_dssDataPathProcessEvents. It
     *    is executed per chirp
     *
     *  @retval
     *      Not Applicable.
     */
    void MmwDemo_processChirp(MmwDemo_DSS_DataPathObj *obj);

    /**
     *  @b Description
     *  @n
     *    Interframe processing. It is called from MmwDemo_dssDataPathProcessEvents
     *    after all chirps of the frame have been received and 1D FFT processing on them
     *    has been completed.
     *
     *  @retval
     *      Not Applicable.
     */
    void MmwDemo_interFrameProcessing(MmwDemo_DSS_DataPathObj *obj);

    /**
     *  @b Description
     *  @n
     *      Power of 2 round up function.
     */

    /*!*****************************************************************************************************************
     * \brief
     * Function Name       :    mmwavelib_dftSingleBin_1Ant
     *
     * \par
     * <b>Description</b>  :    Calculates single bin DFT. Profile: N/4*5 cycles
     *
     * \param[in]          :    inputBuf    Input with int16 complex samples, real in even, imaginary in odd location
     *
     * \param[in]          :    sincos      Table with sine cosine values, exp(-1j*2*pi*k/N),
     *                                      valuse are int16 in Q15 format, imaginary in even, real in odd location
     *
     * \param[out]         :    outputBuf   Single point DFT value, int32 complex value, real in even, imaginary in odd location
     *
     * \param[in]          :    length      Length of input buffer (size of DFT) must be power of 2
     *
     * \param[in]          :    doppInd     Index value at wich the DFT is calculated
     *
     * \return                  void
     *
     *******************************************************************************************************************
     */

#ifdef __cplusplus
}
#endif

#endif /* DSS_DATA_PATH_H */
