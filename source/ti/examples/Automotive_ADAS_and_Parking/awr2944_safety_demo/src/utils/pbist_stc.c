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

/*
 * pbist_stc.c
 *
 *  Created on: Apr 9, 2023
 *      Author: a0502533
 */
/*================================================================

Include Files

==================================================================*/
#include <sdl/sdl_pbist.h>
#include <sdl/dpl/sdl_dpl.h>
#include <sdl/include/sdl_types.h>
#include <sdl/sdl_stc.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <kernel/nortos/dpl/r5/HwiP_armv7r_vim.h>
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#include "ti_drivers_config.h"
/*==================================================================

Macros

===================================================================*/
#define PBIST_INSTANCE_NAME_MAX_LENGTH    20
#define APP_PBIST_TIMEOUT   (100000000U)
#define NUM_HWI_OBJS  256

/*===================================================================

Global Variables

=====================================================================*/
static int32_t SDL_TEST_findAvailObj(); 
static int32_t SDL_TEST_findObj(HwiP_Object *obj);
static int32_t SDL_TEST_deregisterInterrupt(pSDL_DPL_HwipHandle handle); 
static int32_t SDL_TEST_enableInterrupt(uint32_t intNum);
static pSDL_DPL_HwipHandle SDL_TEST_registerInterrupt(SDL_DPL_HwipParams *pParams);
static int32_t SDL_TEST_disableInterrupt(uint32_t intNum);
static void* SDL_TEST_addrTranslate(uint64_t addr, uint32_t size);
static int32_t SDL_TEST_dplInit(void);

static SDL_DPL_Interface dpl_interface =
{
    .enableInterrupt = (pSDL_DPL_InterruptFunction) SDL_TEST_enableInterrupt,
    .disableInterrupt = (pSDL_DPL_InterruptFunction) SDL_TEST_disableInterrupt,
    .registerInterrupt = (pSDL_DPL_RegisterFunction) SDL_TEST_registerInterrupt,
    .deregisterInterrupt = (pSDL_DPL_DeregisterFunction) SDL_TEST_deregisterInterrupt,
    .delay = (pSDL_DPL_DelayFunction) ClockP_sleep,
    .addrTranslate = (pSDL_DPL_AddrTranslateFunction) SDL_TEST_addrTranslate
};



typedef struct PBIST_TestHandle_s
{
    char testName[PBIST_INSTANCE_NAME_MAX_LENGTH];
    SDL_PBIST_inst pbistInst;
    SDL_pbistRegs *pPBISTRegs;
    uint32_t numPBISTRuns;
    SDL_PBIST_configNeg PBISTNegConfigRun;
    uint32_t interruptNumber;
    volatile bool doneFlag;
} PBIST_TestHandle_t;

PBIST_TestHandle_t PBIST_TestHandleArray[2] =
{
    {
        .testName               = "TOP PBIST",
        .pbistInst              = SDL_PBIST_INST_TOP,
        .pPBISTRegs             = (SDL_pbistRegs *)SDL_TOP_PBIST_U_BASE,
        .numPBISTRuns           = 1u,
        .interruptNumber        = SDL_MSS_INTR_TOP_PBIST_DONE_INT,
        .doneFlag               = false,                /* Initialize done flag  */
    },
    {
        .testName               = "DSP PBIST",
        .pbistInst              = SDL_PBIST_INST_DSS,
        .pPBISTRegs             = (SDL_pbistRegs *)SDL_DSS_DSP_PBIST_U_BASE,
        .numPBISTRuns           = 1u,
        .interruptNumber        = SDL_MSS_INTR_DSS_DSP_PBIST_CTRL_DONE,
        .doneFlag               = false,                /* Initialize done flag  */
    },
};

HwiP_Object gHwiObjects[NUM_HWI_OBJS];
uint32_t gHwiAvail[NUM_HWI_OBJS];

volatile int32_t test_Result;

/*===================================================================================

Function Declarations & Definitions

=====================================================================================*/
int32_t PBIST_runTest(uint32_t instanceId, bool runNegTest);
void STC_test_main();

/**
 * @brief Internal function for interrupts management
 * 
 * @return int32_t 
 */
static int32_t SDL_TEST_findAvailObj()
{
    int i = 0;

    for (i = 0; i < NUM_HWI_OBJS; i++)
    {
        if (gHwiAvail[i] == true)
        {
            gHwiAvail[i] = false;
            break;
        }
    }
    if (i == NUM_HWI_OBJS)
    {
        i = -1;
    }
    return i;
}

/**
 * @brief Internal function for interrupts management
 * 
 * @param obj 
 * @return int32_t 
 */
static int32_t SDL_TEST_findObj(HwiP_Object *obj)
{
    int i = 0;

    for (i = 0; i < NUM_HWI_OBJS; i++)
    {
        if (&gHwiObjects[i] == obj)
        {
            break;
        }
    }
    if (i == NUM_HWI_OBJS)
    {
        i = -1;
    }
    return i;
}

/**
 * @brief This function will register the specific interrupt number passed.
 * 
 * @param pParams 
 * @return pSDL_DPL_HwipHandle 
 */
static pSDL_DPL_HwipHandle SDL_TEST_registerInterrupt(SDL_DPL_HwipParams *pParams)
{
    HwiP_Params hwipParams;
    HwiP_Params_init(&hwipParams);
    int32_t objNum;

    hwipParams.args = (void *)pParams->callbackArg;
#if !defined(SOC_AWR294X) && !defined(SOC_AM273X) && !defined(SOC_AM263X)
    /*
     * For M4F, external interrupt #10 at NVIC is
     * 16 internal interrupts + external interrupt number at NVIC
     */
#if defined (R5F_CORE)
	hwipParams.intNum = pParams->intNum;
#else
	hwipParams.intNum = pParams->intNum + 16;
#endif
#else
    hwipParams.intNum = pParams->intNum;
#endif

    hwipParams.callback = pParams->callback;

    objNum = SDL_TEST_findAvailObj();

    if (objNum != -1)
    {
        HwiP_construct(&gHwiObjects[objNum], &hwipParams);
    }

    return &gHwiObjects[objNum];
}

/**
 * @brief This function will deregister the specific interrupt number passed.
 * 
 * @param handle 
 * @return int32_t 
 */
static int32_t SDL_TEST_deregisterInterrupt(pSDL_DPL_HwipHandle handle)
{
    int32_t objNum;
    objNum = SDL_TEST_findObj(handle);
    if (objNum != -1)
    {
        gHwiAvail[objNum] = true;
    }
    HwiP_destruct(handle);
    return SDL_PASS;
}

/**
 * @brief This function will enable the specific interrupt number passed.
 * 
 * @param intNum 
 * @return int32_t 
 */
static int32_t SDL_TEST_enableInterrupt(uint32_t intNum)
{
#if !defined(SOC_AWR294X) && !defined(SOC_AM273X) && !defined(SOC_AM263X)
	/*
     * For M4F, external interrupt #10 at NVIC is
     * 16 internal interrupts + external interrupt number at NVIC
     */

	#if defined (M4F_CORE)
    HwiP_enableInt(intNum + 16);
	#endif
	#if defined (R5F_CORE)
	HwiP_enableInt(intNum);
	#endif
#else
	HwiP_enableInt(intNum);
#endif
    return SDL_PASS;
}

/**
 * @brief This function will disable the specific interrupt number passed.
 * 
 * @param intNum 
 * @return int32_t 
 */
static int32_t SDL_TEST_disableInterrupt(uint32_t intNum)
{
#if !defined(SOC_AWR294X) && !defined(SOC_AM273X) && !defined(SOC_AM263X)
    /*
     * For M4F, external interrupt #10 at NVIC is
     * 16 internal interrupts + external interrupt number at NVIC
     */
	#if defined (M4F_CORE)
    HwiP_disableInt(intNum + 16);
	#endif
	#if defined (R5F_CORE)
	HwiP_disableInt(intNum);
	#endif
#else
	HwiP_disableInt(intNum);
#endif

    return SDL_PASS;
}

/**
 * @brief This function is used to get a translation for a 64-bit address to local address space. 
 * It is expected that the requested adddress will remain available at the returned address and not be removed.
 * 
 * @param addr 
 * @param size 
 * @return void* 
 */
static void* SDL_TEST_addrTranslate(uint64_t addr, uint32_t size)
{
    uint32_t transAddr = (uint32_t)(-1);

    transAddr = (uint32_t)AddrTranslateP_getLocalAddr(addr);

    return (void *)transAddr;
}

/**
 * @brief This function initializes the DPL interface structure with the functions provided by the application. 
 * These functions are application dependent, so it is required to be passed by the user.
 * 
 * @return int32_t 
 */
static int32_t SDL_TEST_dplInit(void)
{
    SDL_ErrType_t ret = SDL_PASS;
    int32_t i;

    for (i = 0; i < NUM_HWI_OBJS; i++)
    {
        gHwiAvail[i] = true;
    }

    ret = SDL_DPL_init(&dpl_interface);

    return ret;
}

/**
 * @brief Performs the PBIST operation 
 * 
 */
void pbist_main()
{
     /* Declarations of variables */
    int32_t    result = SDL_PASS;
    int32_t    testResult = 0;

    /* Init Dpl */
    result = SDL_TEST_dplInit();
    if (result != SDL_PASS)
    {
       DebugP_log("Error: DPL Init Failed\r\n");
    }
    DebugP_log("\r\n");
    
    DebugP_log("\n PBIST Application\r\n");
    /*Read the status of PBIST test conducted by the primary bootloader and print the status*/
    
     /* Run the test for diagnostics first */
    testResult = PBIST_runTest(SDL_PBIST_INST_DSS, true);
    if (testResult == 0)
    {
       /* Run test on selected instance */
        testResult = PBIST_runTest(SDL_PBIST_INST_DSS, false);
    }
    
    /* Run the test for diagnostics first */
    testResult = PBIST_runTest(SDL_PBIST_INST_TOP, true);

    if (testResult == 0)
    {
      /* Run test on selected instance */
      testResult = PBIST_runTest(SDL_PBIST_INST_TOP, false);
    }

    if(testResult != 0)
    {
        DebugP_log("PBIST failed\n");
    }

}

/**
 * @brief Helper fucntion for pbist_main()
 * 
 * @param instanceId 
 * @param runNegTest 
 * @return int32_t 
 */
int32_t PBIST_runTest(uint32_t instanceId, bool runNegTest)
{
    int32_t testResult = 0;
    SDL_ErrType_t status;
    bool PBISTResult;
    SDL_PBIST_testType testType;

    uint64_t testStartTime , testEndTime;
    uint64_t diffTime;

  if (instanceId == SDL_PBIST_INST_TOP)
  {
    if (runNegTest == true)
    {
        DebugP_log("\n Starting PBIST failure insertion test on TOP PBIST\r\n",
                    PBIST_TestHandleArray[instanceId].testName,
                    instanceId);
    
        testType = SDL_PBIST_NEG_TEST;
    }
    else
    {
        DebugP_log("\n Starting PBIST test on TOP PBIST\r\n",
                    PBIST_TestHandleArray[instanceId].testName,
                    instanceId);
    
        testType = SDL_PBIST_TEST;
    }
  }

  if (instanceId == SDL_PBIST_INST_DSS)
  {
        if (runNegTest == true)
        {
           DebugP_log("\n Starting PBIST failure insertion test on DSP PBIST\r\n",
                       PBIST_TestHandleArray[instanceId].testName,
                       instanceId);
        
            testType = SDL_PBIST_NEG_TEST;
        } 
        else
        {
             DebugP_log("\n Starting PBIST test on DSP PBIST\r\n",
                         PBIST_TestHandleArray[instanceId].testName,
                         instanceId);
        
              testType = SDL_PBIST_TEST;
        } 
  }

  /* Get start time of test */
  testStartTime = ClockP_getTimeUsec();  
  status = SDL_PBIST_selfTest((SDL_PBIST_inst)PBIST_TestHandleArray[instanceId].pbistInst, testType, APP_PBIST_TIMEOUT, &PBISTResult);
  if ((status != SDL_PASS) || (PBISTResult == false))
  {
      testResult = -1;
  }

  /* Record test end time */
  testEndTime = ClockP_getTimeUsec();  
  
  diffTime = testEndTime-testStartTime;

  if((status == SDL_PASS) && (testType == SDL_PBIST_TEST))
  {
        
    if (instanceId == SDL_PBIST_INST_TOP)
    {

                  DebugP_log(" PBIST complete for ADCBUF\r\n");
                  DebugP_log(" PBIST complete for TPCC\r\n");
                  DebugP_log(" PBIST complete for MAILBOX\r\n");
                  DebugP_log(" PBIST complete for COREB VIM\r\n");
                  DebugP_log(" PBIST complete for MCAN\r\n");
                  DebugP_log(" PBIST complete for SPIA\r\n");
                  DebugP_log(" PBIST complete for SPIB\r\n");
                  DebugP_log(" PBIST complete for CORE B R5FSS RAM\r\n");
                  DebugP_log(" PBIST complete for MSS_L2_1\r\n");
                  DebugP_log(" PBIST complete for CPSW\r\n");
                  DebugP_log(" PBIST complete for GPADC\r\n");
                  DebugP_log(" PBIST complete for RETRAM\r\n");
                  DebugP_log(" PBIST complete for STCROM\r\n");
                  DebugP_log(" PBIST complete for CORE B ATCM\r\n");
                  DebugP_log(" PBIST complete for CORE B BTCM\r\n");

    }
    
    else if (instanceId == SDL_PBIST_INST_DSS)
    {
                 DebugP_log(" PBIST complete for DSS C66 STCROM\r\n");
                 DebugP_log(" PBIST complete for HWA STCROM\r\n");
                 DebugP_log(" PBIST complete for DSS PBISTROM\r\n");
                 DebugP_log(" PBIST complete for C66 L1D\r\n");
                 DebugP_log(" PBIST complete for C66 L1P\r\n");
                 DebugP_log(" PBIST complete for PBIST C66 L2 TAG\r\n");
                 DebugP_log(" PBIST complete for DSS HWA\r\n");
                 DebugP_log(" PBIST complete for DSS HWA MBOX\r\n");
                 DebugP_log(" PBIST complete for PBIST DSS L3 BANKA SUB0\r\n");
                 DebugP_log(" PBIST complete for PBIST DSS L3 BANKB SUB0\r\n");
                 DebugP_log(" PBIST complete for PBIST DSS L3 BANKC SUB0\r\n");
                 DebugP_log(" PBIST complete for DSS MBOX RAM\r\n");
                 DebugP_log(" PBIST complete for DSS TPCC RAM\r\n");
                 DebugP_log(" PBIST complete for DSS L2 BANK0\r\n");
                 DebugP_log(" PBIST complete for DSS L2 BANK1\r\n");
                 DebugP_log(" PBIST complete for DSS L2 PARITY\r\n");
                 DebugP_log(" PBIST complete for HWA RAM\r\n");
                 DebugP_log(" PBIST complete for DSS CBUF\r\n");
                 DebugP_log(" PBIST complete for PBIST DSS L3 BANKA SUB1\r\n");
                 DebugP_log(" PBIST complete for PBIST DSS L3 BANKB SUB1\r\n");
                 DebugP_log(" PBIST complete for PBIST DSS L3 BANKB SUB2\r\n");
                 DebugP_log(" PBIST complete for PBIST DSS L3 BANKC SUB1\r\n");

    }
    
      if (testResult == SDL_PASS)
      {
            DebugP_log("\r\nAll tests have passed. \r\n");
      }
      else
      {
            DebugP_log("\r\nSome tests have failed. \r\n");
      }
  }  
        
 
      
    if((status == SDL_PASS) && (testType == SDL_PBIST_NEG_TEST))
    {
       if (instanceId == SDL_PBIST_INST_TOP)
       {
         DebugP_log(" PBIST failure Insertion test complete for TOP BIST\r\n");
         DebugP_log("PBIST Failure Insertion Test completed in %d micro secs \r\n", (uint32_t)diffTime );
       }
       else if (instanceId == SDL_PBIST_INST_DSS)
       {
         DebugP_log(" PBIST failure Insertion test complete for DSP BIST\r\n");
         DebugP_log("PBIST Failure Insertion Test completed in %d micro secs \r\n", (uint32_t)diffTime );
       }
    }
    
    return (testResult);
}

/**
 * @brief Helper fucntion for LBIST test on MSS core
 * 
 */
void STC_test_main()
{
    int32_t sdlResult=SDL_PASS;

    /* Two type of test cases are supported\
        1.SDL_STC_TEST       (STC should pass for this testType);
        2.SDL_STC_NEG_TEST   (STC should deliberately fail for this tesType);
    */

    SDL_STC_Config configVal;
    SDL_STC_Config *pConfig=&configVal;

    /* for R5F core the default configuration */

    pConfig->intervalNum=                              STC_MSS_INTERVAL_NUM;
    pConfig->modeConfig.lpScanMode=                    STC_MSS_LP_SCAN_MODE;
    pConfig->modeConfig.codecSpreadMode=               STC_MSS_CODEC_SPREAD_MODE;
    pConfig->modeConfig.capIdleCycle=                  STC_MSS_CAP_IDLE_CYCLE;
    pConfig->modeConfig.scanEnHighCap_idleCycle=       STC_MSS_SCANEN_HIGH_CAP_IDLE_CYCLE;
    pConfig->maxRunTime=                               STC_MSS_MAX_RUN_TIME;
    pConfig->clkDiv=                                   STC_MSS_CLK_DIV;
    pConfig->romStartAddress=                          STC_ROM_START_ADDRESS;
    pConfig->pRomStartAdd=                             STC_pROM_START_ADDRESS;

    DebugP_log("R5F STC Test Application started.\r\n");
    DebugP_log("If R5F STC test is successfull,R5F Core will go in to Reset.\r\n");
    sdlResult=   SDL_STC_selfTest(SDL_STC_INST_MAINR5F0, SDL_STC_TEST,pConfig);

    if (sdlResult!=SDL_PASS)
    {
        DebugP_log("For R5F Core STC Test Could not completed Successfully.\r\n");
    }
}

/**
 * @brief Performs LBIST on the MSS Core
 * 
 * @return int8_t 
 */
int8_t stc_main()
{
    /* disable IRQ */
    HwiP_disable();

    int32_t timeout= 0xFFFF;
    test_Result=  SDL_STC_getStatus(SDL_STC_INST_MAINR5F0);

        switch (test_Result)
        {
                    case SDL_STC_COMPLETED_SUCCESS:
                    {
                        DebugP_log("R5F Core is Reset.\r\n");
                        DebugP_log("R5F STC is done Successfully & Passed.\r\n");
                        return 0;
                        break;
                    }
                    case SDL_STC_COMPLETED_FAILURE:
                    {
                        DebugP_log("R5F Core is Reset.\r\n");
                        DebugP_log("R5F STC Test is Completed & failing.\r\n");
                        break;
                    }
                    case SDL_STC_NOT_COMPLETED:
                    {
                        DebugP_log("R5F STC Test is Active but Not yet Completed. \r\n");
                        break;
                    }
                    case SDL_STC_NOT_RUN:
                    {
                        STC_test_main();
                        break;
                    }
                    case  INVALID_RESULT:
                    {
                        DebugP_log("Something Invaild Input. \r\n");
                        break;
                    }
                    default :
                                break;
        }
    while(--timeout)
    {
        ;
    }
    return 1;
}