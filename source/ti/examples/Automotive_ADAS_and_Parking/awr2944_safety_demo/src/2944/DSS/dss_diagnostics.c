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
 *  \file     dss_diagnostics.c
 *
 *  \brief    This file contains DSS diagnostic example code.
 *
 *  \details  DSS Diagnostic Safety functions
 **/

/*===========================================================================*/
/*                         Include files                                     */
/*===========================================================================*/
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"

#include <sdl/include/sdl_types.h>
#include <sdl/include/hw_types.h>
#include <sdl/include/awr294x/sdlr_soc_ecc_aggr.h>
#include <sdl/include/awr294x/sdlr_intr_esm_mss.h>
#include <sdl/include/awr294x/sdlr_intr_esm_dss.h>
#include <sdl/include/awr294x/sdlr_dss_ecc_agg.h>

#include <sdl/sdl_ecc.h>
#include <sdl/sdl_exception.h>
#include <sdl/dpl/sdl_dpl.h>
#include <sdl/sdl_hwa.h>
#include <sdl/sdl_stc.h>

#include <kernel/dpl/TimerP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/SemaphoreP.h>
#include <kernel/dpl/HwiP.h>
#include <kernel/dpl/AddrTranslateP.h>

/*===========================================================================*/
/*                         Macros                                            */
/*===========================================================================*/
#define BOOT_INFO_REG2    ((*(volatile uint32_t*)0x0212063CU))
#define DELAY                                       1
#define SDL_APP_NOT_RUN                             (-(int32_t) (2))
#define SDL_APP_FAILED                              (-(int32_t) (1))
#define SDL_APP_PASS                                ( (int32_t) (0))
#define SDL_APP_TEST_NOT_RUN                        (-(int32_t) (2))
#define SDL_APP_TEST_FAILED                         (-(int32_t) (1))
#define SDL_APP_TEST_PASS                           ( (int32_t) (0))

#define SDL_ESM_MAX_DSS_EXAMPLE_AGGR				(2u)
#define SDL_DSS_MAX_MEM_SECTIONS                    (1u)
#define SDL_ECC_SEC                     (1U)
#define SDL_ECC_DED                     (2U)

#define SDL_INTR_GROUP_NUM_HWA_PARITY                          (2U)
#define SDL_INTR_PRIORITY_LVL_LOW_HWA_PARITY                   (0U)
#define SDL_INTR_PRIORITY_LVL_HIGH_HWA_PARITY                  (1U)
#define SDL_ENABLE_ERR_PIN_HWA_PARITY                          (1U)
#define SDL_INTR_GROUP_NUM_DSS_ECC_HWA                          (1U)
#define SDL_INTR_PRIORITY_LVL_LOW_DSS_ECC_HWA                   (0U)
#define SDL_INTR_PRIORITY_LVL_HIGH_DSS_ECC_HWA                   (1U)
#define SDL_ENABLE_ERR_PIN_DSS_ECC_HWA                           (1U)
#define SDL_INTR_GROUP_NUM_DSS_ECC_L3RAM                          (1U)
#define SDL_INTR_PRIORITY_LVL_LOW_DSS_ECC_L3RAM                   (0U)
#define SDL_INTR_PRIORITY_LVL_HIGH_DSS_ECC_L3RAM                  (1U)
#define SDL_ENABLE_ERR_PIN_DSS_ECC_L3RAM                          (1U)
#define SDL_INTR_GROUP_NUM_DSS_ECC_Mailbox                          (1U)
#define SDL_INTR_PRIORITY_LVL_LOW_DSS_ECC_Mailbox                    (0U)
#define SDL_INTR_PRIORITY_LVL_HIGH_DSS_ECC_Mailbox                   (1U)
#define SDL_ENABLE_ERR_PIN_DSS_ECC_Mailbox                           (1U)
#define SDL_DSS_ECC_AGG_ECC_VECTOR_ADDR         (0x060A0008)
#define SDL_DSS_ECC_AGG_ERROR_STATUS1_ADDR      (0x060A0020)

#define SDL_DSS_ECC_AGG_RAM_IDS_TOTAL_ENTRIES   22
#define NUM_HWI_OBJS  256

/*===========================================================================*/
/*                         Internal function declarations                    */
/*===========================================================================*/
static void hwa_testExecute(void);
static int32_t hwaParityDMA0DMEM0_testExecute(void);
static int32_t hwaParityDMA0DMEM1_testExecute(void);
static int32_t hwaParityDMA0DMEM2_testExecute(void);
static int32_t hwaParityDMA0DMEM3_testExecute(void);
static int32_t hwaParityDMA0DMEM4_testExecute(void);
static int32_t hwaParityDMA0DMEM5_testExecute(void);
static int32_t hwaParityDMA0DMEM6_testExecute(void);
static int32_t hwaParityDMA0DMEM7_testExecute(void);
static int32_t hwaParityDMA0WindowRam_testExecute(void);
static int32_t hwaParityDMA1DMEM0_testExecute(void);
static int32_t hwaParityDMA1DMEM1_testExecute(void);
static int32_t hwaParityDMA1DMEM2_testExecute(void);
static int32_t hwaParityDMA1DMEM3_testExecute(void);
static int32_t hwaParityDMA1DMEM4_testExecute(void);
static int32_t hwaParityDMA1DMEM5_testExecute(void);
static int32_t hwaParityDMA1DMEM6_testExecute(void);
static int32_t hwaParityDMA1DMEM7_testExecute(void);
static int32_t hwaParityDMA1WindowRam_testExecute(void);

static int32_t sdlApp_dplInit_hwa(void);
static int32_t ECC_sdlFuncTest_hwa(void);
static int32_t ECC_sdlFuncTest_L3ram(void);
static int32_t sdlApp_dplInit_L3ram(void);
static int32_t ECC_sdlFuncTest_Mailbox(void);
static int32_t sdlApp_dplInit_Mailbox(void);
void sdl_hwa_test_main(void *args);
void ECC_Example_app_hwa(void);
void ECC_Example_app_L3ram(void);
void ECC_Example_app_Mailbox(void);
int32_t ECC_Example_init_hwa (void);
int32_t ECC_Test_run_DSS_HWA_PARAM_1BitInjectTest(void);
int32_t ECC_Test_run_DSS_HWA_PARAM_2BitInjectTest(void);
int32_t ECC_funcTest_hwa(void);
int32_t ECC_Example_init_L3ram (void);
int32_t ECC_Test_run_DSS_L3RAMA_1BitInjectTest(void);
int32_t ECC_Test_run_DSS_L3RAMA_2BitInjectTest(void);
int32_t ECC_funcTest_L3ram(void);
int32_t ECC_Example_init_Mailbox (void);
int32_t ECC_Test_run_DSS_MAILBOX_1BitInjectTest(void);
int32_t ECC_Test_run_DSS_MAILBOX_2BitInjectTest(void);
int32_t ECC_funcTest_Mailbox(void);
int32_t SDL_ESM_applicationCallbackFunction_DSS_ECC_Mailbox (SDL_ESM_Inst esmInstType,int32_t grpChannel,int32_t intSrc,void *arg);
void SDL_ECC_applicationCallbackFunction_DSS_ECC_Mailbox (SDL_ECC_MemType eccMemType,uint32_t errorSrc,uint32_t address,uint32_t ramId,uint64_t bitErrorOffset,uint32_t bitErrorGroup);
int32_t SDL_ESM_applicationCallbackFunction_DSS_ECC_L3RAM(SDL_ESM_Inst esmInstType,int32_t grpChannel,int32_t intSrc,void *arg);
void SDL_ECC_applicationCallbackFunction_DSS_ECC_L3RAM(SDL_ECC_MemType eccMemType,uint32_t errorSrc,uint32_t address,uint32_t ramId,uint64_t bitErrorOffset,uint32_t bitErrorGroup);
int32_t SDL_ESM_applicationCallbackFunction_DSS_ECC_HWA (SDL_ESM_Inst esmInstType,int32_t grpChannel,int32_t intSrc,void *arg);
void SDL_ECC_applicationCallbackFunction_DSS_ECC_HWA (SDL_ECC_MemType eccMemType,uint32_t errorSrc,uint32_t address,uint32_t ramId,uint64_t bitErrorOffset,uint32_t bitErrorGroup);
static int32_t SDL_TEST_findAvailObj(); 
static int32_t SDL_TEST_findObj(HwiP_Object *obj);
static int32_t SDL_TEST_deregisterInterrupt(pSDL_DPL_HwipHandle handle); 
static int32_t SDL_TEST_enableInterrupt(uint32_t intNum);
static pSDL_DPL_HwipHandle SDL_TEST_registerInterrupt(SDL_DPL_HwipParams *pParams);
static int32_t SDL_TEST_disableInterrupt(uint32_t intNum);
static void* SDL_TEST_addrTranslate(uint64_t addr, uint32_t size);
static int32_t SDL_TEST_dplInit(void); 
/* ========================================================================== */
/*                         Structures and Enums                               */
/* ========================================================================== */
/* Define the FSM,SEC and DED application interface */
typedef struct sdlHWAApp_s
{
    int32_t  (*application)(void);   /* The code that runs the application */
    char      *name;                  /* The application name */
    int32_t    status;            /* App Status */
    int64_t    test_time;            /* App Test Time */
} sdlHWAApp_t;

static SDL_DPL_Interface dpl_interface =
{
    .enableInterrupt = (pSDL_DPL_InterruptFunction) SDL_TEST_enableInterrupt,
    .disableInterrupt = (pSDL_DPL_InterruptFunction) SDL_TEST_disableInterrupt,
    .registerInterrupt = (pSDL_DPL_RegisterFunction) SDL_TEST_registerInterrupt,
    .deregisterInterrupt = (pSDL_DPL_DeregisterFunction) SDL_TEST_deregisterInterrupt,
    .delay = (pSDL_DPL_DelayFunction) ClockP_sleep,
    .addrTranslate = (pSDL_DPL_AddrTranslateFunction) SDL_TEST_addrTranslate
};

/*===========================================================================*/
/*                         Global Variables                                  */
/*===========================================================================*/
/* Event BitMap for ECC ESM callback for DSS */
SDL_ESM_NotifyParams hwaTestparamsDSS[2U] =
{
    {
        /* Event BitMap for ECC ESM callback for DSS SEC */
        .groupNumber = SDL_INTR_GROUP_NUM_HWA_PARITY,
        .errorNumber = SDL_DSS_ESMG2_DSS_HWA_GRP2_ERR ,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH_HWA_PARITY,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN_HWA_PARITY,
        .callBackFunction = &SDL_HWA_ESM_CallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for DSS L3 BANKA */
        .groupNumber = SDL_INTR_GROUP_NUM_HWA_PARITY,
        .errorNumber = SDL_DSS_ESMG2_DSS_HWA_GRP2_ERR,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH_HWA_PARITY,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN_HWA_PARITY,
        .callBackFunction = &SDL_HWA_ESM_CallbackFunction,
    },
};

sdlHWAApp_t  sdlhwaAppTestList[] = {
    {hwaParityDMA0DMEM0_testExecute,      "HWA_ParityDMA0DMEM0Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA0DMEM1_testExecute,      "HWA_ParityDMA0DMEM1Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA0DMEM2_testExecute,      "HWA_ParityDMA0DMEM2Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA0DMEM3_testExecute,      "HWA_ParityDMA0DMEM3Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA0DMEM4_testExecute,      "HWA_ParityDMA0DMEM4Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA0DMEM5_testExecute,      "HWA_ParityDMA0DMEM5Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA0DMEM6_testExecute,      "HWA_ParityDMA0DMEM6Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA0DMEM7_testExecute,      "HWA_ParityDMA0DMEM7Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA0WindowRam_testExecute,  "HWA_ParityDMA0WindowRamTest",  SDL_APP_NOT_RUN },
    {hwaParityDMA1DMEM0_testExecute,      "HWA_ParityDMA1DMEM0Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA1DMEM1_testExecute,      "HWA_ParityDMA1DMEM1Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA1DMEM2_testExecute,      "HWA_ParityDMA1DMEM2Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA1DMEM3_testExecute,      "HWA_ParityDMA1DMEM3Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA1DMEM4_testExecute,      "HWA_ParityDMA1DMEM4Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA1DMEM5_testExecute,      "HWA_ParityDMA1DMEM5Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA1DMEM6_testExecute,      "HWA_ParityDMA1DMEM6Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA1DMEM7_testExecute,      "HWA_ParityDMA1DMEM7Test",      SDL_APP_NOT_RUN },
    {hwaParityDMA1WindowRam_testExecute,  "HWA_ParityDMA1WindowRamTest",  SDL_APP_NOT_RUN },
    {SDL_HWA_fsmLockStepExecute,          "HWA_FsmLockStepTest",          SDL_APP_NOT_RUN },
    {NULL,                                "TERMINATING CONDITION",        SDL_APP_NOT_RUN }
};

volatile bool esmError = false;

extern uint32_t testCounter;
volatile bool esmErrorFlag = false;

static SDL_ECC_MemSubType ECC_Test_DSSsubMemTypeList_HWA[SDL_DSS_MAX_MEM_SECTIONS] =
{
     SDL_DSS_ECC_AGG_DSS_HWA_PARAM_RAM_ECC_RAM_ID,
};

static SDL_ECC_InitConfig_t ECC_Test_DSSECCInitConfig_HWA =
{
    .numRams = SDL_DSS_MAX_MEM_SECTIONS,
    /**< Number of Rams ECC is enabled  */
    .pMemSubTypeList = &(ECC_Test_DSSsubMemTypeList_HWA[0]),
    /**< Sub type list  */
};



/* Event BitMap for ECC ESM callback for DSS */
SDL_ESM_NotifyParams ECC_TestparamsDSS_HWA[SDL_ESM_MAX_DSS_EXAMPLE_AGGR] =
{
     {
           /* Event BitMap for ECC ESM callback for DSS Single bit*/
           .groupNumber = SDL_INTR_GROUP_NUM_DSS_ECC_HWA ,
           .errorNumber = SDL_DSS_ESMG1_DSS_ECC_AGG_SERR,
           .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW_DSS_ECC_HWA ,
           .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN_DSS_ECC_HWA ,
           .callBackFunction = &SDL_ESM_applicationCallbackFunction_DSS_ECC_HWA ,
      },
      {
           /* Event BitMap for ECC ESM callback for DSS Double bit*/
           .groupNumber = SDL_INTR_GROUP_NUM_DSS_ECC_HWA ,
           .errorNumber = SDL_DSS_ESMG1_DSS_ECC_AGG_UERR,
           .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH_DSS_ECC_HWA ,
           .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN_DSS_ECC_HWA ,
           .callBackFunction = &SDL_ESM_applicationCallbackFunction_DSS_ECC_HWA ,
      },
	
};

extern uint32_t testCounter;

static SDL_ECC_MemSubType ECC_Test_DSSsubMemTypeList_L3[SDL_DSS_MAX_MEM_SECTIONS] =
{
     SDL_DSS_ECC_AGG_DSS_L3RAMA_ECC_RAM_ID,
};

static SDL_ECC_InitConfig_t ECC_Test_DSSECCInitConfig_L3 =
{
    .numRams = SDL_DSS_MAX_MEM_SECTIONS,
    /**< Number of Rams ECC is enabled  */
    .pMemSubTypeList = &(ECC_Test_DSSsubMemTypeList_L3[0]),
    /**< Sub type list  */
};


/* Event BitMap for ECC ESM callback for DSS */
SDL_ESM_NotifyParams ECC_TestparamsDSS_L3[SDL_ESM_MAX_DSS_EXAMPLE_AGGR] =
{
     {
           /* Event BitMap for ECC ESM callback for DSS Single bit*/
           .groupNumber = SDL_INTR_GROUP_NUM_DSS_ECC_L3RAM,
           .errorNumber = SDL_DSS_ESMG1_DSS_ECC_AGG_SERR,
           .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW_DSS_ECC_L3RAM,
           .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN_DSS_ECC_L3RAM,
           .callBackFunction = &SDL_ESM_applicationCallbackFunction_DSS_ECC_L3RAM,
      },
      {
           /* Event BitMap for ECC ESM callback for DSS Double bit*/
           .groupNumber = SDL_INTR_GROUP_NUM_DSS_ECC_L3RAM,
           .errorNumber = SDL_DSS_ESMG1_DSS_ECC_AGG_UERR,
           .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH_DSS_ECC_L3RAM,
           .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN_DSS_ECC_L3RAM,
           .callBackFunction = &SDL_ESM_applicationCallbackFunction_DSS_ECC_L3RAM,
      },
	
};

extern uint32_t testCounter;

static SDL_ECC_MemSubType ECC_Test_DSSsubMemTypeList_Mbox[SDL_DSS_MAX_MEM_SECTIONS] =
{
     SDL_DSS_ECC_AGG_DSS_MAILBOX_ECC_RAM_ID,
};

static SDL_ECC_InitConfig_t ECC_Test_DSSECCInitConfig_Mbox =
{
    .numRams = SDL_DSS_MAX_MEM_SECTIONS,
    /**< Number of Rams ECC is enabled  */
    .pMemSubTypeList = &(ECC_Test_DSSsubMemTypeList_Mbox[0]),
    /**< Sub type list  */
};

/* Event BitMap for ECC ESM callback for DSS */
SDL_ESM_NotifyParams ECC_TestparamsDSS_Mbox[SDL_ESM_MAX_DSS_EXAMPLE_AGGR] =
{
     {
           /* Event BitMap for ECC ESM callback for DSS Single bit*/
           .groupNumber = SDL_INTR_GROUP_NUM_DSS_ECC_Mailbox ,
           .errorNumber = SDL_DSS_ESMG1_DSS_ECC_AGG_SERR,
           .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW_DSS_ECC_Mailbox ,
           .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN_DSS_ECC_Mailbox ,
           .callBackFunction = &SDL_ESM_applicationCallbackFunction_DSS_ECC_Mailbox ,
      },
      {
           /* Event BitMap for ECC ESM callback for DSS Double bit*/
           .groupNumber = SDL_INTR_GROUP_NUM_DSS_ECC_Mailbox ,
           .errorNumber = SDL_DSS_ESMG1_DSS_ECC_AGG_UERR,
           .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH_DSS_ECC_Mailbox ,
           .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN_DSS_ECC_Mailbox ,
           .callBackFunction = &SDL_ESM_applicationCallbackFunction_DSS_ECC_Mailbox ,
      },
	
};



extern HwiP_Object gHwiObjects[NUM_HWI_OBJS];
extern uint32_t gHwiAvail[NUM_HWI_OBJS];

/*===========================================================================*/
/*                   Local Function definitions                              */
/*===========================================================================*/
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

static void* SDL_TEST_addrTranslate(uint64_t addr, uint32_t size)
{
    uint32_t transAddr = (uint32_t)(-1);

    transAddr = (uint32_t)AddrTranslateP_getLocalAddr(addr);

    return (void *)transAddr;
}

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
/********************************************************************************************************
* Parity Test for HWA DMA 0 DMEM 0
*********************************************************************************************************/
static int32_t hwaParityDMA0DMEM0_testExecute(void)
{
    return (SDL_HWA_memParityExecute(SDL_HWA_DMA0_MEM_ID , SDL_HWA_DMEM0));
}
/********************************************************************************************************
* Parity Test for HWA DMA 0 DMEM 1
*********************************************************************************************************/
static int32_t hwaParityDMA0DMEM1_testExecute(void)
{
    return (SDL_HWA_memParityExecute(SDL_HWA_DMA0_MEM_ID , SDL_HWA_DMEM1));
}
/********************************************************************************************************
* Parity Test for HWA DMA 0 DMEM 2
*********************************************************************************************************/
static int32_t hwaParityDMA0DMEM2_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA0_MEM_ID , SDL_HWA_DMEM2));
}
/********************************************************************************************************
* Parity Test for HWA DMA 0 DMEM 3
*********************************************************************************************************/
static int32_t hwaParityDMA0DMEM3_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA0_MEM_ID , SDL_HWA_DMEM3));
}
/********************************************************************************************************
* Parity Test for HWA DMA 0 DMEM 4
*********************************************************************************************************/
static int32_t hwaParityDMA0DMEM4_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA0_MEM_ID , SDL_HWA_DMEM4));
}
/********************************************************************************************************
* Parity Test for HWA DMA 0 DMEM 5
*********************************************************************************************************/
static int32_t hwaParityDMA0DMEM5_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA0_MEM_ID , SDL_HWA_DMEM5));
}
/********************************************************************************************************
* Parity Test for HWA DMA 0 DMEM 6
*********************************************************************************************************/
static int32_t hwaParityDMA0DMEM6_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA0_MEM_ID , SDL_HWA_DMEM6));
}
/********************************************************************************************************
* Parity Test for HWA DMA 0 DMEM 7
*********************************************************************************************************/
static int32_t hwaParityDMA0DMEM7_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA0_MEM_ID , SDL_HWA_DMEM7));
}
/********************************************************************************************************
* Parity Test for HWA DMA 0 Window RAM
*********************************************************************************************************/
static int32_t hwaParityDMA0WindowRam_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_WINDOW_RAM_MEM_ID , SDL_HWA_WINDOW_RAM));
}
/********************************************************************************************************
* Parity Test for HWA DMA 1 DMEM 0
*********************************************************************************************************/
static int32_t hwaParityDMA1DMEM0_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA1_MEM_ID , SDL_HWA_DMEM0));
}
/********************************************************************************************************
* Parity Test for HWA DMA 1 DMEM 1
*********************************************************************************************************/
static int32_t hwaParityDMA1DMEM1_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA1_MEM_ID , SDL_HWA_DMEM1));
}
/********************************************************************************************************
* Parity Test for HWA DMA 1 DMEM 2
*********************************************************************************************************/
static int32_t hwaParityDMA1DMEM2_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA1_MEM_ID , SDL_HWA_DMEM2));
}
/********************************************************************************************************
* Parity Test for HWA DMA 1 DMEM 3
*********************************************************************************************************/
static int32_t hwaParityDMA1DMEM3_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA1_MEM_ID , SDL_HWA_DMEM3));
}
/********************************************************************************************************
* Parity Test for HWA DMA 1 DMEM 4
*********************************************************************************************************/
static int32_t hwaParityDMA1DMEM4_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA1_MEM_ID , SDL_HWA_DMEM4));
}
/********************************************************************************************************
* Parity Test for HWA DMA 1 DMEM 5
*********************************************************************************************************/
static int32_t hwaParityDMA1DMEM5_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA1_MEM_ID , SDL_HWA_DMEM5));
}
/********************************************************************************************************
* Parity Test for HWA DMA 1 DMEM 6
*********************************************************************************************************/
static int32_t hwaParityDMA1DMEM6_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA1_MEM_ID , SDL_HWA_DMEM6));
}
/********************************************************************************************************
* Parity Test for HWA DMA 1 DMEM 7
*********************************************************************************************************/
static int32_t hwaParityDMA1DMEM7_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_DMA1_MEM_ID , SDL_HWA_DMEM7));
}
/********************************************************************************************************
* Parity Test for HWA DMA 1 Window RAM
*********************************************************************************************************/
static int32_t hwaParityDMA1WindowRam_testExecute(void)
{
    return(SDL_HWA_memParityExecute(SDL_HWA_WINDOW_RAM_MEM_ID , SDL_HWA_WINDOW_RAM));
}

static void hwa_testExecute(void)
{
    /* Declarations of variables */
    int32_t    result = SDL_APP_PASS;
    int32_t    count;
    uint64_t testStartTime;
    uint64_t testEndTime;
    uint64_t diffTime;
    for(count=0U;count<2U;count++)
    {
        result = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &hwaTestparamsDSS[count],NULL,NULL);
        if(result == SDL_APP_FAILED )
        {
            break;
        }
        else
        {
            result= SDL_APP_PASS;
        }
    }
    if(result == SDL_APP_PASS )
    {

        for ( count = 0; sdlhwaAppTestList[count].application != NULL; count++)
        {
            sdlhwaAppTestList[count].status = result;
            /* Get start time of test */
            testStartTime = ClockP_getTimeUsec();
            result = sdlhwaAppTestList[count].application();
            /* Record test end time */
            testEndTime = ClockP_getTimeUsec();
            diffTime = testEndTime-testStartTime;
            sdlhwaAppTestList[count].status = result;
            sdlhwaAppTestList[count].test_time =diffTime;
        }
        for ( count = 0; sdlhwaAppTestList[count].application != NULL; count++)
        {
            if (sdlhwaAppTestList[count].status != SDL_APP_PASS)
            {
                BOOT_INFO_REG2 |=0x1;
                result = SDL_APP_FAILED;
                break;
            }
            else
            {
                ;
            }
        }

        if (result == SDL_APP_PASS)
        {
          ;
        }
        else
        {
          BOOT_INFO_REG2 |=0x1;
        }
    }
    else
    {
      BOOT_INFO_REG2 |=0x1;
    }
}

/*********************************************************************
 * @fn      ECC_sdlFuncTest
 *
 * @brief   Execute ECC sdl function test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t ECC_sdlFuncTest_hwa(void)
{
    int32_t result;
    int32_t retVal = 0;
    uint32_t maxTimeOutMilliSeconds = 1000000000;
    uint32_t timeOutCnt = 0;

    if (retVal == 0)
    {
        result = ECC_Test_run_DSS_HWA_PARAM_2BitInjectTest();
        if (result == SDL_PASS)
        {
          
            do
            {
                timeOutCnt += 1;
                if (timeOutCnt > maxTimeOutMilliSeconds)
                {
                    result = SDL_EFAIL;
                    break;
                }
            } while (esmError == false);
        }
        if(result == SDL_PASS){
          
            esmError = false;
        }

        if (result != SDL_PASS) {
            BOOT_INFO_REG2 |=0x2;
            retVal = -1;
            /* UC-1 Low priority R5F interrupt */
        }
    }
    if (retVal == 0) {
        result = ECC_Test_run_DSS_HWA_PARAM_1BitInjectTest();
        if (result == SDL_PASS)
        {
          
            do
            {
                timeOutCnt += 10;
                if (timeOutCnt > maxTimeOutMilliSeconds)
                {
                    result = SDL_EFAIL;
                    break;
                }
            } while (esmError == false);
        }
        if(result == SDL_PASS){
          
            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            BOOT_INFO_REG2 |=0x2;
            /* UC-2 High priority R5F interrupt */
        }
    }

    return retVal;
}

static int32_t sdlApp_dplInit_hwa(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {
       BOOT_INFO_REG2 |=0x2;
    }

    return ret;
}

/*********************************************************************
 * @fn      ECC_sdlFuncTest
 *
 * @brief   Execute ECC sdl function test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t ECC_sdlFuncTest_L3ram(void)
{
    int32_t result;
    int32_t retVal = 0;
    uint32_t maxTimeOutMilliSeconds = 1000000000;
    uint32_t timeOutCnt = 0;

    if (retVal == 0)
    {
		result = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &ECC_TestparamsDSS_L3[0],NULL,NULL);
        if (result != SDL_PASS) {
           /* print error and quit */
            BOOT_INFO_REG2 |=0x4;
        }
        else
        {
          ;
        }
        result = ECC_Test_run_DSS_L3RAMA_1BitInjectTest();
        if (result == SDL_PASS)
        {
          
            do
            {
                timeOutCnt += 1;
                if (timeOutCnt > maxTimeOutMilliSeconds)
                {
                    result = SDL_EFAIL;
                    break;
                }
            } while (esmError == false);
        }
        if(result == SDL_PASS){
         
            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            BOOT_INFO_REG2 |=0x4;
            /* UC-1 Low priority R5F interrupt */
        }
    }
    if (retVal == 0) {
		result = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &ECC_TestparamsDSS_L3[1],NULL,NULL);
        if (result != SDL_PASS) {
           /* print error and quit */
          
            BOOT_INFO_REG2 |=0x4;

        } 
        else
        {
          
        }
        result = ECC_Test_run_DSS_L3RAMA_2BitInjectTest();
        if (result == SDL_PASS)
        {
           
            do
            {
                timeOutCnt += 10;
                if (timeOutCnt > maxTimeOutMilliSeconds)
                {
                    result = SDL_EFAIL;
                    break;
                }
            } while (esmError == false);
        }
        if(result == SDL_PASS){
          
            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
           BOOT_INFO_REG2 |=0x4;
            /* UC-2 High priority R5F interrupt */
        }
    }

    return retVal;
}

static int32_t sdlApp_dplInit_L3ram(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {
      ;
    }

    return ret;
}

/*********************************************************************
 * @fn      ECC_sdlFuncTest
 *
 * @brief   Execute ECC sdl function test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t ECC_sdlFuncTest_Mailbox(void)
{
    int32_t result;
    int32_t retVal = 0;
    uint32_t maxTimeOutMilliSeconds = 1000000000;
    uint32_t timeOutCnt = 0;

   

    if (retVal == 0)
    {
        result = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &ECC_TestparamsDSS_Mbox[0],NULL,NULL);
        if (result != SDL_PASS) {
           /* print error and quit */
           BOOT_INFO_REG2 |=0x8;
          
        }
        else
        {
          
        }
        result = ECC_Test_run_DSS_MAILBOX_1BitInjectTest();
        if (result == SDL_PASS)
        {
          
            do
            {
                timeOutCnt += 1;
                if (timeOutCnt > maxTimeOutMilliSeconds)
                {
                    result = SDL_EFAIL;
                    break;
                }
            } while (esmError == false);
        }
        if(result == SDL_PASS){
         
            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            BOOT_INFO_REG2 |=0x8;
            /* UC-1 Low priority R5F interrupt */
        }
    }
    if (retVal == 0) {
        result = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &ECC_TestparamsDSS_Mbox[1],NULL,NULL);
        if (result != SDL_PASS) {
           /* print error and quit */
           BOOT_INFO_REG2 |=0x8;
        } 
        else
        {
           
        }
        result = ECC_Test_run_DSS_MAILBOX_2BitInjectTest();
        if (result == SDL_PASS)
        {
           
            do
            {
                timeOutCnt += 10;
                if (timeOutCnt > maxTimeOutMilliSeconds)
                {
                    result = SDL_EFAIL;
                    break;
                }
            } while (esmError == false);
        }
        if(result == SDL_PASS){
            
            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            BOOT_INFO_REG2 |=0x8;
          
            /* UC-2 High priority R5F interrupt */
        }
    }

    return retVal;
}

static int32_t sdlApp_dplInit_Mailbox(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {
       BOOT_INFO_REG2 |=0x8;
    }

    return ret;
}



/*===========================================================================*/
/*                         Function definitions                              */
/*===========================================================================*/

void sdl_hwa_test_main(void *args)
{
    /* Declarations of variables */
    int32_t    result = SDL_APP_PASS;
    Drivers_open();
    /* Init Dpl */
    result = SDL_TEST_dplInit();
    
    if (result != SDL_PASS)
    {
     BOOT_INFO_REG2 |=0x1;
    }
    hwa_testExecute();
    Drivers_close();
}

void ECC_Example_app_hwa(void)
{
    int32_t    testResult;
    Drivers_open();
	testResult = ECC_funcTest_hwa();

	if (testResult == SDL_PASS)
    {
        ;
    }
    else
    {
      ;
    }

    /* Close drivers to close the UART driver for console */
    Board_driversClose();
    Drivers_close();
}

void ECC_Example_app_L3ram(void)
{
    int32_t    testResult;
    uint8_t i;
    Drivers_open();


    /* Clear all status registers.*/
    for(i=0;i<=SDL_DSS_ECC_AGG_RAM_IDS_TOTAL_ENTRIES;i++)
    {
        /* Write the RAM ID in to Vector register*/
        SDL_REG32_FINS(SDL_DSS_ECC_AGG_ECC_VECTOR_ADDR, DSS_ECC_AGG_ECC_VECTOR_ECC_VECTOR, i);
        /* Clear pending interrupts.*/
        SDL_REG32_WR(SDL_DSS_ECC_AGG_ERROR_STATUS1_ADDR, 0xF0F);
        ClockP_usleep(100);
    }

	testResult = ECC_funcTest_L3ram();

	if (testResult == SDL_PASS)
    {
        ;
    }
    else
    {
        ;
    }
	/* Close drivers to close the UART driver for console */
    Board_driversClose();
    Drivers_close();
}

void ECC_Example_app_Mailbox(void)
{
    int32_t    testResult;
    Drivers_open();
 
	testResult = ECC_funcTest_Mailbox();

	if (testResult == SDL_PASS)
    {
    
    }
    else
    {
        
    }
	/* Close drivers to close the UART driver for console */
    Board_driversClose();
    Drivers_close();
}

/* ========================================================================== */
/*                         HWA ECC Specific Function Definitions              */
/* ========================================================================== */
/*********************************************************************
* @fn      ECC_Example_init_hwa
*
* @param   None
*
* @return  0 : Success; < 0 for failures
**********************************************************************/
int32_t ECC_Example_init_hwa (void)
{
    int32_t retValue=0;
    SDL_ErrType_t result;
	int counter=0;

    for(counter=0;counter<2;counter++)
    {
        result = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &ECC_TestparamsDSS_HWA[counter],NULL,NULL);
        if (result != SDL_PASS) {
           BOOT_INFO_REG2 |=0x2;
        }
    }
    if (result == SDL_PASS)
    {
        ;
    }
	
    /*Clear the global variable before ECC error injecting , in case ESM callback occurred due to any other operation*/
    esmErrorFlag = false;
	
    if (retValue == 0) {
         /* Initialize ECC Memory */
         result = SDL_ECC_initMemory(SDL_DSS_ECC_AGG, SDL_DSS_ECC_AGG_DSS_HWA_PARAM_RAM_ECC_RAM_ID);
         if (result != SDL_PASS) {
            BOOT_INFO_REG2 |=0x2;
             retValue = -1;
         } else {
                ;
         }
    }

    if (retValue == 0) {
        /* Initialize ECC */
        result = SDL_ECC_init(SDL_DSS_ECC_AGG, &ECC_Test_DSSECCInitConfig_HWA);
        if (result != SDL_PASS) {
            BOOT_INFO_REG2 |=0x2;

            retValue = -1;
        } else {
            ;
        }
    }
    return retValue;
}

/*********************************************************************
 * @fn      ECC_Test_run_DSS_HWA_PARAM_1BitInjectTest
 *
 * @brief   Execute ECC DSS_HWA_PARAM 1 bit inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_DSS_HWA_PARAM_1BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;
    uint32_t ecc_ctrl = 0, ecc_sts = 0 ;
		
    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;
	
	SDL_dss_ecc_aggRegs *pEccAggrRegs = ((SDL_dss_ecc_aggRegs *)((uintptr_t)0x060A0000u));

 
	
	ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	ecc_sts = SDL_REG32_RD(0x060A0040);
	
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(0x06060000u);

    /* Run one shot test for DSS_HWA_PARAM 1 bit error */
    injectErrorConfig.flipBitMask = 0x10;
    result = SDL_ECC_injectError(SDL_DSS_ECC_AGG,
                                 SDL_DSS_ECC_AGG_DSS_HWA_PARAM_RAM_ECC_RAM_ID,
                                 SDL_INJECT_ECC_ERROR_FORCING_1BIT_N_ROW_REPEAT,
                                 &injectErrorConfig);

	ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	/* Access the memory where injection is expected */
    testLocationValue = injectErrorConfig.pErrMem[0];
    ecc_sts = SDL_REG32_RD(0x060A0040);
	
	
    if (result != SDL_PASS ) {
   
        retVal = -1;
    } else {
            ;
    }


    return retVal;
}/* End of ECC_Test_run_DSS_HWA_PARAM_1BitInjectTest() */

/*********************************************************************
 * @fn      ECC_Test_run_DSS_HWA_PARAM_2BitInjectTest
 *
 * @brief   Execute ECC DSS_HWA_PARAM 2 bit Inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_DSS_HWA_PARAM_2BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;
    uint32_t ecc_ctrl = 0, ecc_sts = 0;

    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;
	
	SDL_dss_ecc_aggRegs *pEccAggrRegs = ((SDL_dss_ecc_aggRegs *)((uintptr_t)0x060A0000u));
    /* Run one shot test for DSS_HWA_PARAM 2 bit error */
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(0x06060000u);
	
	ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	ecc_sts = SDL_REG32_RD(0x060A0140);
    injectErrorConfig.flipBitMask = 0x101;
    result = SDL_ECC_injectError(SDL_DSS_ECC_AGG,
                                 SDL_DSS_ECC_AGG_DSS_HWA_PARAM_RAM_ECC_RAM_ID,
                                 SDL_INJECT_ECC_ERROR_FORCING_2BIT_N_ROW_REPEAT,
                                 &injectErrorConfig);

    ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	/* Access the memory where injection is expected */
    testLocationValue = injectErrorConfig.pErrMem[0];
    ecc_sts = SDL_REG32_RD(0x060A0140);

    if (result != SDL_PASS ) {
        BOOT_INFO_REG2 |=0x2;
       retVal = -1;
    } else {
		;
    }

    return retVal;
}/* End of ECC_Test_run_DSS_HWA_PARAM_2BitInjectTest() */


/* ECC Function module test */
int32_t ECC_funcTest_hwa(void)
{
    int32_t testResult;
    sdlApp_dplInit_hwa();
    testResult = ECC_Example_init_hwa();

    if (testResult != 0)
    {
        BOOT_INFO_REG2 |=0x2;
        return SDL_EFAIL;
    }

    testResult = ECC_sdlFuncTest_hwa();
	

    return (testResult);
}

/* ========================================================================== */
/*                         L3Ram ECC Specific Function Definitions            */
/* ========================================================================== */

/*********************************************************************
* @fn      ECC_Example_init_L3ram
*
* @param   None
*
* @return  0 : Success; < 0 for failures
**********************************************************************/
int32_t ECC_Example_init_L3ram (void)
{
    int32_t retValue=0;
    SDL_ErrType_t result;
    if (retValue == 0) {
         /* Initialize ECC Memory */
         result = SDL_ECC_initMemory(SDL_DSS_ECC_AGG, SDL_DSS_ECC_AGG_DSS_L3RAMA_ECC_RAM_ID);
         if (result != SDL_PASS) {
             retValue = -1;
         } else {
            ;
         }
    }
    if (retValue == 0) {
        /* Initialize ECC */
        result = SDL_ECC_init(SDL_DSS_ECC_AGG, &ECC_Test_DSSECCInitConfig_L3);
        if (result != SDL_PASS) {
            retValue = -1;
        } else {
            ;
        }
    }
    return retValue;
}

/*********************************************************************
 * @fn      ECC_Test_run_DSS_L3RAMA_1BitInjectTest
 *
 * @brief   Execute ECC DSS_L3RAMA 1 bit inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_DSS_L3RAMA_1BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;
    uint32_t ecc_ctrl = 0, ecc_sts = 0 ;
		
    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;
	
	SDL_dss_ecc_aggRegs *pEccAggrRegs = ((SDL_dss_ecc_aggRegs *)((uintptr_t)0x060A0000u));

  

	
	ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	ecc_sts = SDL_REG32_RD(0x060A0040);
				   
	/* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(0x88000000u);
	
    /* Run one shot test for DSS L3RAMA 1 bit error */
    injectErrorConfig.flipBitMask = 0x10;
    result = SDL_ECC_injectError(SDL_DSS_ECC_AGG,
                                 SDL_DSS_ECC_AGG_DSS_L3RAMA_ECC_RAM_ID,
                                 SDL_INJECT_ECC_ERROR_FORCING_1BIT_N_ROW_REPEAT,
                                 &injectErrorConfig);

    ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
    testLocationValue = injectErrorConfig.pErrMem[0];
    ecc_sts = SDL_REG32_RD(0x060A0040);
            
					   
	if (result != SDL_PASS ) {
        BOOT_INFO_REG2 |=0x4;
        retVal = -1;
    } else {

        ;
    }


    return retVal;
}/* End of ECC_Test_run_DSS_L3RAMA_1BitInjectTest() */

/*********************************************************************
 * @fn      ECC_Test_run_DSS_L3RAMA_2BitInjectTest
 *
 * @brief   Execute ECC DSS_L3RAMA 2 bit Inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_DSS_L3RAMA_2BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;
    uint32_t ecc_ctrl = 0, ecc_sts = 0;

    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;
	
	SDL_dss_ecc_aggRegs *pEccAggrRegs = ((SDL_dss_ecc_aggRegs *)((uintptr_t)0x060A0000u));

    /* Run one shot test for DSS L3RAMA 2 bit error */
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(0x88000000u);
	
	ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	ecc_sts = SDL_REG32_RD(0x060A0140);

    injectErrorConfig.flipBitMask = 0x101;
    result = SDL_ECC_injectError(SDL_DSS_ECC_AGG,
                                 SDL_DSS_ECC_AGG_DSS_L3RAMA_ECC_RAM_ID,
                                 SDL_INJECT_ECC_ERROR_FORCING_2BIT_N_ROW_REPEAT,
                                 &injectErrorConfig);

    ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	/* Access the memory where injection is expected */
    testLocationValue = injectErrorConfig.pErrMem[0];
    ecc_sts = SDL_REG32_RD(0x060A0140);

    if (result != SDL_PASS ) {
    
       BOOT_INFO_REG2 |=0x4; 
       retVal = -1;
    } else {
        
    }

    return retVal;
}/* End of ECC_Test_run_DSS_L3RAMA_2BitInjectTest() */


/* ECC Function module test */
int32_t ECC_funcTest_L3ram(void)
{
    int32_t testResult;
    sdlApp_dplInit_L3ram();
    testResult = ECC_Example_init_L3ram();

    if (testResult != 0)
    {
        BOOT_INFO_REG2 |=0x4;
        return SDL_EFAIL;
    }

    testResult = ECC_sdlFuncTest_L3ram();


    return (testResult);
}


/* ========================================================================== */
/*                         Mbox ECC Specific Function Definitions             */
/* ========================================================================== */

/*********************************************************************
* @fn      ECC_Example_init_Mailbox
*
* @param   None
*
* @return  0 : Success; < 0 for failures
**********************************************************************/
int32_t ECC_Example_init_Mailbox (void)
{
    int32_t retValue=0;
    SDL_ErrType_t result;
    if (retValue == 0) {
         /* Initialize ECC Memory */
         result = SDL_ECC_initMemory(SDL_DSS_ECC_AGG, SDL_DSS_ECC_AGG_DSS_MAILBOX_ECC_RAM_ID);
         if (result != SDL_PASS) {
             /* print error and quit */
            BOOT_INFO_REG2 |=0x8;

             retValue = -1;
         } else {
        
         }
    }
    if (retValue == 0) {
        /* Initialize ECC */
        result = SDL_ECC_init(SDL_DSS_ECC_AGG, &ECC_Test_DSSECCInitConfig_Mbox);
        if (result != SDL_PASS) {
            /* print error and quit */
            BOOT_INFO_REG2 |=0x8;

            retValue = -1;
        } else {
     
        }
    }
    return retValue;
}

/*********************************************************************
 * @fn      ECC_Test_run_DSS_MAILBOX_1BitInjectTest
 *
 * @brief   Execute ECC DSS_MAILBOX 1 bit inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_DSS_MAILBOX_1BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;
    uint32_t ecc_ctrl = 0, ecc_sts = 0 ;
		
    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;
	
	SDL_dss_ecc_aggRegs *pEccAggrRegs = ((SDL_dss_ecc_aggRegs *)((uintptr_t)0x060A0000u));

  

    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(0x83100000u);
	
	ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	ecc_sts = SDL_REG32_RD(0x060A0040);
	
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(0x83100000u);

    /* Run one shot test for DSS MAILBOX 1 bit error */
    injectErrorConfig.flipBitMask = 0x10;
    result = SDL_ECC_injectError(SDL_DSS_ECC_AGG,
                                 SDL_DSS_ECC_AGG_DSS_MAILBOX_ECC_RAM_ID,
                                 SDL_INJECT_ECC_ERROR_FORCING_1BIT_N_ROW_REPEAT,
                                 &injectErrorConfig);
								 
	ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
    testLocationValue = injectErrorConfig.pErrMem[0];
    ecc_sts = SDL_REG32_RD(0x060A0040);
					   
    if (result != SDL_PASS ) {
        BOOT_INFO_REG2 |=0x8;
        retVal = -1;
    } else {
        
    }


    return retVal;
}/* End of ECC_Test_run_DSS_MAILBOX_1BitInjectTest() */

/*********************************************************************
 * @fn      ECC_Test_run_DSS_MAILBOX_2BitInjectTest
 *
 * @brief   Execute ECC DSS_MAILBOX 2 bit Inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_DSS_MAILBOX_2BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;
    uint32_t ecc_ctrl = 0, ecc_sts = 0;

    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;
	
	SDL_dss_ecc_aggRegs *pEccAggrRegs = ((SDL_dss_ecc_aggRegs *)((uintptr_t)0x060A0000u));

    /* Run one shot test for DSS MAILBOX 2 bit error */
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(0x83100000u);
	
	ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	ecc_sts = SDL_REG32_RD(0x060A0140);

    injectErrorConfig.flipBitMask = 0x101;
    result = SDL_ECC_injectError(SDL_DSS_ECC_AGG,
                                 SDL_DSS_ECC_AGG_DSS_MAILBOX_ECC_RAM_ID,
                                 SDL_INJECT_ECC_ERROR_FORCING_2BIT_N_ROW_REPEAT,
                                 &injectErrorConfig);
								 
	ecc_ctrl = SDL_REG32_RD(&pEccAggrRegs->CONTROL);
	/* Access the memory where injection is expected */
    testLocationValue = injectErrorConfig.pErrMem[0];
    ecc_sts = SDL_REG32_RD(0x060A0140);

    if (result != SDL_PASS ) {
      BOOT_INFO_REG2 |=0x8;
       retVal = -1;
    } else {

    }

    return retVal;
}/* End of ECC_Test_run_DSS_MAILBOX_2BitInjectTest() */


/* ECC Function module test */
int32_t ECC_funcTest_Mailbox(void)
{
    int32_t testResult;
    sdlApp_dplInit_Mailbox();
    testResult = ECC_Example_init_Mailbox();

    if (testResult != 0)
    {
        BOOT_INFO_REG2 |=0x8;
        return SDL_EFAIL;
    }

    testResult = ECC_sdlFuncTest_Mailbox();


    return (testResult);
}


/********************************************************************************************
 * 
 * Callback Functions definitions
 * 
**********************************************************************************************/
int32_t SDL_ESM_applicationCallbackFunction_DSS_ECC_Mailbox (SDL_ESM_Inst esmInstType,
										   int32_t grpChannel,
										   int32_t intSrc,
										   void *arg)
{

    SDL_ECC_MemType eccmemtype;
    SDL_Ecc_AggrIntrSrc eccIntrSrc;
    SDL_ECC_ErrorInfo_t eccErrorInfo;
    int32_t retVal;
	
    retVal = SDL_ECC_getESMErrorInfo(esmInstType, intSrc, &eccmemtype, &eccIntrSrc);

    /* Any additional customer specific actions can be added here */
    retVal = SDL_ECC_getErrorInfo(eccmemtype, eccIntrSrc, &eccErrorInfo);

    
    if (eccErrorInfo.injectBitErrCnt != 0)
    {
        SDL_ECC_clearNIntrPending(eccmemtype, eccErrorInfo.memSubType, eccIntrSrc, SDL_ECC_AGGR_ERROR_SUBTYPE_INJECT, eccErrorInfo.injectBitErrCnt);
    }
    else
    {
        SDL_ECC_clearNIntrPending(eccmemtype, eccErrorInfo.memSubType, eccIntrSrc, SDL_ECC_AGGR_ERROR_SUBTYPE_NORMAL, eccErrorInfo.bitErrCnt);
    }

    retVal = SDL_ECC_ackIntr(eccmemtype, eccIntrSrc);

    esmError = true;

    return retVal;
}

/* SDL_ECC_applicationCallbackFunction is expected to be defined by the application. It is
 * required by the SDL ECC module. It is called by the SDL ECC module to notify the
 * application of certain ECC errors that are reported as Exception events.
 * Note, however, that it is not executed in this example */
void SDL_ECC_applicationCallbackFunction_DSS_ECC_Mailbox (SDL_ECC_MemType eccMemType,
                                         uint32_t errorSrc,
                                         uint32_t address,
                                         uint32_t ramId,
                                         uint64_t bitErrorOffset,
                                         uint32_t bitErrorGroup){


    /* Any additional customer specific actions can be added here */
}

int32_t SDL_ESM_applicationCallbackFunction_DSS_ECC_L3RAM(SDL_ESM_Inst esmInstType,
										   int32_t grpChannel,
										   int32_t intSrc,
										   void *arg)
{

    SDL_ECC_MemType eccmemtype;
    SDL_Ecc_AggrIntrSrc eccIntrSrc;
    SDL_ECC_ErrorInfo_t eccErrorInfo;
    int32_t retVal;
    
    retVal = SDL_ECC_getESMErrorInfo(esmInstType, intSrc, &eccmemtype, &eccIntrSrc);

    /* Any additional customer specific actions can be added here */
    retVal = SDL_ECC_getErrorInfo(eccmemtype, eccIntrSrc, &eccErrorInfo);

    
    if (eccErrorInfo.injectBitErrCnt != 0)
    {
        SDL_ECC_clearNIntrPending(eccmemtype, eccErrorInfo.memSubType, eccIntrSrc, SDL_ECC_AGGR_ERROR_SUBTYPE_INJECT, eccErrorInfo.injectBitErrCnt);
    }
    else
    {
        SDL_ECC_clearNIntrPending(eccmemtype, eccErrorInfo.memSubType, eccIntrSrc, SDL_ECC_AGGR_ERROR_SUBTYPE_NORMAL, eccErrorInfo.bitErrCnt);
    }

    retVal = SDL_ECC_ackIntr(eccmemtype, eccIntrSrc);

    esmError = true;

    return retVal;
}
/* SDL_ECC_applicationCallbackFunction is expected to be defined by the application. It is
 * required by the SDL ECC module. It is called by the SDL ECC module to notify the
 * application of certain ECC errors that are reported as Exception events.
 * Note, however, that it is not executed in this example */
void SDL_ECC_applicationCallbackFunction_DSS_ECC_L3RAM(SDL_ECC_MemType eccMemType,
                                         uint32_t errorSrc,
                                         uint32_t address,
                                         uint32_t ramId,
                                         uint64_t bitErrorOffset,
                                         uint32_t bitErrorGroup){

    /* Any additional customer specific actions can be added here */
}

int32_t SDL_ESM_applicationCallbackFunction_DSS_ECC_HWA (SDL_ESM_Inst esmInstType,
										   int32_t grpChannel,
										   int32_t intSrc,
										   void *arg)
{

    SDL_ECC_MemType eccmemtype;
    SDL_Ecc_AggrIntrSrc eccIntrSrc;
    SDL_ECC_ErrorInfo_t eccErrorInfo;
    int32_t retVal;
   
    retVal = SDL_ECC_getESMErrorInfo(esmInstType, intSrc, &eccmemtype, &eccIntrSrc);

    /* Any additional customer specific actions can be added here */
    retVal = SDL_ECC_getErrorInfo(eccmemtype, eccIntrSrc, &eccErrorInfo);

    
    if (eccErrorInfo.injectBitErrCnt != 0)
    {
        SDL_ECC_clearNIntrPending(eccmemtype, eccErrorInfo.memSubType, eccIntrSrc, SDL_ECC_AGGR_ERROR_SUBTYPE_INJECT, eccErrorInfo.injectBitErrCnt);
    }
    else
    {
        SDL_ECC_clearNIntrPending(eccmemtype, eccErrorInfo.memSubType, eccIntrSrc, SDL_ECC_AGGR_ERROR_SUBTYPE_NORMAL, eccErrorInfo.bitErrCnt);
    }

    retVal = SDL_ECC_ackIntr(eccmemtype, eccIntrSrc);

    esmError = true;

    return retVal;
}

/* SDL_ECC_applicationCallbackFunction is expected to be defined by the application. It is
 * required by the SDL ECC module. It is called by the SDL ECC module to notify the
 * application of certain ECC errors that are reported as Exception events.
 * Note, however, that it is not executed in this example */
void SDL_ECC_applicationCallbackFunction_DSS_ECC_HWA (SDL_ECC_MemType eccMemType,
                                         uint32_t errorSrc,
                                         uint32_t address,
                                         uint32_t ramId,
                                         uint64_t bitErrorOffset,
                                         uint32_t bitErrorGroup){


    /* Any additional customer specific actions can be added here */
}
