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
 *  \file       ecc_main.c
 *
 * \brief       This file demonstrates using the Error Correcting Code Module (ECC),
 *              utilizing the ECC and ESM Software Diagnostic Reference (SDL) functions.
 *
 *  \details    ESM Safety Example module tests
 **/

/* ========================================================================== */
/*                             Include Files                                  */
/* ========================================================================== */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"

#include <sdl/sdl_ecc.h>
#include <sdl/sdl_exception.h>
#include <sdl/dpl/sdl_dpl.h>
#include <sdl/include/sdl_types.h>
#include <sdl/include/hw_types.h>
#include <sdl/include/awr294x/sdlr_soc_ecc_aggr.h>
#include <sdl/include/awr294x/sdlr_intr_esm_mss.h>
#include <sdl/r5/v0/sdl_interrupt.h>
#include <sdl/r5/v0/sdl_r5_utils.h>
#include <sdl/ecc/sdl_ecc_utils.h>
#include <sdl/include/awr294x/soc_config.h>


#include <kernel/dpl/TimerP.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/SemaphoreP.h>
#include <kernel/dpl/HwiP.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <kernel/nortos/dpl/r5/HwiP_armv7r_vim.h>


/* ========================================================================== */
/*                                Macros                                      */
/* ========================================================================== */
#define BOOT_INFO_REG2              (*(volatile uint32_t*)0x0212063CU)
#define DSP_STC_PBIST_CTRL          (*(volatile uint32_t*)0x06000074U)
#define DSP_STC_PBIST_START         (*(volatile uint32_t*)0x06000084U)
#define SDL_APP_TEST_NOT_RUN        (-(int32_t) (2))
#define SDL_APP_TEST_FAILED         (-(int32_t) (1))
#define SDL_APP_TEST_PASS           ( (int32_t) (0))

/**
 * \brief   List of Exceptions in R5. These exceptions are interrupts from
 *          0 to 6 in Vector table
 *
 **/

/** \brief Exception for RESET*/
#define EXCEPTION_R5_RESET                                  (0U)
/** \brief Exception for Undefined Instruction */
#define EXCEPTION_R5_UNDEF_INSTR                            (1U)
/** \brief Exception for Software interrupt */
#define EXCEPTION_R5_SW_INTR                                (2U)
/** \brief Exception for Abort (prefetch) */
#define EXCEPTION_R5_ABORT_PREFETCH                         (3U)
/** \brief Exception for Abort (data) */
#define EXCEPTION_R5_ABORT_DATA                             (4U)
/** \brief Exception for IRQ */
#define EXCEPTION_R5_IRQ                                    (5U)
/** \brief Exception for FIQ */
#define EXCEPTION_R5_FIQ                                    (6U)

/* delay for 1us*/
#define DELAY 1

/* This macro shows how many ESM events are configured*/
#define SDL_ESM_MAX_EXAMPLE                (6u)
#define SDL_INTR_GROUP_NUM_2               (2U)
#define SDL_INTR_PRIORITY_LVL_LOW          (0U)
#define SDL_INTR_PRIORITY_LVL_HIGH         (1U)
#define SDL_ENABLE_ERR_PIN                 (1U)
/**
*	\brief  Developer can enable or disable below macros for the testing off
*           TCM different banks
**/
#define SDL_ATCM0_MASK							(0x7U)
#define SDL_ATCM1_MASK							(0x70U)
#define SDL_B0TCM0_MASK							(0x700U)
#define	SDL_B0TCM1_MASK							(0x7000U)
#define SDL_B1TCM0_MASK							(0x70000U)
#define	SDL_B1TCM1_MASK							(0x700000U)

/* This macro shows how many ESM events are configured*/
#define SDL_MCANA_MAX_MEM_SECTIONS                  (1u)
#define SDL_ESM_MAX_MCANA_EXAMPLE_AGGR              (2u)
#define SDL_INTR_GROUP_NUM_1                        (1U)
#define SDL_INTR_GROUP_NUM_3                        (3U)

#define SDL_EXAMPLE_ECC_RAM_ADDR_MCAN                    (0x02040000u) /* MCANA RAM address */
#define SDL_EXAMPLE_ECC_AGGR_MCAN                        SDL_MSS_MCANA_ECC
#define SDL_EXAMPLE_ECC_RAM_ID_MCAN                      SDL_MSS_MCANA_ECC_MSS_MCANA_ECC_RAM_ID
#define SDL_ECC_AGGR_SEC_ENABLE_SET_REG0_ADDR       (0x02F7F880u)

/* This macro shows how many ESM events are configured*/
#define SDL_ESM_MAX_MSS_EXAMPLE_AGGR                (1u)
#define SDL_MSS_CTRL_ESM_GATING4_ADDR               (0x02120118u)
#define SDL_R5FSS0_CORE0_MAX_MEM_SECTIONS           (1u)
#define SDL_EXAMPLE_ECC_RAM_ADDR_ATCM                    (0x00000510u) /* R5F ATCM0 RAM address */
#define SDL_EXAMPLE_ECC_AGGR_ATCM                        SDL_R5FSS0_CORE0_ECC_AGGR
#define SDL_EXAMPLE_ECC_RAM_ID_ATCM                      SDL_R5FSS0_CORE0_ECC_AGGR_PULSAR_SL_ATCM0_BANK0_RAM_ID

/**
*	\brief  Developer can enable or disable below macros for the testing off
*           BTCM different banks
*           Only one macro should be enabled at one time
**/
#define SDL_B0TCM0_BANK0							(0U)
#define	SDL_B0TCM0_BANK1							(1U)
#define	SDL_B1TCM0_BANK0							(0U)
#define	SDL_B1TCM0_BANK1							(0U)
#define SDL_ESM_MAX_MSS_EXAMPLE_AGGR_BTCM           (2U)

#if SDL_B0TCM0_BANK0
#define SDL_EXAMPLE_ECC_RAM_ADDR_BTCM                    (0x00080000u) /* R5F BTCM RAM address */
#define SDL_EXAMPLE_ECC_AGGR_BTCM                        SDL_R5FSS0_CORE0_ECC_AGGR
#define SDL_EXAMPLE_ECC_RAM_ID_BTCM                      SDL_R5FSS0_CORE0_ECC_AGGR_PULSAR_SL_B0TCM0_BANK0_RAM_ID
#endif

#if SDL_B0TCM0_BANK1
#define SDL_EXAMPLE_ECC_RAM_ADDR_BTCM                    (0x00080004u) /* R5F BTCM RAM address */
#define SDL_EXAMPLE_ECC_AGGR_BTCM                        SDL_R5FSS0_CORE0_ECC_AGGR
#define SDL_EXAMPLE_ECC_RAM_ID_BTCM                      SDL_R5FSS0_CORE0_ECC_AGGR_PULSAR_SL_B0TCM0_BANK1_RAM_ID
#endif

#if SDL_B1TCM0_BANK0
#define SDL_EXAMPLE_ECC_RAM_ADDR_BTCM                    (0x00080008u) /* R5F BTCM RAM address */
#define SDL_EXAMPLE_ECC_AGGR_BTCM                        SDL_R5FSS0_CORE0_ECC_AGGR
#define SDL_EXAMPLE_ECC_RAM_ID_BTCM                      SDL_R5FSS0_CORE0_ECC_AGGR_PULSAR_SL_B1TCM0_BANK0_RAM_ID
#endif

#if SDL_B1TCM0_BANK1
#define SDL_EXAMPLE_ECC_RAM_ADDR_BTCM                    (0x0008000cu) /* R5F BTCM RAM address */
#define SDL_EXAMPLE_ECC_AGGR_BTCM                        SDL_R5FSS0_CORE0_ECC_AGGR
#define SDL_EXAMPLE_ECC_RAM_ID_BTCM                      SDL_R5FSS0_CORE0_ECC_AGGR_PULSAR_SL_B1TCM0_BANK1_RAM_ID
#endif

#define NUM_HWI_OBJS  256

/* ========================================================================== */
/*                 Local Function Declarations                                 */
/* ========================================================================== */
/* ECC_Example_init function for mcan */
int32_t ECC_Example_init_mcan (void);
void ecc_main_mcan(void *args);
int32_t ECC_Example_init_mcan (void);
int32_t ECC_Test_run_MCANA_1BitInjectTest(void);
int32_t ECC_Test_run_MCANA_2BitInjectTest(void);
static int32_t ECC_sdlFuncTest_mcan(void);
static int32_t sdlApp_dplInit_mcan(void);
int32_t ECC_funcTest_mcan(void);
int32_t ECC_Example_init_atcm0 (void);
int32_t ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_1BitInjectTest(void);
int32_t ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_2BitInjectTest(void);
static int32_t ECC_sdlFuncTest_atcm0(void);
static int32_t sdlApp_dplInit_atcm0(void);
int32_t ECC_funcTest_atcm0(void);
void ecc_main_atcm0(void *args);
int32_t ecc_main_btcm(void);
int32_t ECC_Example_init_btcm (void);
int32_t ECC_Test_run_R5FSS0_CORE0_BTCM_1BitInjectTest(void);
int32_t ECC_Test_run_R5FSS0_CORE0_BTCM_2BitInjectTest(void);
static int32_t ECC_sdlFuncTest_btcm(void);
static int32_t sdlApp_dplInit_btcm(void);
int32_t ECC_funcTest_btcm(void);
void parity_main_tcm_parity(void *args);
static int32_t Parity_sdlFuncTest_tcm_parity(void);
static int32_t sdlApp_dplInit_tcm_parity(void);
int32_t Parity_funcTest_tcm_parity(void);
int32_t SDL_ESM_applicationCallbackFunction_tcm_parity(SDL_ESM_Inst esmInstType,int32_t grpChannel,int32_t intSrc,void *arg);
int32_t SDL_ESM_applicationCallbackFunction_mcan(SDL_ESM_Inst esmInstType,int32_t grpChannel,int32_t intSrc,void *arg);
int32_t SDL_ESM_applicationCallbackFunction_btcm(SDL_ESM_Inst esmInstType,int32_t grpChannel,int32_t intSrc,void *arg);
int32_t SDL_ESM_applicationCallbackFunction_atcm0(SDL_ESM_Inst esmInstType,int32_t grpChannel,int32_t intSrc,void *arg);
static int32_t SDL_TEST_findAvailObj(); 
static int32_t SDL_TEST_findObj(HwiP_Object *obj);
static int32_t SDL_TEST_deregisterInterrupt(pSDL_DPL_HwipHandle handle); 
static int32_t SDL_TEST_enableInterrupt(uint32_t intNum);
static pSDL_DPL_HwipHandle SDL_TEST_registerInterrupt(SDL_DPL_HwipParams *pParams);
static int32_t SDL_TEST_disableInterrupt(uint32_t intNum);
static void* SDL_TEST_addrTranslate(uint64_t addr, uint32_t size);
static int32_t SDL_TEST_dplInit(void);
void dss_print_logs();
/* ========================================================================== */
/*                            Global Variables                                */
/* ========================================================================== */
volatile int32_t test_Result;

static SDL_DPL_Interface dpl_interface =
{
    .enableInterrupt = (pSDL_DPL_InterruptFunction) SDL_TEST_enableInterrupt,
    .disableInterrupt = (pSDL_DPL_InterruptFunction) SDL_TEST_disableInterrupt,
    .registerInterrupt = (pSDL_DPL_RegisterFunction) SDL_TEST_registerInterrupt,
    .deregisterInterrupt = (pSDL_DPL_DeregisterFunction) SDL_TEST_deregisterInterrupt,
    .delay = (pSDL_DPL_DelayFunction) ClockP_sleep,
    .addrTranslate = (pSDL_DPL_AddrTranslateFunction) SDL_TEST_addrTranslate
};

static volatile bool esmError = false;

static SDL_ECC_MemSubType ECC_Test_MCANA_subMemTypeList[SDL_MCANA_MAX_MEM_SECTIONS] =
{
     SDL_EXAMPLE_ECC_RAM_ID_MCAN,
};

static SDL_ECC_InitConfig_t ECC_Test_MCANA_ECCInitConfig =
{
    .numRams = SDL_MCANA_MAX_MEM_SECTIONS,
    /**< Number of Rams ECC is enabled  */
    .pMemSubTypeList = &(ECC_Test_MCANA_subMemTypeList[0]),
    /**< Sub type list  */
};


/* Event BitMap for ECC ESM callback for MCANA*/
SDL_ESM_NotifyParams ECC_TestparamsMCANA[SDL_ESM_MAX_MCANA_EXAMPLE_AGGR] =
{
     {
          /* Event BitMap for ECC ESM callback for MCANA Single bit*/
          .groupNumber = SDL_INTR_GROUP_NUM_1,
          .errorNumber = SDL_ESMG1_MCANA_SERR,
          .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
          .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
          .callBackFunction = &SDL_ESM_applicationCallbackFunction_mcan,
     },
     {
          /* Event BitMap for ECC ESM callback for MCANA Double bit*/
          .groupNumber = SDL_INTR_GROUP_NUM_1,
          .errorNumber = SDL_ESMG1_MCANA_UERR,
          .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH,
          .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
          .callBackFunction = &SDL_ESM_applicationCallbackFunction_mcan,
     },
};

/* Event BitMap for ECC ESM callback for MSS */
SDL_ESM_NotifyParams ECC_TestparamsMSS_ATCM0[SDL_ESM_MAX_MSS_EXAMPLE_AGGR] =
{
     {
          /* Event BitMap for ECC ESM callback for R5FA Single bit*/
          .groupNumber = SDL_INTR_GROUP_NUM_1,
          .errorNumber = SDL_ESMG1_ATCM0_SERR,
          .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
          .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
          .callBackFunction = &SDL_ESM_applicationCallbackFunction_atcm0,
     }
};


static SDL_ECC_MemSubType ECC_Test_R5FSS0_CORE0_subMemTypeList_ATCM[SDL_R5FSS0_CORE0_MAX_MEM_SECTIONS] =
{
     SDL_EXAMPLE_ECC_RAM_ID_ATCM,
};

static SDL_ECC_InitConfig_t ECC_Test_R5FSS0_CORE0_ECCInitConfig_atcm =
{
    .numRams = SDL_R5FSS0_CORE0_MAX_MEM_SECTIONS,
    /**< Number of Rams ECC is enabled  */
    .pMemSubTypeList = &(ECC_Test_R5FSS0_CORE0_subMemTypeList_ATCM[0]),
    /**< Sub type list  */
};

extern uint32_t testCounter;
/* This is the list of exception handle and the parameters */
const SDL_R5ExptnHandlers ECC_Test_R5ExptnHandlers =
{
    .udefExptnHandler = &SDL_EXCEPTION_undefInstructionExptnHandler,
    .swiExptnHandler = &SDL_EXCEPTION_swIntrExptnHandler,
    .pabtExptnHandler = &SDL_EXCEPTION_prefetchAbortExptnHandler,
    .dabtExptnHandler = &SDL_EXCEPTION_dataAbortExptnHandler,
    .irqExptnHandler = &SDL_EXCEPTION_irqExptnHandler,
    .fiqExptnHandler = &SDL_EXCEPTION_fiqExptnHandler,
    .udefExptnHandlerArgs = ((void *)0u),
    .swiExptnHandlerArgs = ((void *)0u),
    .pabtExptnHandlerArgs = ((void *)0u),
    .dabtExptnHandlerArgs = ((void *)0u),
    .irqExptnHandlerArgs = ((void *)0u),
};

void ECC_Test_undefInstructionExptnCallback(void)
{
    printf("\r\nUndefined Instruction exception\r\n");
}

void ECC_Test_swIntrExptnCallback(void)
{
    printf("\r\nSoftware interrupt exception\r\n");
}

void ECC_Test_prefetchAbortExptnCallback(void)
{
    printf("\r\nPrefetch Abort exception\r\n");
}
void ECC_Test_dataAbortExptnCallback(void)
{
    printf("\r\nData Abort exception\r\n");
}
void ECC_Test_irqExptnCallback(void)
{
    printf("\r\nIrq exception\r\n");
}

void ECC_Test_fiqExptnCallback(void)
{
    printf("\r\nFiq exception\r\n");
}

void ECC_Test_exceptionInit(void)
{

    SDL_EXCEPTION_CallbackFunctions_t exceptionCallbackFunctions =
            {
             .udefExptnCallback = ECC_Test_undefInstructionExptnCallback,
             .swiExptnCallback = ECC_Test_swIntrExptnCallback,
             .pabtExptnCallback = ECC_Test_prefetchAbortExptnCallback,
             .dabtExptnCallback = ECC_Test_dataAbortExptnCallback,
             .irqExptnCallback = ECC_Test_irqExptnCallback,
             .fiqExptnCallback = ECC_Test_fiqExptnCallback,
            };

    /* Initialize SDL exception handler */
    SDL_EXCEPTION_init(&exceptionCallbackFunctions);
    /* Register SDL exception handler */
    Intc_RegisterExptnHandlers(&ECC_Test_R5ExptnHandlers);

    return;
}

/* Event BitMap for ECC ESM callback for MSS */
SDL_ESM_NotifyParams ECC_TestparamsMSS_BTCM[SDL_ESM_MAX_MSS_EXAMPLE_AGGR_BTCM] =
{
    {
		/* Event BitMap for ECC ESM callback for R5FA Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_1,
		.errorNumber = SDL_ESMG1_B0TCM0_SERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction_btcm,
    },
	{
		/* Event BitMap for ECC ESM callback for R5FA Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_1,
		.errorNumber = SDL_ESMG1_B1TCM0_SERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction_btcm,
    }

};

static SDL_ECC_MemSubType ECC_Test_R5FSS0_CORE0_subMemTypeList_BTCM[SDL_R5FSS0_CORE0_MAX_MEM_SECTIONS] =
{
     SDL_EXAMPLE_ECC_RAM_ID_BTCM,
};

static SDL_ECC_InitConfig_t ECC_Test_R5FSS0_CORE0_ECCInitConfig_btcm =
{
    .numRams = SDL_R5FSS0_CORE0_MAX_MEM_SECTIONS,
    /**< Number of Rams ECC is enabled  */
    .pMemSubTypeList = &(ECC_Test_R5FSS0_CORE0_subMemTypeList_BTCM[0]),
    /**< Sub type list  */
};


/* Event BitMap for ESM callback  */
SDL_ESM_NotifyParams ECC_TestparamsMSS_tcm[SDL_ESM_MAX_EXAMPLE] =
{
	/* ATCM */
    {
		/* Event BitMap for ESM callback for ATCM0 Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_2,
		.errorNumber = SDL_ESMG2_ATCM0_PARITY_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction_tcm_parity,
    },
	{
		/* Event BitMap for ESM callback for ATCM1 Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_2,
		.errorNumber = SDL_ESMG2_ATCM1_PARITY_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction_tcm_parity,
    },
	/* B0TCM */
	{
		/* Event BitMap for ESM callback for B0TCM0 Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_2,
		.errorNumber = SDL_ESMG2_B0TCM0_PARITY_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction_tcm_parity,
    },
	{
		/* Event BitMap for ESM callback for ATCM1 Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_2,
		.errorNumber = SDL_ESMG2_B0TCM1_PARITY_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction_tcm_parity,
    },
	/* B1TCM */
	{
		/* Event BitMap for ESM callback for B0TCM0 Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_2,
		.errorNumber = SDL_ESMG2_B1TCM0_PARITY_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction_tcm_parity,
    },
	{
		/* Event BitMap for ESM callback for ATCM1 Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_2,
		.errorNumber = SDL_ESMG2_B1TCM1_PARITY_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction_tcm_parity,
    },

};

HwiP_Object gHwiObjects[NUM_HWI_OBJS];
uint32_t gHwiAvail[NUM_HWI_OBJS];


/* ========================================================================== */
/*                 Internal Function Declarations                             */
/* ========================================================================== */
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


void ecc_main_mcan(void *args)
{
	int32_t    testResult;

    /* Open drivers to open the UART driver for console */
    Drivers_open();
    Board_driversOpen();

    DebugP_log("\r\nECC Test Application for MCAN Memory\r\n");
    DebugP_log("\r\nECC UC-1 and UC-2 Test \r\n");
    testResult = ECC_funcTest_mcan();

    if (testResult == SDL_PASS)
    {
        DebugP_log("\r\nAll tests have passed for ECC Test Application for MCAN Memory. \r\n");
    }
    else
    {
        DebugP_log("\r\nSome tests have failed for ECC Test Application for MCAN Memory. \r\n");
    }

    /* Close drivers to close the UART driver for console */
    Board_driversClose();
    Drivers_close();

}

void ecc_main_atcm0(void *args)
{
	int32_t    testResult;

    /* Open drivers to open the UART driver for console */
    Drivers_open();
    Board_driversOpen();

    DebugP_log("\r\nECC Test Application for ATCM\r\n");
    DebugP_log("\r\nECC UC-1 and UC-2 Test \r\n");
    testResult = ECC_funcTest_atcm0();

    if (testResult == SDL_PASS)
    {
        DebugP_log("\r\nAll tests have passed for ECC Test Application for ATCM. \r\n");
    }
    else
    {
        DebugP_log("\r\nSome tests have failed for ECC Test Application for ATCM. \r\n");
    }

    /* Close drivers to close the UART driver for console */
    Board_driversClose();
    Drivers_close();
}
void parity_main_tcm_parity(void *args)
{
	int32_t    testResult;
	
    /* Open drivers to open the UART driver for console */
    Drivers_open();
    Board_driversOpen();
    DebugP_log("\r\n MSS Safety Mechanims Logs\r\n");
    DebugP_log("\r\nTCM Parity Test Application Statrting\r\n");
    testResult = Parity_funcTest_tcm_parity();

    if (testResult == SDL_PASS)
    {
        DebugP_log("\r\nAll tests have passed for TCM Parity Test Application. \r\n");
    }
    else
    {
        DebugP_log("\r\nSome tests have failed TCM Parity Test Application. \r\n");
    }

    /* Close drivers to close the UART driver for console */
    Board_driversClose();
    Drivers_close();

}
int32_t ecc_main_btcm(void)
{
	int32_t    testResult;
	
    /* Open drivers to open the UART driver for console */
    Drivers_open();
    Board_driversOpen();

    DebugP_log("\r\nECC Test Application for BTCM\r\n");
    DebugP_log("\r\nECC UC-1 and UC-2 Test \r\n");
    testResult = ECC_funcTest_btcm();

    if (testResult == SDL_PASS)
    {
        DebugP_log("\r\nAll tests have passed for ECC Test Application for BTCM. \r\n");
    }
    else
    {
        DebugP_log("\r\nSome tests have failed for ECC Test Application for BTCM. \r\n");
    }

    /* Close drivers to close the UART driver for console */
    Board_driversClose();
    Drivers_close();
    return 0;
}

void dss_print_logs()
{   
    Drivers_open();
    Board_driversOpen();
    DebugP_log("\r\n**********************************************************************************\r\n");
    DebugP_log("\r\nDSS Safety Mechanims Logs\r\n");
    DebugP_log("\r\nHWA Parity Test Application\r\n");
    DebugP_log("\r\nHWA TEST START : starting\r\n");
    if((BOOT_INFO_REG2 & 0x1) == 0)
    {
        DebugP_log("\r\nAll test passed for HWA Parity Application\r\n");
    }
    else
    {
        DebugP_log("\r\nAll/Few test failed for HWA Parity Application\r\n");
    }

    DebugP_log("\r\n ECC Test Application for HWA Memory\r\n");
	DebugP_log("\r\n ECC UC-1 and UC-2 Test\r\n");
    if((BOOT_INFO_REG2 & 0x2) ==0)
    {   
        DebugP_log("\r\nUC-1: Injected 1-bit error and got ESM Interrupt \r\n");
        DebugP_log("\r\n UC-2: Injected 2-bit error and got ESM Interrupt \r\n");
        DebugP_log("\r\nAll Use_Cases have passed for ECC Test Application for HWA Memory. \r\n");
    }
    else
    {
        DebugP_log("\r\nSome Use_Cases have failed for ECC Test Application for HWA Memory. \r\n");
    }

    DebugP_log("\r\nECC Test Application for L3 Memory\r\n");
    DebugP_log("\r\n ECC UC-1 and UC-2 Test\r\n");
    if((BOOT_INFO_REG2 & 0x4) ==0)
    {   
        DebugP_log("\r\nUC-1: Injected 1-bit error and got ESM Interrupt \r\n");
        DebugP_log("\r\n UC-2: Injected 2-bit error and got ESM Interrupt \r\n");
        DebugP_log("\r\nAll Use_Cases have passed for ECC Test Application for L3 Memory. \r\n");
    }
    else
    {
        DebugP_log("\r\nSome Use_Cases have failed for ECC Test Application for L3 Memory. \r\n");
    }

    DebugP_log("\r\n ECC Test Appliaction for DSS Mailbox memory\r\n");
    DebugP_log("\r\n ECC UC-1 and UC-2 Test\r\n");
    if((BOOT_INFO_REG2 & 0x8) ==0)
    {   
        DebugP_log("\r\nUC-1: Injected 1-bit error and got ESM Interrupt \r\n");
        DebugP_log("\r\n UC-2: Injected 2-bit error and got ESM Interrupt \r\n");
        DebugP_log("\r\nAll Use_Cases have passed for ECC Test Appliaction for DSS Mailbox memory. \r\n");
    }
    else
    {
        DebugP_log("\r\nSome Use_Cases have failed for ECC Test Appliaction for DSS Mailbox memory. \r\n");
    }
    
    DebugP_log("\r\nDSS TPCC PARITY Example : Started\r\n");
    
     if((BOOT_INFO_REG2 & 0x16) ==0)
    {   
        DebugP_log("\r\nAll tests have passed for TPCC Parity Test Application. \r\n");
    }
    else
    {
        DebugP_log("\r\nSome tests have failed for TPCC Parity Test Application. \r\n");
    }
    DebugP_log("\r\n**********************************************************************************\r\n");

    Board_driversClose();
    Drivers_close();
}

/* ========================================================================== */
/*                          Function Definitions                              */
/* ========================================================================== */

/*********************************************************************
* @fn      ECC_Example_init
*
* @param   None
*
* @return  0 : Success; < 0 for failures
**********************************************************************/
int32_t ECC_Example_init_mcan (void)
{
    int32_t retValue=0;

    SDL_ErrType_t result;

    if (retValue == 0) {
         /* Initialize ECC Memory */
         result = SDL_ECC_initMemory(SDL_EXAMPLE_ECC_AGGR_MCAN, SDL_EXAMPLE_ECC_RAM_ID_MCAN);
         if (result != SDL_PASS) {
             /* print error and quit */
             DebugP_log("\r\nECC_Test_init: Error initializing Memory of MCANA ECC: result = %d\r\n", result);

             retValue = -1;
         } else {
             DebugP_log("\r\nECC_Test_init: Initialize of MCANA ECC Memory is complete \r\n");
         }
    }

    if (retValue == 0) {
        /* Initialize ECC */
        result = SDL_ECC_init(SDL_EXAMPLE_ECC_AGGR_MCAN, &ECC_Test_MCANA_ECCInitConfig);
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nECC_Test_init: Error initializing MCANA ECC: result = %d\r\n", result);

            retValue = -1;
        } else {
            DebugP_log("\r\nECC_Test_init: MCANA ECC initialization is completed \r\n");
        }
    }
    return retValue;
}

/*********************************************************************
 * @fn      ECC_Test_run_MCANA_1BitInjectTest
 *
 * @brief   Execute ECC MCANA  1 bit inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_MCANA_1BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;

    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;
	
	DebugP_log("\r\nMCANA Single bit error inject: starting \r\n");

    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(SDL_EXAMPLE_ECC_RAM_ADDR_MCAN);

    /* Run one shot test for MCANA  1 bit error */
    injectErrorConfig.flipBitMask = 0x002;
    result = SDL_ECC_injectError(SDL_EXAMPLE_ECC_AGGR_MCAN,
                                 SDL_EXAMPLE_ECC_RAM_ID_MCAN,
                                 SDL_INJECT_ECC_ERROR_FORCING_1BIT_ONCE,
                                 &injectErrorConfig);

    if (result != SDL_PASS ) {
        retVal = -1;
    } else {
        /* Access the memory where injection is expected */
        testLocationValue = injectErrorConfig.pErrMem[0];

        DebugP_log("\r\nMCANA Single bit error inject at pErrMem = 0x%p and the value of pErrMem is 0x%p :test complete\r\n",
                   injectErrorConfig.pErrMem, testLocationValue);
    }

    return retVal;
}/* End of ECC_Test_run_MCANA_1BitInjectTest() */

/*********************************************************************
 * @fn      ECC_Test_run_MCANA_2BitInjectTest
 *
 * @brief   Execute ECC MCANA  2 bit Inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_MCANA_2BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;

    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;

	DebugP_log("\r\nMCANA double bit error inject: starting \r\n");
	
    /* Run one shot test for MCANA  2 bit error */
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(SDL_EXAMPLE_ECC_RAM_ADDR_MCAN);

    injectErrorConfig.flipBitMask = 0x03;
    result = SDL_ECC_injectError(SDL_EXAMPLE_ECC_AGGR_MCAN,
                                 SDL_EXAMPLE_ECC_RAM_ID_MCAN,
                                 SDL_INJECT_ECC_ERROR_FORCING_2BIT_ONCE,
                                 &injectErrorConfig);

    /* Access the memory where injection is expected */
    testLocationValue = injectErrorConfig.pErrMem[0];

    if (result != SDL_PASS ) {
       retVal = -1;
    } else {
        DebugP_log("\r\nMCANA Double bit error inject: pErrMem fixed location = 0x%p once test complete: the value of pErrMem is 0x%p\r\n",
                   injectErrorConfig.pErrMem, testLocationValue);
    }

    return retVal;
}/* End of ECC_Test_run_MCANA_2BitInjectTest() */

/*********************************************************************
 * @fn      ECC_sdlFuncTest
 *
 * @brief   Execute ECC sdl function test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t ECC_sdlFuncTest_mcan(void)
{
    int32_t result;
    int32_t retVal = 0, i =0;
    uint32_t num_of_iterations = 10, wr_data = 0, addr = SDL_EXAMPLE_ECC_RAM_ADDR_MCAN, rd_data = 0;
    uint32_t maxTimeOutMilliSeconds = 1000000000;
    uint32_t timeOutCnt = 0;

    if (retVal == 0)
    {

        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMCANA[0],NULL,NULL);
		if (result == SDL_PASS)
        {
            DebugP_log("\r\nESM_Test_init: Init MCANA ESM single bit complete\r\n");
        }
        else {
            DebugP_log("\r\nECC_Example_init: Error initializing ESM for single bit: result = %d\r\n", result);
            result = SDL_EFAIL;
        }

        for(i=1;i<=num_of_iterations;i++){
          wr_data = (i)<<24 | (i)<<16 | (i)<<8 | i;
          SDL_REG32_WR(addr+i*16, wr_data);
        }
        result = ECC_Test_run_MCANA_1BitInjectTest();

        for(i=1;i<=num_of_iterations;i++){
          rd_data = SDL_REG32_RD(addr+i*16);
		  DebugP_log("\r\nRead data =  0x%p\r\n",rd_data);
        }


        if (result == SDL_PASS)
        {
            DebugP_log("\r\nWaiting for ESM Interrupt \r\n");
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
            DebugP_log("\r\nUC-1: Injected 1-bit error and got ESM Interrupt \r\n");
            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            DebugP_log("\r\nESM_ECC_Example_run: UC-1 has failed...\r\n");
            /* UC-1 Low priority MCANA interrupt */
        }
    }
    if (retVal == 0) {

        /* Initialize ESM module */
		result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMCANA[1],NULL,NULL);
		if (result == SDL_PASS)
        {
            DebugP_log("\r\nESM_Test_init: Init MCANA ESM double bit complete \r\n");
        }
        else {
            DebugP_log("\r\nECC_Example_init: Error initializing ESM for double bit: result = %d\r\n", result);
            result = SDL_EFAIL;
        }

        for(i=1;i<=num_of_iterations;i++){
          wr_data = (i)<<24 | (i)<<16 | (i)<<8 | i;
          SDL_REG32_WR(addr+i*16, wr_data);
        }

        result = ECC_Test_run_MCANA_2BitInjectTest();

        for(i=1;i<=num_of_iterations;i++){
          rd_data = SDL_REG32_RD(addr+i*16);
		  DebugP_log("\r\nRead data =  0x%p\r\n",rd_data);
        }

        if (result == SDL_PASS)
        {
            DebugP_log("\r\nWaiting for ESM Interrupt\r\n");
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
            DebugP_log("\r\nUC-2: Injected 2-bit error and got ESM Interrupt\r\n");
            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            DebugP_log("\r\nESM_ECC_Example_run: UC-2 has failed....\r\n");
            /* UC-2 High priority MCANA interrupt */
        }
    }

    return retVal;
}

/*********************************************************************
 * @fn      sdlApp_dplInit
 *
 * @brief   Initialization of DPL
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t sdlApp_dplInit_mcan(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {
        DebugP_log("\r\nError: Init Failed\r\n");
    }

    return ret;
}

/* ECC Function module test */
int32_t ECC_funcTest_mcan(void)
{
    int32_t testResult = 0;

    /*Initializing the DPL*/
    sdlApp_dplInit_mcan();

    /*Initializing required modules*/
    testResult = ECC_Example_init_mcan();

    if (testResult != SDL_PASS)
    {
        DebugP_log("\r\nECC Safety Example tests: unsuccessful\r\n");
        return SDL_EFAIL;
    }

    /*Execute ECC sdl function test*/
    testResult = ECC_sdlFuncTest_mcan();

    return (testResult);
}


/*********************************************************************
* @fn      ECC_Example_init
*
* @param   None
*
* @return  0 : Success; < 0 for failures
**********************************************************************/
int32_t ECC_Example_init_atcm0 (void)
{
    int32_t retValue=0;
    SDL_ErrType_t result;

    /* Initialise exception handler */
    ECC_Test_exceptionInit();

    DebugP_log("\r\nECC_Test_init: Exception init complete \r\n");

    if (retValue == 0) {
             /* Initialize ECC Memory */
         result = SDL_ECC_initMemory(SDL_EXAMPLE_ECC_AGGR_ATCM, SDL_EXAMPLE_ECC_RAM_ID_ATCM);
         if (result != SDL_PASS) {
             /* print error and quit */
             DebugP_log("\r\nECC_Test_init: Error initializing Memory of R5FSS0 CORE0 ECC: result = %d\r\n", result);

             retValue = -1;
         } else {
             DebugP_log("\r\nECC_Test_init: Initialize of R5FSS0 CORE0 ECC Memory is complete \r\n");
         }
    }
    if (retValue == 0) {
        /* Initialize ESM module */


        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMSS_ATCM0[0],NULL,NULL);

        /*Writing '000' will ungate the ESM_GRP3_ERROR_7 for dounle bit ATCM*/
        SDL_REG32_WR(SDL_MSS_CTRL_ESM_GATING4, (0x0 << (((SDL_ESMG3_ATCM0_UERR ) % 8)*4)));
        /*Clear the global variable before ECC error injecting , in case ESM callback occurred due to any other operation*/
        esmError = false;

        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nESM_Test_init: Error initializing MSS ESM: result = %d\r\n", result);


            retValue = -1;
        } 
        else {
            DebugP_log("\r\nESM_Test_init: Init MSS ESM complete \r\n");
        }

    }

    if (retValue == 0) {
        /* Initialize ECC */
        result = SDL_ECC_init(SDL_EXAMPLE_ECC_AGGR_ATCM, &ECC_Test_R5FSS0_CORE0_ECCInitConfig_atcm);
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nECC_Test_init: Error initializing R5FSS0 CORE0 ECC: result = %d\r\n", result);

            retValue = -1;
        } else {
            DebugP_log("\r\nECC_Test_init: R5FSS0 CORE0 ECC initialization is completed \r\n");
        }
    }
    return retValue;
}

/*********************************************************************
 * @fn      ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_1BitInjectTest
 *
 * @brief   Execute ECC R5FSS0 CORE0 ATCM0 BANK0 1 bit inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_1BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;

    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;

	DebugP_log("\r\nR5FSS0 CORE0 ATCM0 BANK0 Single bit error inject: starting \r\n");
	
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(SDL_EXAMPLE_ECC_RAM_ADDR_ATCM);

    /* Run one shot test for R5FSS0 CORE0 ATCM0 BANK0 1 bit error */
    injectErrorConfig.flipBitMask = 0x02;
    result = SDL_ECC_injectError(SDL_EXAMPLE_ECC_AGGR_ATCM,
                                 SDL_EXAMPLE_ECC_RAM_ID_ATCM,
                                 SDL_INJECT_ECC_ERROR_FORCING_1BIT_ONCE,
                                 &injectErrorConfig);

    if (result != SDL_PASS ) {
        retVal = -1;
    } else {
        /* Access the memory where injection is expected */
        testLocationValue = injectErrorConfig.pErrMem[0];

        DebugP_log("\r\nR5FSS0 CORE0 ATCM0 BANK0 Single bit error inject at pErrMem = 0x%p and the value of pErrMem is 0x%p :test complete\r\n",
                   injectErrorConfig.pErrMem, testLocationValue);
    }

    return retVal;
}/* End of ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_1BitInjectTest() */

/*********************************************************************
 * @fn      ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_2BitInjectTest
 *
 * @brief   Execute ECC R5FSS0 CORE0 ATCM0 BANK0 2 bit Inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_2BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;

    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;
	
	DebugP_log("\r\nR5FSS0 CORE0 ATCM0 BANK0 Double bit error inject: starting \r\n");

    /* Run one shot test for R5FSS0 CORE0 ATCM0 BANK0 2 bit error */
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(SDL_EXAMPLE_ECC_RAM_ADDR_ATCM);

    injectErrorConfig.flipBitMask = 0x30002;
    result = SDL_ECC_injectError(SDL_EXAMPLE_ECC_AGGR_ATCM,
                                 SDL_EXAMPLE_ECC_RAM_ID_ATCM,
                                 SDL_INJECT_ECC_ERROR_FORCING_2BIT_ONCE,
                                 &injectErrorConfig);

    if (result != SDL_PASS ) {
       retVal = -1;
    } else {
        /* Access the memory where injection is expected */
        testLocationValue = injectErrorConfig.pErrMem[0];
        DebugP_log("\r\nR5FSS0 CORE0 ATCM0 BANK0 Double bit error inject: pErrMem fixed location = 0x%p once test complete: the value of pErrMem is 0x%p\r\n",
                   injectErrorConfig.pErrMem, testLocationValue);
    }

    return retVal;
}/* End of ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_2BitInjectTest() */

/*********************************************************************
 * @fn      ECC_sdlFuncTest
 *
 * @brief   Execute ECC sdl function test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t ECC_sdlFuncTest_atcm0(void)
{
    int32_t result;
    int32_t retVal = 0;
    uint32_t maxTimeOutMilliSeconds = 1000000000;
    uint32_t timeOutCnt = 0;

    if (retVal == 0)
    {
        result = ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_1BitInjectTest();

        if (result == SDL_PASS)
        {
            DebugP_log("\r\nWaiting for ESM Interrupt \r\n");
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

            DebugP_log("\r\nUC-1: Injected 1-bit error and got ESM Interrupt\r\n");

            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            DebugP_log("\r\nESM_ECC_Example_run: UC-1 has failed...\r\n");
            /* UC-1 Low priority R5F interrupt */
        }
    }
    if (retVal == 0) {


        result = ECC_Test_run_R5FSS0_CORE0_ATCM0_BANK0_2BitInjectTest();

        if (result == SDL_PASS)
        {
            DebugP_log("\r\nWaiting for ESM Interrupt \r\n");
            do
            {
                timeOutCnt += 10;
                if (timeOutCnt > maxTimeOutMilliSeconds)
                {


                    result = SDL_PASS;

                    break;
                }
            } while (esmError == false);
        }
        if(result == SDL_PASS){


            DebugP_log("\r\nUC-2: Injected 2-bit error and ESM Interrupt not occured\r\n");

            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            DebugP_log("\r\nESM_ECC_Example_run: UC-2 has failed....\r\n");
            /* UC-2 High priority R5F interrupt */
        }
    }

    return retVal;
}

/*********************************************************************
 * @fn      sdlApp_dplInit
 *
 * @brief   Initialization of DPL
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t sdlApp_dplInit_atcm0(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {
        DebugP_log("\r\nError: Init Failed\r\n");
    }

    return ret;
}

/* ECC Function module test */
int32_t ECC_funcTest_atcm0(void)
{
    int32_t testResult = 0;

    /*Initializing the DPL*/
    sdlApp_dplInit_atcm0();
   
   /*Enabling the ECC module*/
    SDL_ECC_UTILS_enableECCATCM();

    /*Enabling the Event bus*/
    SDL_UTILS_enable_event_bus();

    /*Initializing required modules*/
    testResult = ECC_Example_init_atcm0();

    if (testResult != SDL_PASS)
    {
        DebugP_log("\r\nECC Safety Example tests: unsuccessful\r\n");
        return SDL_EFAIL;
    }

    /*Execute ECC sdl function test*/
    testResult = ECC_sdlFuncTest_atcm0();

    return (testResult);
}


/*********************************************************************
* @fn      ECC_Example_init
*
* @param   None
*
* @return  0 : Success; < 0 for failures
**********************************************************************/
int32_t ECC_Example_init_btcm (void)
{
    int32_t retValue=0;
    SDL_ErrType_t result;
	
    /* Initialise exception handler */
    ECC_Test_exceptionInit();
    DebugP_log("\r\nECC_Test_init: Exception init complete \r\n");

    if (retValue == 0) {
             /* Initialize ECC Memory */
         result = SDL_ECC_initMemory(SDL_EXAMPLE_ECC_AGGR_BTCM, SDL_EXAMPLE_ECC_RAM_ID_BTCM);
         if (result != SDL_PASS) {
             /* print error and quit */
             DebugP_log("\r\nECC_Test_init: Error initializing Memory of R5FSS0 CORE0 ECC: result = %d\r\n", result);

             retValue = -1;
         } else {
             DebugP_log("\r\nECC_Test_init: Initialize of R5FSS0 CORE0 ECC Memory is complete \r\n");
         }
    }

    if (retValue == 0) {
        /* Initialize ESM module */
#if (SDL_B0TCM0_BANK0) || (SDL_B0TCM0_BANK1)
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMSS_BTCM[0],NULL,NULL);
		/*Writing '000' will ungate the ESM_GRP3_ERROR_7 for dounle bit BTCM*/
        SDL_REG32_WR(SDL_MSS_CTRL_ESM_GATING4, (0x0 << (((SDL_ESMG3_B0TCM0_UERR ) % 8)*4)));
#endif
#if (SDL_B1TCM0_BANK0) || (SDL_B1TCM0_BANK1)
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMSS_BTCM[1],NULL,NULL);
		/*Writing '000' will ungate the ESM_GRP3_ERROR_7 for dounle bit BTCM*/
        SDL_REG32_WR(SDL_MSS_CTRL_ESM_GATING4, (0x0 << (((SDL_ESMG3_B1TCM0_UERR ) % 8)*4)));
#endif
        
        /*Clear the global variable before ECC error injecting , in case ESM callback occurred due to any other operation*/
        esmError = false;
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nESM_Test_init: Error initializing MSS ESM: result = %d\r\n", result);


            retValue = -1;
        } else {
            DebugP_log("\r\nESM_Test_init: Init MSS ESM complete \r\n");
        }

    }
    if (retValue == 0) {
        /* Initialize ECC */
        result = SDL_ECC_init(SDL_EXAMPLE_ECC_AGGR_BTCM, &ECC_Test_R5FSS0_CORE0_ECCInitConfig_btcm);
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nECC_Test_init: Error initializing R5FSS0 CORE0 ECC: result = %d\r\n", result);

            retValue = -1;
        } else {
            DebugP_log("\r\nECC_Test_init: R5FSS0 CORE0 ECC initialization is completed \r\n");
        }
    }
    return retValue;
}

/*********************************************************************
 * @fn      ECC_Test_run_R5FSS0_CORE0_BTCM_1BitInjectTest
 *
 * @brief   Execute ECC R5FSS0 CORE0 BTCM 1 bit inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_R5FSS0_CORE0_BTCM_1BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;

    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;

	DebugP_log("\r\nR5FSS0 CORE0 BTCM Single bit error inject: starting \r\n");
	
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(SDL_EXAMPLE_ECC_RAM_ADDR_BTCM);

    /* Run one shot test for R5FSS0 CORE0 BTCM 1 bit error */
    injectErrorConfig.flipBitMask = 0x02;
    result = SDL_ECC_injectError(SDL_EXAMPLE_ECC_AGGR_BTCM,
                                 SDL_EXAMPLE_ECC_RAM_ID_BTCM,
                                 SDL_INJECT_ECC_ERROR_FORCING_1BIT_ONCE,
                                 &injectErrorConfig);

    if (result != SDL_PASS ) {
        retVal = -1;
    } else {
        /* Access the memory where injection is expected */
        testLocationValue = injectErrorConfig.pErrMem[0];

        DebugP_log("\r\nR5FSS0 CORE0 BTCM Single bit error inject at pErrMem = 0x%p and the value of pErrMem is 0x%p :test complete\r\n",
                   injectErrorConfig.pErrMem, testLocationValue);
    }

    return retVal;
}/* End of ECC_Test_run_R5FSS0_CORE0_BTCM_1BitInjectTest() */

/*********************************************************************
 * @fn      ECC_Test_run_R5FSS0_CORE0_BTCM_2BitInjectTest
 *
 * @brief   Execute ECC R5FSS0 CORE0 BTCM 2 bit Inject test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 ********************************************************************/
int32_t ECC_Test_run_R5FSS0_CORE0_BTCM_2BitInjectTest(void)
{
    SDL_ErrType_t result;
    int32_t retVal=0;

    SDL_ECC_InjectErrorConfig_t injectErrorConfig;
    volatile uint32_t testLocationValue;
	
	DebugP_log("\r\nR5FSS0 CORE0 BTCM Double bit error inject: starting \r\n");

    /* Run one shot test for R5FSS0 CORE0 BTCM 2 bit error */
    /* Note the address is relative to start of ram */
    injectErrorConfig.pErrMem = (uint32_t *)(SDL_EXAMPLE_ECC_RAM_ADDR_BTCM);

    injectErrorConfig.flipBitMask = 0x03;
    result = SDL_ECC_injectError(SDL_EXAMPLE_ECC_AGGR_BTCM,
                                 SDL_EXAMPLE_ECC_RAM_ID_BTCM,
                                 SDL_INJECT_ECC_ERROR_FORCING_2BIT_ONCE,
                                 &injectErrorConfig);

    if (result != SDL_PASS ) {
       retVal = -1;
    } else {
        /* Access the memory where injection is expected */
        testLocationValue = injectErrorConfig.pErrMem[0];
        DebugP_log("\r\nR5FSS0 CORE0 BTCM Double bit error inject: pErrMem fixed location = 0x%p once test complete: the value of pErrMem is 0x%p\r\n",
                   injectErrorConfig.pErrMem, testLocationValue);
    }

    return retVal;
}/* End of ECC_Test_run_R5FSS0_CORE0_BTCM_2BitInjectTest() */

/*********************************************************************
 * @fn      ECC_sdlFuncTest
 *
 * @brief   Execute ECC sdl function test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t ECC_sdlFuncTest_btcm(void)
{
    int32_t result;
    int32_t retVal = 0;
    uint32_t maxTimeOutMilliSeconds = 1000000000;
    uint32_t timeOutCnt = 0;

    if (retVal == 0)
    {
        result = ECC_Test_run_R5FSS0_CORE0_BTCM_1BitInjectTest();
        if (result == SDL_PASS)
        {
            DebugP_log("\r\nWaiting for ESM Interrupt \r\n");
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
            DebugP_log("\r\nUC-1: Injected 1-bit error and got ESM Interrupt\r\n");
			/*Clear the global variable before ECC error injecting , in case ESM callback occurred due to any other operation*/
            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            DebugP_log("\r\nESM_ECC_Example_run: UC-1 has failed...\r\n");
            /* UC-1 Low priority R5F interrupt */
        }
    }
    if (retVal == 0) {
        result = ECC_Test_run_R5FSS0_CORE0_BTCM_2BitInjectTest();
        if (result == SDL_PASS)
        {
            DebugP_log("\r\nWaiting for ESM Interrupt \r\n");
            do
            {
                timeOutCnt += 10;
                if (timeOutCnt > maxTimeOutMilliSeconds)
                {
                    result = SDL_PASS;
                    break;
                }
            } while (esmError == false);
        }
        if(result == SDL_PASS){
            DebugP_log("\r\nUC-2: Injected 2-bit error and ESM Interrupt not occured\r\n");
			/*Clear the global variable before ECC error injecting , in case ESM callback occurred due to any other operation*/
            esmError = false;
        }

        if (result != SDL_PASS) {
            retVal = -1;
            DebugP_log("\r\nESM_ECC_Example_run: UC-2 has failed....\r\n");
            /* UC-2 High priority R5F interrupt */
        }
    }

    return retVal;
}

/*********************************************************************
 * @fn      sdlApp_dplInit
 *
 * @brief   Initialization of DPL
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t sdlApp_dplInit_btcm(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {
        DebugP_log("\r\nError: Init Failed\r\n");
    }

    return ret;
}

/* ECC Function module test */
int32_t ECC_funcTest_btcm(void)
{
    int32_t testResult = 0;

    /*Initializing the DPL*/
    sdlApp_dplInit_btcm();

#if (SDL_B0TCM0_BANK0) || (SDL_B0TCM0_BANK1)
    /*Enabling the B0TCM ECC module*/
	SDL_ECC_UTILS_enableECCB0TCM();
#endif
#if (SDL_B1TCM0_BANK0) || (SDL_B1TCM0_BANK1)
	    /*Enabling the B0TCM ECC module*/
	SDL_ECC_UTILS_enableECCB1TCM();
#endif

    /*Enabling the Event bus*/
    SDL_UTILS_enable_event_bus();

    /*Initializing required modules*/
    testResult = ECC_Example_init_btcm();

    if (testResult != SDL_PASS)
    {
        DebugP_log("\r\nECC Safety Example tests: unsuccessful\r\n");
        return SDL_EFAIL;
    }

    /*Execute ECC sdl function test*/
    testResult = ECC_sdlFuncTest_btcm();

    return (testResult);
}

/*********************************************************************
 * @fn      Parity_sdlFuncTest
 *
 * @brief   Execute ECC sdl function test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t Parity_sdlFuncTest_tcm_parity(void)
{
    int32_t result;
    int32_t retVal = 0u;

	DebugP_log("\r\nTCM PARITY Test Applaiction : Started\r\n");
	
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMSS_tcm[0],NULL,NULL);
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nESM_Test_init: Error initializing MSS ESM: result = %d\r\n", result);
            retVal = -1;
        } else {
            DebugP_log("\r\nESM_Test_init: Init MSS ESM complete \r\n");
        }
    }
	
    if (retVal == 0)
    {		
		DebugP_log("\r\nMSS TCM PARITY: ATCM0 Started\r\n");
        result = SDL_ECC_tcmParity(SDL_TCM_PARITY_ATCM0,\
								 SDL_ATCM0_MASK);
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		esmError = false;		
		if (result != SDL_PASS)
		{
			retVal = -1;
			DebugP_log("\r\nMSS ATCM0 Parity : Failed\r\n");
		}
		else{
			retVal = 0;
			DebugP_log("\r\nMSS ATCM0 Parity : Completed \r\n");
		}
	}
	
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMSS_tcm[1],NULL,NULL);
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nESM_Test_init: Error initializing MSS ESM: result = %d\r\n", result);
            retVal = -1;
        } else {
            DebugP_log("\r\nESM_Test_init: Init MSS ESM complete \r\n");
        }
    }
	
	if (retVal == 0)
    {		
		DebugP_log("\r\nMSS TCM PARITY: ATCM1 Started\r\n");
		result = SDL_ECC_tcmParity(SDL_TCM_PARITY_ATCM1,\
								 SDL_ATCM1_MASK);
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		esmError = false;		
		if (result != SDL_PASS)
		{
			retVal = -1;
			DebugP_log("\r\nMSS ATCM1 Parity : Failed\r\n");
		}
		else{
			retVal = 0;
			DebugP_log("\r\nMSS ATCM1 Parity : Completed \r\n");
		}
	}
	
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMSS_tcm[2],NULL,NULL);
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nESM_Test_init: Error initializing MSS ESM: result = %d\r\n", result);
            retVal = -1;
        } else {
            DebugP_log("\r\nESM_Test_init: Init MSS ESM complete \r\n");
        }
    }
	
	if (retVal == 0)
    {		
		DebugP_log("\r\nMSS TCM PARITY: B0TCM0 Started\r\n");
		result = SDL_ECC_tcmParity(SDL_TCM_PARITY_B0TCM0,\
								 SDL_B0TCM0_MASK);
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		esmError = false;		
		if (result != SDL_PASS)
		{
			retVal = -1;
			DebugP_log("\r\nMSS B0TCM0 Parity : Failed\r\n");
		}
		else{
			retVal = 0;
			DebugP_log("\r\nMSS B0TCM0 Parity : Completed \r\n");
		}
	}
	
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMSS_tcm[3],NULL,NULL);
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nESM_Test_init: Error initializing MSS ESM: result = %d\r\n", result);
            retVal = -1;
        } else {
            DebugP_log("\r\nESM_Test_init: Init MSS ESM complete \r\n");
        }
    }
	
	if (retVal == 0)
    {		
		DebugP_log("\r\nMSS TCM PARITY: B0TCM1 Started\r\n");
		result = SDL_ECC_tcmParity(SDL_TCM_PARITY_B0TCM1,\
								 SDL_B0TCM1_MASK);
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		esmError = false;		
		if (result != SDL_PASS)
		{
			retVal = -1;
			DebugP_log("\r\nMSS B0TCM1 Parity : Failed\r\n");
		}
		else{
			retVal = 0;
			DebugP_log("\r\nMSS B0TCM1 Parity : Completed \r\n");
		}
	}
	
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMSS_tcm[4],NULL,NULL);
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nESM_Test_init: Error initializing MSS ESM: result = %d\r\n", result);
            retVal = -1;
        } else {
            DebugP_log("\r\nESM_Test_init: Init MSS ESM complete \r\n");
        }
    }
	
	if (retVal == 0)
    {		
		DebugP_log("\r\nMSS TCM PARITY: B1TCM0 Started\r\n");
		result = SDL_ECC_tcmParity(SDL_TCM_PARITY_B1TCM0,\
								 SDL_B1TCM0_MASK);
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		esmError = false;		
		if (result != SDL_PASS)
		{
			retVal = -1;
			DebugP_log("\r\nMSS B1TCM0 Parity : Failed\r\n");
		}
		else{
			retVal = 0;
			DebugP_log("\r\nMSS B1TCM0 Parity : Completed \r\n");
		}
	}
	
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_TestparamsMSS_tcm[5],NULL,NULL);
        if (result != SDL_PASS) {
            /* print error and quit */
            DebugP_log("\r\nESM_Test_init: Error initializing MSS ESM: result = %d\r\n", result);
            retVal = -1;
        } else {
            DebugP_log("\r\nESM_Test_init: Init MSS ESM complete \r\n");
        }
    }
	
	if (retVal == 0)
    {		
		DebugP_log("\r\nMSS TCM PARITY: B1TCM1 Started\r\n");
		result = SDL_ECC_tcmParity(SDL_TCM_PARITY_B1TCM1,\
								 SDL_B1TCM1_MASK);							 
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		esmError = false;		
		if (result != SDL_PASS)
		{
			retVal = -1;
			DebugP_log("\r\nMSS B1TCM1 Parity : Failed\r\n");
		}
		else{
			retVal = 0;
			DebugP_log("\r\nMSS B1TCM1 Parity : Completed \r\n");
		}
	}

    return retVal;
}

/*********************************************************************
 * @fn      sdlApp_dplInit
 *
 * @brief   Initialization of DPL
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t sdlApp_dplInit_tcm_parity(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {
        DebugP_log("\r\nError: Init Failed\r\n");
    }

    return ret;
}

/* ECC Function module test */
int32_t Parity_funcTest_tcm_parity(void)
{
    int32_t testResult = 0;

    /*Initializing the DPL*/
    sdlApp_dplInit_tcm_parity();

    /*Execute parity sdl function test*/
    testResult = Parity_sdlFuncTest_tcm_parity();

    return (testResult);
}


/********************************************************************************************
 * 
 * Callback functions
 * 
*********************************************************************************************/
int32_t SDL_ESM_applicationCallbackFunction_tcm_parity(SDL_ESM_Inst esmInstType,
                                           int32_t grpChannel,
                                           int32_t intSrc,
                                           void *arg)
{

    printf("\r\nESM Call back function called : instType 0x%x, " \
                "grpChannel 0x%x, intSrc 0x%x \r\n", 
                esmInstType, grpChannel, intSrc);
    printf("\r\nTake action \r\n");
	
	esmError = true;

    return 0;
}

int32_t SDL_ESM_applicationCallbackFunction_mcan(SDL_ESM_Inst esmInstType,
                                           int32_t grpChannel,
                                           int32_t intSrc,
                                           void *arg)
{

    SDL_ECC_MemType eccmemtype;
    SDL_Ecc_AggrIntrSrc eccIntrSrc;
    SDL_ECC_ErrorInfo_t eccErrorInfo;
    int32_t retVal;
    printf("\r\nESM Call back function called : instType 0x%x, " \
                "grpChannel 0x%x, intSrc 0x%x \r\n",
                esmInstType, grpChannel, intSrc);
    printf("\r\nTake action \n");

    retVal = SDL_ECC_getESMErrorInfo(esmInstType, intSrc, &eccmemtype, &eccIntrSrc);

    /* Any additional customer specific actions can be added here */
    retVal = SDL_ECC_getErrorInfo(eccmemtype, eccIntrSrc, &eccErrorInfo);

    printf("\r\nECC Error Call back function called : eccMemType %d, errorSrc 0x%x, " \
               "ramId %d, bitErrorOffset 0x%04x%04x, bitErrorGroup %d\r\n",
               eccmemtype, eccIntrSrc, eccErrorInfo.memSubType, (uint32_t)(eccErrorInfo.bitErrorOffset >> 32),
               (uint32_t)(eccErrorInfo.bitErrorOffset & 0x00000000FFFFFFFF), eccErrorInfo.bitErrorGroup);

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

int32_t SDL_ESM_applicationCallbackFunction_btcm(SDL_ESM_Inst esmInstType,
                                           int32_t grpChannel,
                                           int32_t intSrc,
                                           void *arg)
{

    SDL_ECC_MemType eccmemtype;
    SDL_Ecc_AggrIntrSrc eccIntrSrc;
    SDL_ECC_ErrorInfo_t eccErrorInfo;
    int32_t retVal;
    printf("\r\nESM Call back function called : instType 0x%x, " \
                "grpChannel 0x%x, intSrc 0x%x \r\n", 
                esmInstType, grpChannel, intSrc);
    printf("\r\n Take action \r\n");

    retVal = SDL_ECC_getESMErrorInfo(esmInstType, intSrc, &eccmemtype, &eccIntrSrc);

    /* Any additional customer specific actions can be added here */
    retVal = SDL_ECC_getErrorInfo(eccmemtype, eccIntrSrc, &eccErrorInfo);

    printf("\r\nECC Error Call back function called : eccMemType %d, errorSrc 0x%x, " \
               "ramId %d, bitErrorOffset 0x%04x%04x, bitErrorGroup %d\r\n",
               eccmemtype, eccIntrSrc, eccErrorInfo.memSubType, (uint32_t)(eccErrorInfo.bitErrorOffset >> 32),
               (uint32_t)(eccErrorInfo.bitErrorOffset & 0x00000000FFFFFFFF), eccErrorInfo.bitErrorGroup);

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

int32_t SDL_ESM_applicationCallbackFunction_atcm0(SDL_ESM_Inst esmInstType,
                                           int32_t grpChannel,
                                           int32_t intSrc,
                                           void *arg)
{

    SDL_ECC_MemType eccmemtype;
    SDL_Ecc_AggrIntrSrc eccIntrSrc;
    SDL_ECC_ErrorInfo_t eccErrorInfo;
    int32_t retVal;
    printf("\r\nESM Call back function called : instType 0x%x, " \
                "grpChannel 0x%x, intSrc 0x%x \r\n",
                esmInstType, grpChannel, intSrc);
    printf("\r\nTake action \r\n");

    retVal = SDL_ECC_getESMErrorInfo(esmInstType, intSrc, &eccmemtype, &eccIntrSrc);

    /* Any additional customer specific actions can be added here */
    retVal = SDL_ECC_getErrorInfo(eccmemtype, eccIntrSrc, &eccErrorInfo);

    printf("\r\nECC Error Call back function called : eccMemType %d, errorSrc 0x%x, " \
               "ramId %d, bitErrorOffset 0x%04x%04x, bitErrorGroup %d\r\n",
               eccmemtype, eccIntrSrc, eccErrorInfo.memSubType, (uint32_t)(eccErrorInfo.bitErrorOffset >> 32),
               (uint32_t)(eccErrorInfo.bitErrorOffset & 0x00000000FFFFFFFF), eccErrorInfo.bitErrorGroup);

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

