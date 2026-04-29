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

/*================================================================

Include Files

==================================================================*/
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include <stddef.h>
#include "ti_drivers_config.h"
#include "ti_drivers_open_close.h"
#include "ti_board_open_close.h"
#include <sdl/include/awr294x/sdlr_intr_dss.h>
#include <sdl/include/awr294x/sdlr_intr_mss.h>
#include <sdl/include/awr294x/sdlr_dss_rcm.h>
#include <sdl/include/awr294x/sdlr_mss_rcm.h>
#include <sdl/include/awr294x/sdlr_soc_ecc_aggr.h>
#include <sdl/include/awr294x/sdlr_intr_esm_mss.h>
#include <sdl/include/awr294x/sdlr_intr_esm_dss.h>
#include <sdl/include/awr294x/sdlr_mss_param_regs.h>
#include <sdl/include/awr294x/sdlr_dss_param_regs.h>
#include <sdl/include/sdl_types.h>
#include <sdl/include/hw_types.h>
#include <sdl/sdl_ecc_bus_safety.h>
#include <sdl/include/awr294x/sdlr_intr_esm_dss.h>
#include <sdl/include/awr294x/sdlr_intr_esm_mss.h>
#include <sdl/esm/sdlr_esm.h>
#include <sdl/esm/v1/sdl_esm.h>
#include <sdl/dpl/sdl_dpl.h>
#include <sdl/sdl_ecc.h>
#include <sdl/mcrc/v0/sdl_mcrc.h>
#include <sdl/mcrc/v0/sdl_ip_mcrc.h>
#include <sdl/sdl_rti.h>
#include <sdl/sdl_dcc.h>
#include <kernel/dpl/DebugP.h>
#include <kernel/dpl/ClockP.h>
#include <kernel/dpl/TimerP.h>
#include <kernel/dpl/SemaphoreP.h>
#include <kernel/dpl/HwiP.h>
#include <kernel/dpl/CacheP.h>
#include <kernel/dpl/AddrTranslateP.h>
#include <kernel/dpl/CycleCounterP.h>
#include <drivers/hw_include/csl_types.h>
#include <drivers/hw_include/awr294x/cslr_intr_mss.h>
#include <drivers/hw_include/cslr_soc.h>
#include <drivers/hw_include/cslr.h>
#include <drivers/soc.h>
#include <drivers/soc/awr294x/soc_rcm.h>
#include <drivers/edma.h>
#include <drivers/mailbox.h>
#include <drivers/crc.h>
#include <drivers/adcbuf.h>

#ifdef SUBSYS_MSS
#include "include/mmwavelink.h"
#include "include/link_test.h"
#include "include/link_test_monitoring.h"
#include "include/mmwavelink_test_common.h"
#include "include/link_testcase_setting.h"
#include "include/link_testcase_config.h"
#endif

/*===========================================================================*/
/*                         Macros                                            */
/*===========================================================================*/
#define BOOT_INFO_REG2              (*(volatile uint32_t*)0x0212063CU)
#define APP_DCC_STR                     "SDL DCC EXAMPLE TEST"
/**< Example Common display string */
#define APP_DCC_MODULE_INST             (SDL_DCC_INST_MSS_DCCA)
/**< Instance of DCC. While changing the instance, ensure update clock sources*/
#define APP_DCC_MODE                    (SDL_DCC_MODE_CONTINUOUS)
/**< One Shot mode, Stop counting when Counter 1, reaches 0. */
#define APP_DCC_SRC0_MAX_VAL            (0xFFFFFU)
/**< Maximum value that can be held in the COUNT0 register (ref clock) */
#define APP_DCC_SRC0_VALID_MAX_VAL      (0x0FFFFU)
/**< Maximum value that can be held in the VALID0 register (ref clock) */
#define APP_DCC_SRC1_MAX_VAL            (0xFFFFFU)
/**< Maximum value that can be held in the COUNT1 register (test clock) */

/* Defines that control the clock inputs to DCC and allowed variance */
#define APP_DCC_REF_CLOCK_SRC_0         (SDL_DCC_CLK0_SRC_CLOCK0_0)
#define APP_DCC_TEST_CLOCK_SRC_1        (SDL_DCC_CLK1_SRC_CLOCKSRC5)

#define APP_DCC_TEST_CLOCK_SRC_1_DRIFT  (2U)
/**< Allowed drift in percentage (+/-) */

#if defined (R5F_INPUTS)
#define APP_DCC_MSS_TEST_CLOCK_SRC_1_HIGHER (SDL_DCC_CLK1_SRC_CLOCKSRC4) /* MSS_RTIA(200MHZ) */
#endif
#if defined (C66_INPUTS)
#define APP_DCC_DSS_TEST_CLOCK_SRC_1_HIGHER (SDL_DCC_CLK1_SRC_CLOCKSRC3) /* DSS_RTIA(200MHZ)  */
#endif
/**< Clock source for Counter 1, expected to be higher than
        APP_DCC_TEST_CLOCK_SRC_1, in this example to simulate an error*/
#define DCC_NO_INTERRUPT            (0u)
#define DCC_INTERRUPT               (1u)

#define ESM_ERROR_GROUP_1    1U
#define ESM_ERROR_GROUP_2    2U
#define ESM_ERROR_GROUP_3    3U

#define  DCCA_MSS_ESM_ERROR  SDL_ESMG1_DCCA_ERR
#define  DCCB_MSS_ESM_ERROR  SDL_ESMG1_DCCB_ERR
#define  DCCC_MSS_ESM_ERROR  SDL_ESMG1_DCCC_ERR
#define  DCCD_MSS_ESM_ERROR  SDL_ESMG1_DCCD_ERR

#define  DCCA_DSS_ESM_ERROR  SDL_DSS_ESMG2_DSS_DCCA_ERR
#define  DCCB_DSS_ESM_ERROR  SDL_DSS_ESMG2_DSS_DCCB_ERR

#define SDL_ECC_BUS_SAFETY_TIMEOUT    (0x10000U)
#define SDL_APP_NOT_RUN               (-(int32_t) (2))
#define SDL_APP_FAILED                (-(int32_t) (1))
#define SDL_APP_PASS                  ((int32_t) (0))
#define NUM_USE_CASES                   (0x9U)

#define SDL_APP_TEST_NOT_RUN        (-(int32_t) (2))
#define SDL_APP_TEST_FAILED         (-(int32_t) (1))
#define SDL_APP_TEST_PASS           ( (int32_t) (0))

/* Value for A count*/
#define EDMA_TEST_A_COUNT_BUS            (4U)
/* Value for B count */
#define EDMA_TEST_B_COUNT_BUS             (1U)
/* Value for C count */
#define EDMA_TEST_C_COUNT_BUS             (1U)
/* Event queue to be used  */
#define EDMA_TEST_EVT_QUEUE_NO        (0U)

#define SDL_INTR_GROUP_NUM            (1U)
#define SDL_INTR_GROUP2_NUM           (2U)
#define SDL_INTR_PRIORITY_LVL_LOW     (0U)
#define SDL_INTR_PRIORITY_LVL_HIGH    (1U)
#define SDL_ENABLE_ERR_PIN            (1U)
/**
 * Buffers (src and dest) are needed for mem-2-mem data transfers.
 * This define is for the MAXIMUM size and hence the maximum data
 * which could be transferred using the sample test cases below.
 */
#define EDMA_TEST_BUFFER_SIZE_BUS         (EDMA_TEST_A_COUNT_BUS * EDMA_TEST_B_COUNT_BUS * EDMA_TEST_C_COUNT_BUS)

#if !defined(ECC_BUS_SAFETY_H)
#define ECC_BUS_SAFETY_H
#endif
#define SDL_ECC_BUS_SAFETY_DSS_MDO_FIFO        41U
#define CPSW_NC_BASE 0x20000U
#define CPSW_ALE_BASE 0x1E000U
#define CPSW_ENET_BASE 0x2000U

/* Test Memory */
#define NON_CPU_RX_BUFFER_DESC    0xC0280000U
#define RX_BUFFER_DESC            0x10280000U
#define NON_CPU_TX_BUFFER_DESC    0xC0280100U
#define TX_BUFFER_DESC            0x10280100U
#define MEMORY_RX_BUFFER          0x10280200U
#define MEMORY_TX_BUFFER          0x10280700U

#define SS_C0_TH_En             (0x00000084UL)
#define SS_C0_FH_En             (0x00000088UL)
#define CPSW_Control            (0x00000004UL)
#define CPSW_Stat_Port_En       (0x00000014UL)
#define CPPI_P0_Flow_ID_Offset  (0x00001008UL)
#define CPPI_P0_Rx_Maxlen       (0x00001024UL)
#define ALE_CONTROL             (0x00000008UL)
#define ALE_TBLCTL              (0x00000020UL)
#define ALE_TBLW2               (0x00000034UL)
#define ALE_TBLW1               (0x00000038UL)
#define ALE_TBLW0               (0x0000003cUL)
#define ALE_PORTCTL             (0x00000040UL)
#define Enet_Pn_Mac_Control     (0x00000330UL)
#define Enet_Pn_Mac_Status      (0x00000334UL)
#define Enet_Pn_Mac_Soft_Reset  (0x00000338UL)
#define Enet_Pn_Rx_Maxlen       (0x00000024UL)
#define CPDMA_EOI_Vector        (0x00014094UL)
#define CPDMA_FH0_HDP           (0x00014200UL)
#define CPDMA_TH0_HDP           (0x00014220UL)
#define CPDMA_FH0_CP            (0x00014240UL)
#define CPDMA_TH0_CP            (0x00014260UL)
#define CPDMA_TH_IntMask_Set    (0x000140a8UL)
#define CPDMA_TH_Buffer_Offset  (0x00014028UL)
#define CPDMA_FH_IntMask_Set    (0x00014088UL)
#define CPDMA_FH_Control        (0x00014004UL)
#define CPDMA_TH_Control        (0x00014014UL)
#define CPDMA_FH_IntStat_Masked (0x00014084UL)
#define CPDMA_TH_IntStat_Masked (0x000140a4UL)

#define DATA_BYTES                       (256) /* Number of data bytes */
#define PSI_WORDS                          (0) /* Number of protocol-specific words*/
#define DESC_BUFSIZE                    (2048) /* Max packet size*/

#define UWORD32 uint32_t

/* This macro shows how many ESM events are configured*/
#define SDL_ESM_MSS_MAX_EXAMPLE                (2u)
#define SDL_ESM_DSS_MAX_EXAMPLE                (3u)

#define SDL_INTR_GROUP_NUM_1                        (1U)
#define SDL_INTR_PRIORITY_LVL_LOW                   (0U)
#define SDL_INTR_PRIORITY_LVL_HIGH                  (1U)
#define SDL_ENABLE_ERR_PIN                          (1U)
/* PARAM Registers */
/* MSS */
#define SDL_MSS_TPCCA_PARAM_REG1					(SDL_MSS_PARAM_REG_A_SET0 + 0x20U)
#define SDL_MSS_TPCCB_PARAM_REG1					(SDL_MSS_PARAM_REG_B_SET0 + 0x20U)
/*DSS */
#define SDL_DSS_TPCCA_PARAM_REG1					(SDL_DSS_PARAM_REG_A_SET0 + 0x20U)
#define SDL_DSS_TPCCB_PARAM_REG1					(SDL_DSS_PARAM_REG_B_SET0 + 0x20U)
#define SDL_DSS_TPCCC_PARAM_REG1					(SDL_DSS_PARAM_REG_C_SET0 + 0x20U)
/* value to write into param register */
#define PARAMSET_VAL_1					(0x7U)
/* Enable testmode and parity in TPCC_PARITY_CTRL register */ 
#define PARITY_MSS_A_ENABLE    0x11u
#define PARITY_MSS_B_ENABLE    0x1100u
#define PARITY_DSS_ENABLE      0x3u

#define MCRC_DEF_WATCHDOG_PRELOAD        ((uint32_t) 0U)
#define MCRC_DEF_BLOCK_PRELOAD           ((uint32_t) 0U)
#define MCRC_DEF_INTR_MASK               ((uint32_t)0x1U)


#if defined (R5F_INPUTS)
#define MCRC_INSTANCE       MSS_MCRC
#define MCRC_DMCH_VALUE0    EDMA_MSS_TPCC_A_EVT_MCRC_DMA_REQ0
#define MCRC_DMCH_VALUE1    EDMA_MSS_TPCC_A_EVT_MCRC_DMA_REQ1
#endif

#if defined (C66_INPUTS)
#define MCRC_INSTANCE       DSS_MCRC
#define MCRC_DMCH_VALUE0    EDMA_DSS_TPCC_A_EVT_MCRC_DMA_REQ0
#define MCRC_DMCH_VALUE1    EDMA_DSS_TPCC_A_EVT_MCRC_DMA_REQ1
#endif


/* Value for A count*/
#define EDMA_TEST_A_COUNT_MCRC          (8U)
/* Value for B count */
#define EDMA_TEST_B_COUNT_MCRC           (1U)
/* Value for C count */
#define EDMA_TEST_C_COUNT_MCRC           (1U)
/* Event queue to be used  */
#define EDMA_TEST_EVT_QUEUE_NO_CRC      (0U)

#define MCRC_APP_USER_DATA_SIZE              ((uint32_t)1000U)
#define MCRC_APP_CRC_SIGN_SIZE               ((uint32_t)8)
#define MCRC_APP_CRC_PATTERN_SIZE            (4U)
#define MCRC_APP_CRC_PATTERN_CNT             ((uint32_t)(MCRC_APP_USER_DATA_SIZE / MCRC_APP_CRC_PATTERN_SIZE))
#define MCRC_APP_CRC_SECT_CNT                (1U)
#define MCRC_USECASES	                     (2U)

#if !defined(SDL_RTI_TEST_H)
#define SDL_RTI_TEST_H
#endif

#if !defined(AWR294X)
#define RTI_WDT_TIMEOUT     (10000U)
#else
#define RTI_WDT_TIMEOUT     (100U)
#endif

#define SOC_MODULES_END     (0xFFFFFFFFu)
#if defined (R5F_INPUTS)
#define SDL_INSTANCE_ESM0 SDL_ESM_INST_MSS_ESM
#elif defined (C66_INPUTS)
#define SDL_INSTANCE_ESM0 SDL_ESM_INST_DSS_ESM
#endif

#define RTI_CLOCK_SOURCE_32KHZ_FREQ_KHZ        (32U)
#define RTI_CLOCK_SOURCE_200MHZ_FREQ_KHZ       (200000U)
/**< RTI Clock Source Selection */
#define RTI_NO_INTERRUPT                       (0U)
#define RTI_CPU_INTERRUPT                      (1U)
#define RTI_ESM_INTRPT                         (2U)



#define MCU_ESM_RTI0_INTR                   ESMG2_WDT_NMI_REQ


#define SDL_MCU_CTRL_MMR_CFG0_MCU_RTI1_CLKSEL_CLK_SEL_MASK                  (0x00000007U)

#define SDL_MCU_CTRL_MMR0_CFG0_BASE                                         (0x4500000UL)
#define SDL_MCU_CTRL_MMR_CFG0_MCU_RTI0_CLKSEL                               (0x00008180U)
#define SDL_MCU_CTRL_MMR_CFG0_MCU_RTI0_CLKSEL_CLK_SEL_MASK                  (0x00000007U)
#define SDL_MCU_CTRL_MMR_CFG0_MCU_RTI0_CLKSEL_CLK_SEL_SHIFT                 (0x00000000U)

#define SDL_MCU_CTRL_MMR_CFG0_MCU_RTI1_CLKSEL                               (0x00008184U)
#define SDL_MCU_CTRL_MMR_CFG0_MCU_RTI1_CLKSEL_CLK_SEL_SHIFT                 (0x00000000U)
#define SDL_MCU_CTRL_MMR_CFG0_MCU_RTI1_CLKSEL_CLK_SEL_MAX                   (0x00000007U)

#define SDLR_MCU_R5FSS0_CORE0_INTR_MCU_RTI0_INTR_WWD_0                      (42U)
#define SDLR_MCU_R5FSS0_CORE0_INTR_MCU_ESM0_ESM_INT_HI_LVL_0                (49U)
#define SDLR_MCU_R5FSS0_CORE0_INTR_MCU_RTI1_INTR_WWD_0                      (43U)

#define RTI_DWD_MIN_PRELOAD_VAL             (0x1FFFU)
#define RTI_NO_INTERRUPT                        (0U)

#if defined (R5F_INPUTS)
#define SDL_ESM0_INSTANCE                                        SDL_ESM_INST_MSS_ESM
/* C66 Core for AM273x & AWR294x */
#elif defined (C66_INPUTS)
#define SDL_ESM0_INSTANCE                                       SDL_ESM_INST_DSS_ESM
#endif

#if defined (R5F_INPUTS)
#define SDL_INSTANCE_RTI    SDL_INSTANCE_MSS_WDT
#define SDL_WDT_BASE        SDL_MSS_WDT_U_BASE
#define SDL_ESM_U_BASE      SDL_MSS_ESM_U_BASE
#endif

#if defined (C66_INPUTS)
#define SDL_INSTANCE_RTI    SDL_INSTANCE_DSS_WDT
#define SDL_WDT_BASE        SDL_DSS_WDT_U_BASE
#define SDL_ESM_U_BASE      SDL_DSS_ESM_U_BASE
#endif

#define NUM_HWI_OBJS  256

/*===========================================================================*/
/*                         Global Variables                                  */
/*===========================================================================*/

volatile uint32_t* BOOT_INFO_REG1 = (volatile uint32_t*)0x02120638U;
#ifdef SUBSYS_MSS
extern rlFrameCfg_t  frameCfg;
/*Counter for number of chirps*/
volatile uint32_t gLinkChirpCnt = 0U;
/*Counter for number of frames*/
volatile uint32_t gLinkFrameCnt = 0U;
#endif

/* EDMA variables */
uint32_t            *srcBuffPtr, *dstBuffPtr;
EDMACCPaRAMEntry   edmaParam1, edmaParam2;

/* The source buffer used for transfer */
static uint32_t gEdmaTestSrcBuff_BUS[EDMA_TEST_BUFFER_SIZE_BUS] __attribute__((aligned(CacheP_CACHELINE_ALIGNMENT)))= {0x12345678U,0x1234567U};
/* The destination buffer used for transfer */
static uint32_t gEdmaTestDstBuff_BUS[EDMA_TEST_BUFFER_SIZE_BUS] __attribute__((aligned(CacheP_CACHELINE_ALIGNMENT)));

/* TX AND RX DESCRIPTORS */
unsigned char CppiRxPkt0 [] = {0x00,0x00,0x00,0x00,0x00,0x02,0x28,0xC0,0x04,0x04,0x00,0x00,0x00,0x00,0x00,0x20}; /* MEMORY_RX_BUFFER */
unsigned char CppiTxPkt0 [] = {0x00,0x00,0x00,0x00,0x00,0x07,0x28,0xC0,0x00,0x04,0x00,0x00,0x00,0x04,0x11,0xe0}; /* MEMORY_TX_BUFFER */

unsigned char TxBufferData0 [] = {

 0x52,0x4c,0x94,0x9d,0xc8,0x9f,0x0d,0x03,0x20,0x7e,0x69,0x6e,0x82,0x3e,0xfc,0xe3,
 0xe3,0x3c,0x31,0xef,0x2b,0x9f,0xae,0xed,0x36,0x92,0xc5,0x00,0xc5,0xfc,0x55,0xdc,
 0x6f,0xe7,0x17,0x9b,0x5c,0x67,0xf5,0x56,0x38,0x21,0x1c,0x61,0xbd,0xcb,0xec,0xd8,
 0xb4,0x39,0x4e,0xba,0xd9,0x63,0x4b,0x3f,0x27,0x59,0x0b,0xe9,0xb8,0xaa,0x2c,0x90,
 0xa5,0x3f,0x74,0x5f,0xb3,0xdd,0xb0,0x62,0x17,0xfb,0x0e,0xde,0x12,0x51,0xfe,0x4a,
 0x0a,0xb0,0x8f,0xf4,0xa3,0x56,0xaa,0x2e,0x63,0xf1,0x2c,0xb5,0xf5,0x3f,0x94,0x58,
 0x62,0x9e,0xfb,0xc1,0xb4,0x95,0xe2,0xae,0xfe,0xbb,0x5d,0x14,0x23,0x2c,0xe2,0xb0,
 0xa1,0x9d,0x72,0xcf,0xaf,0x35,0x83,0x62,0xf3,0x67,0x0f,0x51,0x02,0x6c,0xc1,0x15,
 0xda,0x13,0x0d,0x79,0x15,0x7d,0xd0,0x45,0xb0,0x3f,0x7e,0x74,0x26,0x18,0x56,0x51,
 0x3d,0xd8,0xba,0x1c,0xe5,0x9a,0xb2,0xd6,0x84,0xb6,0xd0,0x2a,0x24,0x82,0x76,0x2a,
 0x37,0x8e,0xdb,0x0b,0x31,0x07,0x68,0x84,0xf6,0xa4,0x2a,0x2e,0x43,0x30,0x9d,0x96,
 0xae,0x14,0xd6,0x5d,0x93,0xb5,0x60,0xe1,0x2c,0xda,0x87,0x8a,0x70,0xac,0xbc,0x51,
 0xeb,0x79,0x19,0xb5,0x61,0x3b,0x23,0xae,0xf1,0x77,0xe0,0x8a,0xe1,0x6a,0x26,0xad,
 0xa6,0xf6,0xf2,0x92,0xef,0x11,0x2e,0x6d,0x60,0x5a,0x39,0x74,0x30,0x1a,0xfc,0x2b,
 0xba,0x63,0x59,0xdd,0xd2,0x4a,0xa5,0xb0,0xf2,0xd4,0x7c,0x3b,0x8d,0x15,0xb7,0xde,
 0x9f,0x97,0xf6,0x76,0x4f,0xe4,0xad,0xa0,0xe2,0xa9,0x29,0x65,0x0a,0x78,0x61,0xde,
 0xff,0xbe,0x6c,0xa0,0x55,0xc7,0x82,0x55,0xd6,0x57,0x47,0x2e,0x63,0xb1,0xb2,0x77,
 0x3c,0xd8,0x7a,0x3f,0xc8,0x75,0xba,0xb7,0xc9,0x4c,0x90,0xc4,0x0f,0xa4,0xd0,0xe7,
 0x6d,0xe6,0x20,0xc4,0xfa,0x14,0xde,0x4e,0x43,0x87,0x77,0x02,0xb6,0x78,0x33,0xf1,
 0x51,0xd7,0x60,0xdb,0x2b,0x3a,0x6a,0x23,0x3f,0x96,0xc8,0xd5,0x54,0x21,0x8d,0xd6,
 0x41,0x64,0x46,0xc1,0x02,0x8a,0x3c,0xdd,0xa0,0xbc,0x11,0x97,0x21,0x87,0x84,0xaf,
 0xb9,0xfe,0x1a,0x69,0x11,0x1c,0xc4,0x55,0x8a,0xe0,0x7b,0x05,0x49,0x0d,0x51,0x65,
 0x6a,0x2e,0xe2,0xf2,0x64,0xa0,0x7f,0x0e,0x29,0x91,0xfd,0xc5,0x08,0xb2,0x7c,0x87,
 0x3a,0x83,0x8a,0xf4,0xc2,0xa0,0x1d,0xe8,0xed,0x49,0x88,0xe6,0x7d,0x18,0x7c,0x5f,
 0x24,0xdd,0x36,0x94,0xc4,0x34,0x69,0x8b,0xb6,0x6a,0x76,0xf5,0x7f,0x22,0x9d,0x38,
 0x01,0x8a,0x88,0x62,0x65,0x98,0x40,0x70,0x06,0x03,0xfd,0x28,0xc3,0xa9,0xe5,0xff,
 0x80,0x88,0xb6,0x9a,0x32,0xef,0xa0,0xf7,0x36,0x97,0xe9,0x4c,0x74,0x73,0x8d,0x57,
 0x75,0x03,0x5c,0x2f,0x10,0x3b,0xec,0xdd,0x0e,0xe8,0x71,0x64,0x83,0x76,0xae,0x50,
 0x57,0x5d,0x5b,0x47,0x4c,0xcc,0x73,0x97,0x3f,0xb8,0x98,0xc1,0x52,0x6d,0xa9,0x6f,
 0xb5,0x8a,0x70,0x5d,0x44,0xa8,0x3d,0x89,0xcc,0x0e,0xf7,0xe3,0xb2,0x83,0x49,0x55,
 0x99,0x70,0x37,0x1c,0x75,0xeb,0x73,0x8f,0xc2,0xaa,0x67,0xa3,0x06,0x7d,0x5f,0xce,
 0xfd,0xf0,0xc0,0xc0,0x89,0x7d,0x45,0x72,0x6f,0x2e,0x57,0x26,0x62,0x95,0xe1,0x49,
 0x4c,0x09,0x88,0x36,0x82,0xde,0x35,0x41,0x22,0xca,0x7e,0x91,0x3e,0x50,0xba,0x24,
 0xf7,0xfc,0x09,0x99,0x62,0x2a,0xb8,0x34,0x93,0x19,0x79,0x07,0xdf,0xb8,0xde,0xc8,
 0xf9,0xb3,0xbe,0x50,0x15,0x75,0x48,0xc1,0xa0,0x43,0x72,0x15,0x87,0x51,0xc6,0xaf,
 0x49,0x9b,0x97,0x8b,0xfe,0x65,0xf3,0x22,0xa5,0xe1,0x37,0xe5,0x62,0xfc,0xa7,0x51,
 0xe9,0xd4,0x89,0x20,0x91,0x0e,0x61,0x12,0x0f,0x03,0xc6,0xb0,0xb6,0x15,0x90,0x69,
 0x96,0xb8,0xcb,0x66,0xed,0xa5,0xb2,0x66,0xa2,0x7c,0x2a,0x56,0xed,0xb6,0xd2,0x4e,
 0x72,0x2e,0xdb,0x50,0x2f,0xd2,0x06,0x45,0x01,0xd2,0x81,0xce,0xdc,0xae,0x15,0xf2,
 0xb2,0x31,0x7a,0x4d,0xba,0x86,0xc8,0x2d,0x86,0x71,0x01,0xb7,0x69,0x15,0x37,0x90,
 0x12,0x40,0x12,0x4c,0xd3,0xba,0xd2,0x34,0x18,0x9b,0x78,0xaf,0xdc,0xa0,0x5e,0xfe,
 0xe1,0x11,0x0f,0xfc,0x99,0xa6,0xd7,0x12,0xd4,0xd2,0x00,0x79,0x7f,0xad,0x42,0x66,
 0xb9,0x92,0x38,0xce,0x09,0xb7,0x7e,0xb2,0xca,0x15,0x4f,0xac,0xf9,0x11,0xbc,0x6d,
 0xdf,0xb4,0xd6,0x36,0x30,0xea,0x5d,0x4a,0x70,0x37,0x55,0x79,0x7c,0x9b,0x25,0x0e,
 0x3d,0xc5,0x5a,0x0a,0x98,0x46,0x01,0xa5,0x22,0x72,0xcf,0x5d,0x92,0x61,0xd8,0x92,
 0xe6,0xc9,0x6f,0x31,0x1d,0x12,0xfa,0xf3,0xb3,0x16,0xf6,0x5d,0x0c,0xe0,0x3f,0x41,
 0x66,0x91,0xb5,0x30,0xad,0x7f,0xaf,0x6b,0xdc,0xbb,0x4b,0xc2,0x8a,0x80,0x9f,0xf7,
 0xbb,0x27,0xa6,0x65,0xfd,0x8f,0xa5,0x99,0xe8,0x97,0x2c,0x26,0xd0,0xb6,0x68,0x6d,
 0x3b,0xca,0x2d,0x97,0x62,0xa0,0xf8,0xff,0xc3,0x21,0x2c,0xc5,0x47,0x41,0xae,0x1c,
 0x6a,0xfc,0x41,0x9a,0x16,0xdb,0x95,0xb8,0x0d,0x86,0x24,0x8e,0x1e,0x24,0xc1,0xc9,
 0x67,0x99,0x8a,0x73,0x8c,0xcd,0x55,0x28,0xe0,0x15,0xe7,0x64,0x03,0x27,0x9c,0xfb,
 0x31,0x91,0xf0,0x54,0xfe,0xb5,0xf7,0xca,0x57,0x65,0x01,0x4b,0x0e,0xda,0x41,0xf2,
 0x32,0x89,0xae,0xa7,0x53,0xae,0x97,0xa8,0x49,0xb1,0x55,0x33,0xef,0x43,0x47,0x41,
 0x34,0xd2,0x61,0x74,0x02,0xee,0xcf,0xab,0x09,0xda,0x99,0xd0,0xd5,0x94,0x64,0x75,
 0x2b,0x3a,0xa5,0xcf,0x2e,0x2b,0x0c,0xbd,0x63,0xcd,0x74,0xf7,0x2a,0xe6,0x08,0xad,
 0x98,0xe8,0x34,0x31,0x84,0xeb,0x39,0x44,0xef,0xdb,0x2f,0x57,0xbf,0x9b,0xfe,0x45,
 0x1a,0x20,0xc3,0x05,0x13,0x17,0x89,0x60,0x6c,0xab,0xb8,0x7d,0x79,0x11,0xb5,0xf3,
 0xa8,0x7d,0x52,0xb1,0xcf,0x7d,0x84,0x50,0x48,0x7d,0x31,0x5b,0x17,0xdf,0x19,0x8e,
 0xd3,0x43,0x1e,0xd0,0x78,0x69,0x09,0x0d,0x84,0x08,0x46,0x08,0x2f,0xed,0x6a,0xd7,
 0xd1,0xf9,0xdc,0x50,0xd8,0x0c,0xd9,0x64,0x9a,0x32,0x7e,0x6e,0xa2,0xdd,0xe3,0x6e,
 0x1d,0x82,0xfb,0x7d,0x69,0x3f,0xdb,0x2e,0xea,0x73,0x15,0xd9,0x22,0xcd,0x9e,0x71,
 0xe8,0x93,0x7c,0xe0,0xd6,0x6f,0x77,0x94,0x0c,0x66,0x69,0x93,0xb9,0xe3,0xc7,0x01,
 0x2c,0x60,0x14,0x1c,0xe2,0xc1,0xf3,0x3f,0x71,0xe4,0xa0,0xd8,0x9a,0x79,0x65,0xb2,
 0xe7,0x52,0x5f,0x4f,0xac,0xbb,0xcd,0xd2,0x31,0x7f,0xa4,0xc8,0xd4,0x95,0x70,0x41

};

unsigned char ExpBufferData0 [] = {

 0xFF,0x4c,0x94,0x9d,0xc8,0x9f,0x0d,0x03,0x20,0x7e,0x69,0x6e,0x82,0x3e,0xfc,0xe3,
 0xe3,0x3c,0x31,0xef,0x2b,0x9f,0xae,0xed,0x36,0x92,0xc5,0x00,0xc5,0xfc,0x55,0xdc,
 0x6f,0xe7,0x17,0x9b,0x5c,0x67,0xf5,0x56,0x38,0x21,0x1c,0x61,0xbd,0xcb,0xec,0xd8,
 0xb4,0x39,0x4e,0xba,0xd9,0x63,0x4b,0x3f,0x27,0x59,0x0b,0xe9,0xb8,0xaa,0x2c,0x90,
 0xa5,0x3f,0x74,0x5f,0xb3,0xdd,0xb0,0x62,0x17,0xfb,0x0e,0xde,0x12,0x51,0xfe,0x4a,
 0x0a,0xb0,0x8f,0xf4,0xa3,0x56,0xaa,0x2e,0x63,0xf1,0x2c,0xb5,0xf5,0x3f,0x94,0x58,
 0x62,0x9e,0xfb,0xc1,0xb4,0x95,0xe2,0xae,0xfe,0xbb,0x5d,0x14,0x23,0x2c,0xe2,0xb0,
 0xa1,0x9d,0x72,0xcf,0xaf,0x35,0x83,0x62,0xf3,0x67,0x0f,0x51,0x02,0x6c,0xc1,0x15,
 0xda,0x13,0x0d,0x79,0x15,0x7d,0xd0,0x45,0xb0,0x3f,0x7e,0x74,0x26,0x18,0x56,0x51,
 0x3d,0xd8,0xba,0x1c,0xe5,0x9a,0xb2,0xd6,0x84,0xb6,0xd0,0x2a,0x24,0x82,0x76,0x2a,
 0x37,0x8e,0xdb,0x0b,0x31,0x07,0x68,0x84,0xf6,0xa4,0x2a,0x2e,0x43,0x30,0x9d,0x96,
 0xae,0x14,0xd6,0x5d,0x93,0xb5,0x60,0xe1,0x2c,0xda,0x87,0x8a,0x70,0xac,0xbc,0x51,
 0xeb,0x79,0x19,0xb5,0x61,0x3b,0x23,0xae,0xf1,0x77,0xe0,0x8a,0xe1,0x6a,0x26,0xad,
 0xa6,0xf6,0xf2,0x92,0xef,0x11,0x2e,0x6d,0x60,0x5a,0x39,0x74,0x30,0x1a,0xfc,0x2b,
 0xba,0x63,0x59,0xdd,0xd2,0x4a,0xa5,0xb0,0xf2,0xd4,0x7c,0x3b,0x8d,0x15,0xb7,0xde,
 0x9f,0x97,0xf6,0x76,0x4f,0xe4,0xad,0xa0,0xe2,0xa9,0x29,0x65,0x0a,0x78,0x61,0xde,
 0xff,0xbe,0x6c,0xa0,0x55,0xc7,0x82,0x55,0xd6,0x57,0x47,0x2e,0x63,0xb1,0xb2,0x77,
 0x3c,0xd8,0x7a,0x3f,0xc8,0x75,0xba,0xb7,0xc9,0x4c,0x90,0xc4,0x0f,0xa4,0xd0,0xe7,
 0x6d,0xe6,0x20,0xc4,0xfa,0x14,0xde,0x4e,0x43,0x87,0x77,0x02,0xb6,0x78,0x33,0xf1,
 0x51,0xd7,0x60,0xdb,0x2b,0x3a,0x6a,0x23,0x3f,0x96,0xc8,0xd5,0x54,0x21,0x8d,0xd6,
 0x41,0x64,0x46,0xc1,0x02,0x8a,0x3c,0xdd,0xa0,0xbc,0x11,0x97,0x21,0x87,0x84,0xaf,
 0xb9,0xfe,0x1a,0x69,0x11,0x1c,0xc4,0x55,0x8a,0xe0,0x7b,0x05,0x49,0x0d,0x51,0x65,
 0x6a,0x2e,0xe2,0xf2,0x64,0xa0,0x7f,0x0e,0x29,0x91,0xfd,0xc5,0x08,0xb2,0x7c,0x87,
 0x3a,0x83,0x8a,0xf4,0xc2,0xa0,0x1d,0xe8,0xed,0x49,0x88,0xe6,0x7d,0x18,0x7c,0x5f,
 0x24,0xdd,0x36,0x94,0xc4,0x34,0x69,0x8b,0xb6,0x6a,0x76,0xf5,0x7f,0x22,0x9d,0x38,
 0x01,0x8a,0x88,0x62,0x65,0x98,0x40,0x70,0x06,0x03,0xfd,0x28,0xc3,0xa9,0xe5,0xff,
 0x80,0x88,0xb6,0x9a,0x32,0xef,0xa0,0xf7,0x36,0x97,0xe9,0x4c,0x74,0x73,0x8d,0x57,
 0x75,0x03,0x5c,0x2f,0x10,0x3b,0xec,0xdd,0x0e,0xe8,0x71,0x64,0x83,0x76,0xae,0x50,
 0x57,0x5d,0x5b,0x47,0x4c,0xcc,0x73,0x97,0x3f,0xb8,0x98,0xc1,0x52,0x6d,0xa9,0x6f,
 0xb5,0x8a,0x70,0x5d,0x44,0xa8,0x3d,0x89,0xcc,0x0e,0xf7,0xe3,0xb2,0x83,0x49,0x55,
 0x99,0x70,0x37,0x1c,0x75,0xeb,0x73,0x8f,0xc2,0xaa,0x67,0xa3,0x06,0x7d,0x5f,0xce,
 0xfd,0xf0,0xc0,0xc0,0x89,0x7d,0x45,0x72,0x6f,0x2e,0x57,0x26,0x62,0x95,0xe1,0x49,
 0x4c,0x09,0x88,0x36,0x82,0xde,0x35,0x41,0x22,0xca,0x7e,0x91,0x3e,0x50,0xba,0x24,
 0xf7,0xfc,0x09,0x99,0x62,0x2a,0xb8,0x34,0x93,0x19,0x79,0x07,0xdf,0xb8,0xde,0xc8,
 0xf9,0xb3,0xbe,0x50,0x15,0x75,0x48,0xc1,0xa0,0x43,0x72,0x15,0x87,0x51,0xc6,0xaf,
 0x49,0x9b,0x97,0x8b,0xfe,0x65,0xf3,0x22,0xa5,0xe1,0x37,0xe5,0x62,0xfc,0xa7,0x51,
 0xe9,0xd4,0x89,0x20,0x91,0x0e,0x61,0x12,0x0f,0x03,0xc6,0xb0,0xb6,0x15,0x90,0x69,
 0x96,0xb8,0xcb,0x66,0xed,0xa5,0xb2,0x66,0xa2,0x7c,0x2a,0x56,0xed,0xb6,0xd2,0x4e,
 0x72,0x2e,0xdb,0x50,0x2f,0xd2,0x06,0x45,0x01,0xd2,0x81,0xce,0xdc,0xae,0x15,0xf2,
 0xb2,0x31,0x7a,0x4d,0xba,0x86,0xc8,0x2d,0x86,0x71,0x01,0xb7,0x69,0x15,0x37,0x90,
 0x12,0x40,0x12,0x4c,0xd3,0xba,0xd2,0x34,0x18,0x9b,0x78,0xaf,0xdc,0xa0,0x5e,0xfe,
 0xe1,0x11,0x0f,0xfc,0x99,0xa6,0xd7,0x12,0xd4,0xd2,0x00,0x79,0x7f,0xad,0x42,0x66,
 0xb9,0x92,0x38,0xce,0x09,0xb7,0x7e,0xb2,0xca,0x15,0x4f,0xac,0xf9,0x11,0xbc,0x6d,
 0xdf,0xb4,0xd6,0x36,0x30,0xea,0x5d,0x4a,0x70,0x37,0x55,0x79,0x7c,0x9b,0x25,0x0e,
 0x3d,0xc5,0x5a,0x0a,0x98,0x46,0x01,0xa5,0x22,0x72,0xcf,0x5d,0x92,0x61,0xd8,0x92,
 0xe6,0xc9,0x6f,0x31,0x1d,0x12,0xfa,0xf3,0xb3,0x16,0xf6,0x5d,0x0c,0xe0,0x3f,0x41,
 0x66,0x91,0xb5,0x30,0xad,0x7f,0xaf,0x6b,0xdc,0xbb,0x4b,0xc2,0x8a,0x80,0x9f,0xf7,
 0xbb,0x27,0xa6,0x65,0xfd,0x8f,0xa5,0x99,0xe8,0x97,0x2c,0x26,0xd0,0xb6,0x68,0x6d,
 0x3b,0xca,0x2d,0x97,0x62,0xa0,0xf8,0xff,0xc3,0x21,0x2c,0xc5,0x47,0x41,0xae,0x1c,
 0x6a,0xfc,0x41,0x9a,0x16,0xdb,0x95,0xb8,0x0d,0x86,0x24,0x8e,0x1e,0x24,0xc1,0xc9,
 0x67,0x99,0x8a,0x73,0x8c,0xcd,0x55,0x28,0xe0,0x15,0xe7,0x64,0x03,0x27,0x9c,0xfb,
 0x31,0x91,0xf0,0x54,0xfe,0xb5,0xf7,0xca,0x57,0x65,0x01,0x4b,0x0e,0xda,0x41,0xf2,
 0x32,0x89,0xae,0xa7,0x53,0xae,0x97,0xa8,0x49,0xb1,0x55,0x33,0xef,0x43,0x47,0x41,
 0x34,0xd2,0x61,0x74,0x02,0xee,0xcf,0xab,0x09,0xda,0x99,0xd0,0xd5,0x94,0x64,0x75,
 0x2b,0x3a,0xa5,0xcf,0x2e,0x2b,0x0c,0xbd,0x63,0xcd,0x74,0xf7,0x2a,0xe6,0x08,0xad,
 0x98,0xe8,0x34,0x31,0x84,0xeb,0x39,0x44,0xef,0xdb,0x2f,0x57,0xbf,0x9b,0xfe,0x45,
 0x1a,0x20,0xc3,0x05,0x13,0x17,0x89,0x60,0x6c,0xab,0xb8,0x7d,0x79,0x11,0xb5,0xf3,
 0xa8,0x7d,0x52,0xb1,0xcf,0x7d,0x84,0x50,0x48,0x7d,0x31,0x5b,0x17,0xdf,0x19,0x8e,
 0xd3,0x43,0x1e,0xd0,0x78,0x69,0x09,0x0d,0x84,0x08,0x46,0x08,0x2f,0xed,0x6a,0xd7,
 0xd1,0xf9,0xdc,0x50,0xd8,0x0c,0xd9,0x64,0x9a,0x32,0x7e,0x6e,0xa2,0xdd,0xe3,0x6e,
 0x1d,0x82,0xfb,0x7d,0x69,0x3f,0xdb,0x2e,0xea,0x73,0x15,0xd9,0x22,0xcd,0x9e,0x71,
 0xe8,0x93,0x7c,0xe0,0xd6,0x6f,0x77,0x94,0x0c,0x66,0x69,0x93,0xb9,0xe3,0xc7,0x01,
 0x2c,0x60,0x14,0x1c,0xe2,0xc1,0xf3,0x3f,0x71,0xe4,0xa0,0xd8,0x9a,0x79,0x65,0xb2,
 0xe7,0x52,0x5f,0x4f,0xac,0xbb,0xcd,0xd2,0x31,0x7f,0xa4,0xc8,0xd4,0x95,0x70,0x41

};


/*===========================================================================*/
/*                         Internal function declarations                    */
/*===========================================================================*/
int32_t sensor_config(uint8_t platformType, uint8_t platformCore);
void test_sdl_dcc_test_app (void);
static void SDL_DCCAppPrint(char * str);

/**
 * \brief   This function waits infinitely for DCC done interrupt
 *
 * \retval  SDL_PASS on occurrence DCC completion and no error.
 *          SDL_EFAIL otherwise.
 */
static int32_t SDL_DCCAppWaitForCompletion();

static void ecc_bus_safety_testExecute(void);
static void test_edmaATransfer(uint32_t busSftyNode, uint32_t dmaCh, uint32_t tcc,uint32_t param, uint32_t queNum,uint32_t edmaNum );

#if defined (SUBSYS_MSS)
/* helper fuction to get the edma parameters on MSS */
extern void SDL_ECC_BUS_SAFETY_MSS_getEDMAParameters(uint32_t busSftyNode , uint32_t *dmaCh, uint32_t *tcc,\
                                                      uint32_t *param, uint32_t *queNum, uint32_t *edmaNum );
#endif

#if defined (SUBSYS_MSS)
/* Node MSS_MSS_MCRC */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_MCRC_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_MCRC_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_MCRC_RED_Test(void);

/* Node MSS_MSS_QSPI */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_QSPI_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_QSPI_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_QSPI_RED_Test(void);

/* Node MSS_MSS_SWBUF */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_SWBUF_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_SWBUF_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_SWBUF_RED_Test(void);

/* Node MSS_MSS_SCRP */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_SCRP_RED_Test(void);

/* Node MSS_TO_MDO */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TO_MDO_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TO_MDO_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TO_MDO_RED_Test(void);

/* Node DAP_R232 */
extern int32_t SDL_ECC_BUS_SAFETY_DAP_R232_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_DAP_R232_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_DAP_R232_RED_Test(void);
/* Node MSS_TPTC_A0_WR */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR_RED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR_RED_Test_Polling(void);

/* Node MSS_TPTC_A1_WR */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR_RED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR_RED_Test_Polling(void);

/* Node MSS_TPTC_B0_WR */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR_RED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR_RED_Test_Polling(void);

/* Node MSS_TPTC_A0_RD */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_RED_Test(void);

extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_SEC_Test_Polling(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_DED_Test_Polling(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_RED_Test_Polling(void);

/* Node MSS_TPTC_A1_RD */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_RED_Test(void);

extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_SEC_Test_Polling(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_DED_Test_Polling(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_RED_Test_Polling(void);

/* Node MSS_TPTC_B0_RD */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_RED_Test(void);

extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_SEC_Test_Polling(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_DED_Test_Polling(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_RED_Test_Polling(void);

/* Node MSS_AHB_CR5A */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB_RED_Test(void);
/* Node MSS_AHB_CR5B */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB_RED_Test(void);

/* Node MSS_AXI_CR5A_RD */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_RED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_SEC_Test(void);

/* Node MSS_AXI_CR5B_RD */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_RED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_SEC_Test(void);

/* Node MSS_AXI_CR5A_WR */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR_RED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR_SEC_Test(void);

/* Node MSS_AXI_CR5B_WR */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR_RED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR_SEC_Test(void);

/* Node MSS_AXI_CR5A_S */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_RED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_SEC_Test(void);

/* Node MSS_AXI_CR5B_S */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_RED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_SEC_Test(void);

/* Node MSS_MSS_MBOX */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_MBOX_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_MBOX_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_MBOX_RED_Test(void);

/* Node MSS_L2_A */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_L2_A_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_L2_A_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_L2_A_RED_Test(void);

/* Node MSS_L2_B */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_L2_B_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_L2_B_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_L2_B_RED_Test(void);

/* Node MSS_DMM_SLV */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_RED_Test(void);

/* Node MSS_DMM */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_RED_Test(void);

/* Node MSS_GPADC */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_GPADC_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_GPADC_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_GPADC_RED_Test(void);

/* Node MSS_PCR */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_PCR_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_PCR_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_PCR_RED_Test(void);

/* Node MSS_PCR2 */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_PCR2_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_PCR2_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_PCR2_RED_Test(void);

/* Nodes MSS_CPSW */
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CPSW_SEC_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CPSW_DED_Test(void);
extern int32_t SDL_ECC_BUS_SAFETY_MSS_CPSW_RED_Test(void);
#endif

#if defined (SUBSYS_MSS)
/* CPSW setup */
extern void setup_CPSW(void);
/* CPSW transfer */
extern void cpsw_transfer(void);
#endif


#if defined (SUBSYS_MSS)
/********************************************************************************************************
*   Function to select the parameters for EDMA config according to Nodes
*********************************************************************************************************/

void SDL_ECC_BUS_SAFETY_MSS_getEDMAParameters(uint32_t busSftyNode , uint32_t *dmaCh,uint32_t *tcc,uint32_t *param, uint32_t *queNum, uint32_t *edmaNum )
{
    switch (busSftyNode)
    {
    
        /* MSS TPTC A0 RD */
        case SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD :
        {
            *dmaCh = EDMA_MSS_TPCC_A_EVT_FREE_0;
            *tcc =   EDMA_MSS_TPCC_A_EVT_FREE_0;
            *param = EDMA_MSS_TPCC_A_EVT_FREE_0;
            *queNum = 0U;
            *edmaNum = CONFIG_EDMA0;
            break;
        }
        /* MSS TPTC A1 RD */
        case SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD :
        {
            *dmaCh = EDMA_MSS_TPCC_A_EVT_FREE_0;
            *tcc =   EDMA_MSS_TPCC_A_EVT_FREE_0;
            *param = EDMA_MSS_TPCC_A_EVT_FREE_0;
            *queNum = 1U;
            *edmaNum = CONFIG_EDMA0;
            break;
        }
        /* MSS TPTC B0 RD */
        case SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD :
        {
            *dmaCh = EDMA_MSS_TPCC_B_EVT_FREE_0;
            *tcc =   EDMA_MSS_TPCC_B_EVT_FREE_0;
            *param = EDMA_MSS_TPCC_B_EVT_FREE_0;
            *queNum = 0U;
            *edmaNum = CONFIG_EDMA1;
            break;
        }
        /* MSS PCR */
        case SDL_ECC_BUS_SAFETY_MSS_PCR :
        {
            *dmaCh = EDMA_MSS_TPCC_A_EVT_FREE_0;
            *tcc =   EDMA_MSS_TPCC_A_EVT_FREE_0;
            *param = EDMA_MSS_TPCC_A_EVT_FREE_0;
            *queNum = 1U;
            *edmaNum = CONFIG_EDMA0;
            break;
        }
        /* MSS PCR2 */
        case SDL_ECC_BUS_SAFETY_MSS_PCR2 :
        {
            *dmaCh = EDMA_MSS_TPCC_A_EVT_FREE_0;
            *tcc =   EDMA_MSS_TPCC_A_EVT_FREE_0;
            *param = EDMA_MSS_TPCC_A_EVT_FREE_0;
            *queNum = 1U;
            *edmaNum = CONFIG_EDMA0;
            break;
        }
        default :
        {
            *dmaCh = EDMA_RESOURCE_ALLOC_ANY;
            *tcc =   EDMA_RESOURCE_ALLOC_ANY;
            *param = EDMA_RESOURCE_ALLOC_ANY;
            *queNum = 0U;
            *edmaNum = CONFIG_EDMA0;
            break;
        }
    }
}
#endif

#if defined (SUBSYS_MSS)

/*Register/Memory Read/Write Functions */
void reg_write_32(UWORD32 addr,UWORD32 write_data)
{
  (*(UWORD32 volatile *) (addr)) = write_data;
}

void reg_writes(UWORD32 wdth, UWORD32 addrs, UWORD32 wr_data)
{
   reg_write_32(addrs, wr_data);
}

void test_mem_write(UWORD32 strt_addr, unsigned char* ptr, UWORD32 sz)
{
  int i;
  UWORD32* write_data;
  write_data = (UWORD32*)ptr;
  for(i=0; i<(sz/4); i++) {
    reg_writes(32,(strt_addr+(i * 4)), write_data[i]);
  }
}

void cpsw_transfer()
{
  /*WRITE TO HDPs*/
  HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPDMA_FH0_HDP, NON_CPU_TX_BUFFER_DESC);
  HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPDMA_TH0_HDP, NON_CPU_RX_BUFFER_DESC);
}


void setup_CPSW()
{
    /* HELPERS */
    unsigned int i, j;

    /*ENABLE CPSW_SS SS_C0_FH_En and SS_C0_TH_En INTERRUPT REGISTER */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + 0x84, 0x1);
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + 0x88, 0x1);

    /*ENABLE STATISTIC FOR PORT 0 AND 1. */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_Stat_Port_En, 0xF);

    /* CPSW CONTROL REG SETUP : SETUP MAX PACKET LENGTH ON INGRESS PACKET ON CPPI, AND CRC TYPE, CRC DROP AND SHORT PACKET HANDLING ON THOST PACKETS TO CPPI. ALSO ENABLE CPPI PORT
    CPPI Port 0 Ingress Maximum Frame Length : This field determines the maximum length of a received frame.  The reset value is 1518, we have updated it to 2020.
    Frames with larger than this bytecount is long frames (LGF) (LGF with no errors are Oversized Frames, LGF with errors are called Jabber Frames) */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPPI_P0_Rx_Maxlen, 2020);
    /* bit 2  : CPSW_CONTROL REG > P0 ENABLE > CPPI port (port 0) packet operations are enabled
    bit 12 : p0_tx_crc_type   > Port 0 Transmit CRC type  > The type of CRC on all Port 0 THost packets >>   0 : Ethernet CRC on Port 0 THost
    bit 13 : p0_tx_crc_remove > Port 0 Transmit CRC remove >>                                                1 : Remove the CRC on all Port 0 THost packets.
    bit 14 : p0_rx_pad        > Port 0 FHost Short Packet Pad  >>                                            0 : short packets are dropped. */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_Control, 0x02004);

    /* ALE_CONTROL REG : Clear ALE address table : bit 30 - Setting this bit causes the ALE hardware to write all table bit values to zero. Software must perform a clear table operation as part of the ALE setup/configuration process. Setting this bit causes all
      ALE accesses to be held up for 64 clocks while the clear is performed. Access to all ALE registers will be blocked (wait states) until the 64 clocks have completed.*/
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ALE_BASE + ALE_CONTROL, 0x40000000);

    /* ALE_CONTROL REG : ENABLE_ALE : bit 31 > 1 >> Enable ALE packet processing, Also enabled ALE_BYPASS */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ALE_BASE + ALE_CONTROL, 0x80000010);

    /*  ALE PORT STATE REGISTER WRITE : P0_PORTSTATE : bit [1:0] >> Defins the current port state used for lookup operations. Set to 3 (Forwarding) */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ALE_BASE + ALE_PORTCTL,   0x3);
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ALE_BASE + ALE_PORTCTL+0x4, 0x3);
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ALE_BASE + ALE_PORTCTL+0x8, 0x3);

    /* Enet_Pn_Mac_Soft_Reset   > pn_soft_reset > Software reset � Writing a one to this bit causes the Ethernet Mac logic to be reset.  After writing a one to this bit, it may be polled to determine if the reset has occurred.  If a one is read, the reset has not yet occurred*/
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ENET_BASE + Enet_Pn_Mac_Soft_Reset, 0x1);
    while(HW_RD_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ENET_BASE + Enet_Pn_Mac_Soft_Reset) == 1);

    /*Enet_Pn_Mac_Control Reg bit 5 > pn_gmii_en > 1 >> GMII RX and TX released from reset. */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ENET_BASE + Enet_Pn_Mac_Control, 0x20);

    /* Enet_Pn_Mac_Control REG Configs
     Enet_Pn_Mac_Control bit 5  : pn_gmii_en > 1 >> GMII RX and TX released from reset.
     Enet_Pn_Mac_Control bit 24 : pn_rx_cmf_en > RX Copy MAC Control Frames Enable  > 0 >> MAC control frames are filtered (but acted upon if enabled).
     Enet_Pn_Mac_Control bit 23 : pn_rx_csf_en > RX Copy Short Frames Enable        > 0 >> Short frames are filtered
     Enet_Pn_Mac_Control bit 22 : pn_rx_cef_en > RX Copy Error Frames Enable        > 0 >> Frames containing errors are filter
     Enet_Pn_Mac_Control bit 0  : pn_fullduplex > Full Duplex mode                  > 1 >> full duplex mode set
     Enet_Pn_Mac_Control bit 4  : pn_tx_flow_en > Transmit Flow Control Enable      > 0 >> Transmit Flow Control Disabled.  Full-duplex mode � Incoming pause frames are not acted upon.
     Enet_Pn_Mac_Control bit 3  : pn_rr_flow_en > Receive Flow Control Enable       > 0 >> Receive  Flow Control Disabled.  Full-duplex mode � No outgoing pause frames are sent.
     Enet_Pn_Mac_Control bit 10 : pn_tx_short_gap_en > Transmit Short Gap Enable    > 1 >> Transmit with a short IPG (when TX_SHORT_GAP input is asserted) is enabled
     Enet_Pn_Mac_Control bit 12 : pn_crc_type   >  Port CRC Type   > 0 >> Ethernet CRC
     Enet_Pn_Mac_Control bit 1  : pn_loopback   >  Loop Back Mode  > 0 >> Not loop back mode : FIXME : CHECK IF THIS CAN BE WRITTEN ALONG WITH pn_gmii_en. Loopback mode forces internal fullduplex mode regardless of whether the pn_fullduplex bit is set or not.
     Enet_Pn_Mac_Control bit 8  : pn_xgig >  10 Gigabit Mode > 0 - 10/100/1G mode as determined by pn_gig
     Enet_Pn_Mac_Control bit 7  : pn_gig  >  1  Gigabit Mode > 0 - 10/100 mode
     Enet_Pn_Mac_Control bit 5  : pn_gmii_en > 1 >> GMII RX and TX released from reset.
     Enet_Pn_Mac_Control bit 13 : pn_xgmii_en > 0 >> 0 � XGMII RX and TX held in reset. */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ENET_BASE + Enet_Pn_Mac_Control, 0x421);
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPSW_ENET_BASE + Enet_Pn_Rx_Maxlen, 0x2020);

    /*WAIT for cprgmii_tx.pkt_en to go high. Downcounter cprgmii_tx.cnt should reset to 0 from 0xFFF and only then pkt_en will go high and any transmit packet is accepted */
    for(j = 0; j <= 0x100; j++) {}
    /*(0x01008) >> p0_flow_id_offset > This value adds to the transmit (egress) FLOW ID.  This register is unused and should remain at the default 0x00. */
     HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + 0x1008, 0x3FFF);

    /*---------------------------------------------------------------------------
    We are ready to go
    ---------------------------------------------------------------------------
    SETUP CPDMA
    ZERO OUT CPDMA HDPs*/
   for (i=0;i<8;i++)
    {
        HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPDMA_TH0_HDP + (i*4), 0x00000000);
    }
    for (i=0;i<8;i++)
    {
        HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPDMA_FH0_HDP + (i*4), 0x00000000);
    }

    /*Fill Transmit Data Buffer */
    test_mem_write((MEMORY_TX_BUFFER+0x0000), TxBufferData0, sizeof(TxBufferData0));

    /* Tx CPPI descriptors */
    test_mem_write(TX_BUFFER_DESC, CppiTxPkt0, 16);
    /* Rx CPPI descriptors */
    test_mem_write(RX_BUFFER_DESC, CppiRxPkt0, 16);

    /*CPDMA_TH_IntMask_Set > bit 0 > thost0_pend_mask > THost Channel 0 Pending Int Mask Write one to enable Int. */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPDMA_TH_IntMask_Set, 0x00000001);

    /*CPDMA_TH_Buffer_Offset > 0 >  The fhost_buffer_offset will be written by the port into each frame SOP buffer descriptor buffer_offset field.*/
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPDMA_TH_Buffer_Offset, 0x0);

    /*CPDMA_FH_IntMask_Set > bit 0 > FHost Channel 0 Mask � Write one to enable interrupt.*/
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPDMA_FH_IntMask_Set, 0x00000001);
    /*CPDMA_FH_Control > bit 0 >  1 - FHost Enabled */
    HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPDMA_FH_Control, 0x00000001);
    /*CPDMA_TH_Control > bit 0 >  1 - THost DMA Enabled */
  HW_WR_REG32_RAW(CSL_MSS_CPSW_U_BASE + CPSW_NC_BASE + CPDMA_TH_Control, 0x00000001);
}

#endif

#if defined (SUBSYS_MSS)
/* generalized helper function for red test on mss */
static int32_t SDL_ECC_BUS_SAFETY_MSS_RED_test(uint32_t busSftyNode,\
    SDL_ECC_BUS_SAFETY_busSftyFiType fiType, SDL_ECC_BUS_SAFETY_busSftyFiRedType redType);
/* generalized helper function for ded test on mss */
static int32_t SDL_ECC_BUS_SAFETY_MSS_DED_test(uint32_t busSftyNode ,uint32_t addr);
/* generalized helper function for sec test on mss */
static int32_t SDL_ECC_BUS_SAFETY_MSS_SEC_test(uint32_t busSftyNode ,uint32_t addr);
#endif

#if defined (SUBSYS_MSS)
/* Call back for MSS SEC for all the nodes */
int32_t SDL_ECC_BUS_SAFETY_MSS_SEC_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,int32_t grpChannel,int32_t vecNum,void *arg);

/* Call back for MSS RED on  MSS_TPTC_A0_WR */
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                                  int32_t grpChannel,
                                                                                  int32_t vecNum,
                                                                                  void *arg);
/* Call back for MSS RED on  MSS_TPTC_A1_WR */
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                                  int32_t grpChannel,
                                                                                  int32_t vecNum,
                                                                                   void *arg);
/* Call back for MSS RED on  MSS_TPTC_B0_WR */
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                                  int32_t grpChannel,
                                                                                  int32_t vecNum,
                                                                                  void *arg);
/* Call back for MSS RED on  MSS_CR5A_AXI_WR */
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                            int32_t grpChannel,
                                                                            int32_t vecNum,
                                                                            void *arg);
/* Call back for MSS RED on  MSS_CR5B_AXI_WR */
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                        int32_t grpChannel,
                                                                        int32_t vecNum,
                                                                        void *arg);
/* Call back for MSS DED and RED on  MSS_TPTC_A0_RD */
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                                  int32_t grpChannel,
                                                                                  int32_t vecNum,
                                                                                  void *arg);
/* Call back for MSS DED and RED on  MSS_TPTC_A1_RD */
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                                  int32_t grpChannel,
                                                                                  int32_t vecNum,
                                                                                  void *arg);
/* Call back for MSS RED on  MSS_TPTC_B0 */
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                                  int32_t grpChannel,
                                                                                  int32_t vecNum,
                                                                                  void *arg);
/* Call back for MSS DED and RED on  MSS_CR5A_AHB */
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                          int32_t grpChannel,
                                                                           int32_t vecNum,
                                                                          void *arg);
/* Call back for MSS DED and RED on MSS_CR5B_AHB */
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                           int32_t grpChannel,
                                                                          int32_t vecNum,
                                                                        void *arg);
/* Call back for MSS DED and RED on  MSS_CR5B_AHB */
int32_t SDL_ECC_BUS_SAFETY_MSS_MBOX_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                            int32_t grpChannel,
                                                                            int32_t vecNum,
                                                                            void *arg);
/* Call back for MSS DED and RED on MSS_CR5A_AXI */
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                          int32_t grpChannel,
                                                                          int32_t vecNum,
                                                                          void *arg);
/* Call back for MSS DED and RED on MSS_CR5B_AXI_RD */
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                  int32_t grpChannel,
                                                                  int32_t vecNum,
                                                                  void *arg);
/* Call back for MSS DED and RED on MSS_CR5A_AXI_S */
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                              int32_t grpChannel,
                                                              int32_t vecNum,
                                                              void *arg);
/* Call back for MSS DED and RED on MSS_CR5B_AXI_S */
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg);
/* Call back for MSS DED and RED on MSS_L2_A */
int32_t SDL_ECC_BUS_SAFETY_MSS_L2_A_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg);
/* Call back for MSS DED and RED on MSS_L2_B */
int32_t SDL_ECC_BUS_SAFETY_MSS_L2_B_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg);
/* Call back for MSS DED and RED on MSS_GPADC */
int32_t SDL_ECC_BUS_SAFETY_MSS_GPADC_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg);
/* Call back for MSS DED and RED on MSS_DMM_SLV */
int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg);
/* Call back for MSS DED and RED on MSS_DMM */
int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg);
/* Call back for MSS DED and RED on MSS_PCR */
int32_t SDL_ECC_BUS_SAFETY_MSS_PCR_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg);
/* Call back for MSS DED and RED on MSS_PCR2 */
int32_t SDL_ECC_BUS_SAFETY_MSS_PCR2_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg);
/* Call back for MSS DED and RED on MSS_CPSW */
int32_t SDL_ECC_BUS_SAFETY_MSS_CPSW_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg);

int32_t SDL_ECC_BUS_SAFETY_MSS_MCRC_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                              int32_t grpChannel,
                                                              int32_t vecNum,
                                                              void *arg);

int32_t SDL_ECC_BUS_SAFETY_MSS_QSPI_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                              int32_t grpChannel,
                                                              int32_t vecNum,
                                                              void *arg);


int32_t SDL_ECC_BUS_SAFETY_MSS_SWBUF_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                            int32_t grpChannel,
                                                            int32_t vecNum,
                                                            void *arg);

int32_t SDL_ECC_BUS_SAFETY_MSS_SCRP_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                          int32_t grpChannel,
                                                          int32_t vecNum,
                                                          void *arg);

int32_t SDL_ECC_BUS_SAFETY_MSS_TO_MDO_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                          int32_t grpChannel,
                                                          int32_t vecNum,
                                                          void *arg);

int32_t SDL_ECC_BUS_SAFETY_DAP_R232_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                          int32_t grpChannel,
                                                          int32_t vecNum,
                                                          void *arg);

#endif


int32_t SDL_ESM_applicationCallbackFunction(SDL_ESM_Inst esmInstType,int32_t grpChannel,int32_t intSrc,void *arg);
int32_t SDL_ESM_applicationCallbackFunction_DCC(SDL_ESM_Inst esmInst,int grpChannel, int intSrc, void *arg);
int32_t mcrcAutoCPU_main(void);
void sdl_mcrc_autocpu_test_app (void *args);
static void EDMA_regionIsrFxn(Edma_IntrHandle intrHandle, void *args);
static int32_t SDL_TEST_findAvailObj(); 
static int32_t SDL_TEST_findObj(HwiP_Object *obj);
static int32_t SDL_TEST_deregisterInterrupt(pSDL_DPL_HwipHandle handle); 
static int32_t SDL_TEST_enableInterrupt(uint32_t intNum);
static pSDL_DPL_HwipHandle SDL_TEST_registerInterrupt(SDL_DPL_HwipParams *pParams);
static int32_t SDL_TEST_disableInterrupt(uint32_t intNum);
static void* SDL_TEST_addrTranslate(uint64_t addr, uint32_t size);
static int32_t SDL_TEST_dplInit(void); 

/*===========================================================================*/
/*                 Global Variables, Structures and Enums                    */               
/*===========================================================================*/
static SDL_DPL_Interface dpl_interface =
{
    .enableInterrupt = (pSDL_DPL_InterruptFunction) SDL_TEST_enableInterrupt,
    .disableInterrupt = (pSDL_DPL_InterruptFunction) SDL_TEST_disableInterrupt,
    .registerInterrupt = (pSDL_DPL_RegisterFunction) SDL_TEST_registerInterrupt,
    .deregisterInterrupt = (pSDL_DPL_DeregisterFunction) SDL_TEST_deregisterInterrupt,
    .delay = (pSDL_DPL_DelayFunction) ClockP_sleep,
    .addrTranslate = (pSDL_DPL_AddrTranslateFunction) SDL_TEST_addrTranslate
};

/* Define the test interface */
typedef struct sdlDccTest_s
{
    int32_t  (*testFunction)(void);   /* The code that runs the test */
    char      *name;                  /* The test name */
    int32_t    testStatus;            /* Test Status */
} sdlDccTest_t;

typedef struct {
    char srcStr[32];
    char testStr[32];
    SDL_DCC_Inst dccInst;
    SDL_DCC_clkSrc0 clk0;
    uint32_t clk0Freq;
    SDL_DCC_clkSrc1 clk1;
    uint32_t clk1Freq;
    SDL_DCC_mode mode;
    uint32_t intNum; /* Interrupt Num used in case of single-shot mode */
    SDL_DCC_clkSrc1 src1Higher;
    uint32_t errorTest; /* indicates if an error should be expected */
} DCC_TEST_UseCase;

volatile uint32_t isrFlag = 0U;
/**< Flag used to indicate occurrence of the error interrupt */
volatile uint32_t doneIsrFlag = 0U;
/**< Flag used to indecate occurrence of the completion interrupt */
volatile SDL_DCC_Inst gCurDccInst;

static volatile bool esmError = false;
/* Semaphore to indicate transfer completion */
static SemaphoreP_Object gEdmaTransferDoneSem;

/* Event BitMap for ESM callback for MSS */
SDL_ESM_NotifyParams ECC_Testparams[SDL_ESM_MSS_MAX_EXAMPLE] =
{
	/* MSS TPTC */
    {
		/* Event BitMap for ESM callback for TPCC_A Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_1,
		.errorNumber = SDL_ESMG1_MSS_TPCC_A_INTAGG_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction,
    },
	/* MSS TPTC */
    {
		/* Event BitMap for ESM callback for TPCC_B Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_1,
		.errorNumber = SDL_ESMG1_MSS_TPCC_B_INTAGG_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction,
    },
	

};
SDL_ESM_NotifyParams ECC_TestparamsDSS[SDL_ESM_DSS_MAX_EXAMPLE] =
{
	/* DSS TPTCA */
    {
		/* Event BitMap for ESM callback for TPCC_A Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_1,
		.errorNumber = SDL_DSS_ESMG1_DSS_TPCC_A_INTAGG_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction,
    },
	/* DSS TPTCB */
    {
		/* Event BitMap for ESM callback for TPCC_B Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_1,
		.errorNumber = SDL_DSS_ESMG1_DSS_TPCC_B_INTAGG_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_HIGH,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction,
    },
	/* DSS TPTCC */
    {
		/* Event BitMap for ESM callback for TPCC_C Single bit*/
		.groupNumber = SDL_INTR_GROUP_NUM_1,
		.errorNumber = SDL_DSS_ESMG1_DSS_TPCC_C_INTAGG_ERR,
		.setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
		.enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
		.callBackFunction = &SDL_ESM_applicationCallbackFunction,
    },
};

static DCC_TEST_UseCase DCC_Test_UseCaseArray[NUM_USE_CASES] =
{
#if defined (R5F_INPUTS)

    /* Continuous - error generated */
    {
        "XTAL_CLK",
        "MSS_MCANA_CLK",
        SDL_DCC_INST_MSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC6,
        30000, /* 30 MHz for MCANA */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        APP_DCC_MSS_TEST_CLOCK_SRC_1_HIGHER,
        0x1
    },
    /* Single Shot - No error */
    {
        "XTAL_CLK",
        "MSS_MCANA_CLK",
        SDL_DCC_INST_MSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC6,
        30000, /* 30 MHz for MCANA */
        SDL_DCC_MODE_SINGLE_SHOT,
        SDL_MSS_INTR_MSS_DCCA_INT,
        0xFFFF,
        0x0
    },
    /* Continuous - no error */
    {
        "XTAL_CLK",
        "MSS_MCANA_CLK",
        SDL_DCC_INST_MSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC6,
        30000, /* 30 MHz for MCANA */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        0xFFFF,
        0x0
    },
    /* Single Shot - No error */
    {
        "XTAL_CLK",
        "SYS_CLK",
        SDL_DCC_INST_MSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC2,
        150000, /* 150 MHz for SYSCLK0 */
        SDL_DCC_MODE_SINGLE_SHOT,
        SDL_MSS_INTR_MSS_DCCA_INT,
        0xFFFF,
        0x0
    },
    /* Continuous - error generated */
    {
        "XTAL_CLK",
        "PLL_PER_HSDIV1_CLKOUT1",
        SDL_DCC_INST_MSS_DCCD,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for RC OSC */
        SDL_DCC_CLK1_SRC_CLOCKSRC0,
        192000, /* 192 kHz for PLL_PER_HSDIV1_CLKOUT1*/
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        APP_DCC_MSS_TEST_CLOCK_SRC_1_HIGHER,
        0x1
    },
    /* Continuous - no error */
    {
        "XTAL_CLK",
        "MSS_MCANA_CLK",
        SDL_DCC_INST_MSS_DCCD,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC2,
        30000, /* 30 MHz for MCANA*/
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        0xFFFF,
        0x0
    },
    /* Continuous - no error */
    {
        "SYS_CLK",
        "MSS_MCANA CLK",
        SDL_DCC_INST_MSS_DCCD,
        SDL_DCC_CLK0_SRC_CLOCK0_2,
        150000, /* 150 MHz for SYSCLK */
        SDL_DCC_CLK1_SRC_CLOCKSRC2,
        30000, /* 30 MHz for MCANA */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        0xFFFF,
        0x0
    },
    /* Continuous - error generated */
    {
        "SYS_CLK",
        "MSS_MCANA CLK",
        SDL_DCC_INST_MSS_DCCD,
        SDL_DCC_CLK0_SRC_CLOCK0_2,
        150000, /* 150 MHz for sysclk */
        SDL_DCC_CLK1_SRC_CLOCKSRC2,
        30000, /* 30 MHz for MCANA */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        SDL_DCC2_DCCCLKSRC1_CLKSRC_OTHER,
        0x1
    },
    /* Continuous - no error */
    {
        "XTAL_CLK",
        "SYS_CLK",
        SDL_DCC_INST_MSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC2,
        150000, /* 150 MHz for SYSCLK0 */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        0xFFFF,
        0x0
    },
#endif
#if defined (C66_INPUTS)
     /* Continuous - error generated */
    {
        "XTAL_CLK",
        "DSS_WDG_CLK",
        SDL_DCC_INST_DSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC4,
        100000, /*  100 MHz for DSS_WDG */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        APP_DCC_DSS_TEST_CLOCK_SRC_1_HIGHER,
        0x1
    },
    /* Single Shot - No error */
    {
        "XTAL_CLK",
        "DSS_WDG_CLK",
        SDL_DCC_INST_DSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC4,
        100000, /* 100 MHz for DSS_WDG */
        SDL_DCC_MODE_SINGLE_SHOT,
        SDL_DSS_INTR_DSS_DCCA_INT,
        0xFFFF,
        0x0
    },
    /* Continuous - no error */
    {
        "XTAL_CLK",
        "DSS_RTIA_CLK",
        SDL_DCC_INST_DSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC3,
        150000, /* 150 MHz for DSS_RTIA */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        0xFFFF,
        0x0
    },
    /* Single Shot - No error */
    {
        "XTAL_CLK",
        "DSS_RTIA_CLK",
        SDL_DCC_INST_DSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC3,
        150000, /* 150 MHz for DSS_RTIA */
        SDL_DCC_MODE_SINGLE_SHOT,
        SDL_DSS_INTR_DSS_DCCA_INT,
        0xFFFF,
        0x0
    },
    /* Continuous - error generated */
    {
        "XTAL_CLK",
        "DSS_RTIA_CLK",
        SDL_DCC_INST_DSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC3,
        150000, /* 150 kHz for DSS_RTIA */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        APP_DCC_DSS_TEST_CLOCK_SRC_1_HIGHER,
        0x1
    },
    /* Continuous - no error */
    {
        "XTAL_CLK",
        "DSS_WDG_CLK",
        SDL_DCC_INST_DSS_DCCA,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC4,
        100000, /* 100 MHz for DSS_WDG */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        0xFFFF,
        0x0
    },
    /* Continuous - no error */
    {
        "XTAL_CLK",
        "DSS_WDG CLK",
        SDL_DCC_INST_DSS_DCCB,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTALCLK*/
        SDL_DCC_CLK1_SRC_CLOCKSRC4,
        100000, /* 100 MHz for DSS_WDG */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        0xFFFF,
        0x0
    },
    /* Continuous - error generated */
    {
        "XTAL_CLK",
        "DSS_WDG CLK",
        SDL_DCC_INST_DSS_DCCB,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 400 MHz for XTALCLK*/
        SDL_DCC_CLK1_SRC_CLOCKSRC4,
        100000, /* 100 MHz for DSS_WDG */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        SDL_DCC2_DCCCLKSRC1_CLKSRC_OTHER,
        0x1
    },
    /* Continuous - no error */
    {
        "XTAL_CLK",
        "DSS_WDG_CLK",
        SDL_DCC_INST_DSS_DCCB,
        SDL_DCC_CLK0_SRC_CLOCK0_0,
        40000, /* 40 MHz for XTAL */
        SDL_DCC_CLK1_SRC_CLOCKSRC4,
        100000, /* 100 MHz for DSS_WDG */
        SDL_DCC_MODE_CONTINUOUS,
        0x0,
        0xFFFF,
        0x0
    },

#endif

};

/* ESM configuration by default for DCCA Instance */
SDL_ESM_NotifyParams gESM_Params=

{
    ESM_ERROR_GROUP_1,
     /* ESM group number */
    DCCA_MSS_ESM_ERROR,
     /* DCC error pin number connected to ESM */
    0U,
    /* Set the interrupt priority level to high or low. Applicable to Group 1 errors only. */
    TRUE,
    /* Enable failure influence on ERROR pin. Applicable to Group 1 errors only. */
    NULL,
    /* Argument passed back when the Notify function is invoked. */
    &SDL_ESM_applicationCallbackFunction_DCC
    /* Notify function called by the ESM driver. */

};

SDL_ESM_OpenParams esmOpenParams=
{
    TRUE
    /* boolean value to indicate if old ESM pending errors should be cleared or not
          This field will be set by SysCfg.*/
};
/* if DCC Instance will be changed, configuration will have to be changed accordingly */



/* Define the  application interface */
typedef struct sdlEccBusSafetyApp_s
{
    int32_t  (*application)(void);   /* The code that runs the application */
    char      *name;                  /* The application name */
    int32_t    status;                /* App Status */
    int64_t    test_time;            /* App Test Time */
} sdlEccBusSafetyApp_t;

sdlEccBusSafetyApp_t  sdlEccBusSafetyAppTestList[] = {

#if defined SUBSYS_MSS
    /* MSS CR5A_AHB */
    {SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB_RED_Test,                "CR5A_AHB_RED_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
    /* MSS CR5B_AHB */
    {SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB_RED_Test,                "CR5B_AHB_RED_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
    /* MSS TPTC A0 WR */
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR_RED_Test,              "TPTC_A0_WR_RED_Test in Interrupt Method",        SDL_APP_NOT_RUN },
    /* MSS TPTC A1 WR */
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR_RED_Test,              "TPTC_A1_WR_RED_Test in Interrupt Method",        SDL_APP_NOT_RUN },
     /* MSS TPTC B0 WR */
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR_RED_Test,              "TPTC_B0_WR_RED_Test in Interrupt Method",        SDL_APP_NOT_RUN },
       /* MSS TPTC A0 RD */
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_SEC_Test,              "TPTC_A0_RD_SEC_Test in Interrupt Method",        SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_DED_Test,              "TPTC_A0_RD_DED_Test in Interrupt Method",        SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_RED_Test,              "TPTC_A0_RD_RED_Test in Interrupt Method",        SDL_APP_NOT_RUN },
     /* MSS TPTC A1 RD */
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_SEC_Test,              "TPTC_A1_RD_SEC_Test in Interrupt Method",        SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_DED_Test,              "TPTC_A1_RD_DED_Test in Interrupt Method",        SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_RED_Test,              "TPTC_A1_RD_RED_Test in Interrupt Method",        SDL_APP_NOT_RUN },
     /* MSS TPTC B0 RD */
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_SEC_Test,              "TPTC_B0_RD_SEC_Test in Interrupt Method",        SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_DED_Test,              "TPTC_B0_RD_DED_Test in Interrupt Method",        SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_RED_Test,              "TPTC_B0_RD_RED_Test in Interrupt Method",        SDL_APP_NOT_RUN },
     /* MSS MBOX */
    {SDL_ECC_BUS_SAFETY_MSS_MBOX_SEC_Test,                    "MSS_MBOX_SEC_Test in Interrupt Method",          SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_MBOX_DED_Test,                    "MSS_MBOX_DED_Test in Interrupt Method",          SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_MBOX_RED_Test,                    "MSS_MBOX_RED_Test in Interrupt Method",          SDL_APP_NOT_RUN },
    /*MSS L2 A*/
    {SDL_ECC_BUS_SAFETY_MSS_L2_A_RED_Test,                    "MSS_L2_A_RED_Test in Interrupt Method",          SDL_APP_NOT_RUN },
    /*MSS L2 B*/
    {SDL_ECC_BUS_SAFETY_MSS_L2_B_RED_Test,                    "MSS_L2_B_RED_Test in Interrupt Method",          SDL_APP_NOT_RUN },
    /* Node MSS_DMM_SLV */
    {SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_SEC_Test,                 "MSS_DMM_SLV_SEC_Test in Interrupt Method",       SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_DED_Test,                 "MSS_DMM_SLV_DED_Test in Interrupt Method",       SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_RED_Test,                 "MSS_DMM_SLV_RED_Test in Interrupt Method",       SDL_APP_NOT_RUN },
    /* Node MSS_DMM */
    {SDL_ECC_BUS_SAFETY_MSS_DMM_RED_Test,                     "MSS_DMM_RED_Test in Interrupt Method",           SDL_APP_NOT_RUN },
    /* Node MSS_GPADC */
    {SDL_ECC_BUS_SAFETY_MSS_GPADC_SEC_Test,                   "MSS_GPADC_SEC_Test in Interrupt Method",         SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_GPADC_SEC_Test,                   "MSS_GPADC_DED_Test in Interrupt Method",         SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_GPADC_SEC_Test,                   "MSS_GPADC_RED_Test in Interrupt Method",         SDL_APP_NOT_RUN },
    /* Node MSS_PCR */
    {SDL_ECC_BUS_SAFETY_MSS_PCR_SEC_Test,                     "MSS_PCR_SEC_Test in Interrupt Method",           SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_PCR_DED_Test,                     "MSS_PCR_DED_Test in Interrupt Method",           SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_PCR_RED_Test,                     "MSS_PCR_RED_Test in Interrupt Method",           SDL_APP_NOT_RUN },
    /* Node MSS_PCR2 */
    {SDL_ECC_BUS_SAFETY_MSS_PCR2_SEC_Test,                    "MSS_PCR2_SEC_Test in Interrupt Method",          SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_PCR2_DED_Test,                    "MSS_PCR2_DED_Test in Interrupt Method",          SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_PCR2_RED_Test,                    "MSS_PCR2_RED_Test in Interrupt Method",          SDL_APP_NOT_RUN },

    /* MSS_MCRC */
    {SDL_ECC_BUS_SAFETY_MSS_MCRC_SEC_Test,                    "MSS_MCRC_SEC_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_MCRC_DED_Test,                    "MSS_MCRC_DED_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_MCRC_RED_Test,                    "MSS_MCRC_RED_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
     /* MSS_QSPI */
    {SDL_ECC_BUS_SAFETY_MSS_QSPI_SEC_Test,                    "MSS_QSPI_SEC_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_QSPI_DED_Test,                    "MSS_QSPI_DED_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_QSPI_RED_Test,                    "MSS_QSPI_RED_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
    /* MSS_SWBUF */
    {SDL_ECC_BUS_SAFETY_MSS_SWBUF_SEC_Test,                   "MSS_SWBUF_SEC_Test in Interrupt  Method",        SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_SWBUF_DED_Test,                   "MSS_SWBUF_DED_Test in Interrupt  Method",        SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_SWBUF_RED_Test,                   "MSS_SWBUF_RED_Test in Interrupt  Method",        SDL_APP_NOT_RUN },
    /* MSS_TO_MDO */
    {SDL_ECC_BUS_SAFETY_MSS_TO_MDO_SEC_Test,                  "MSS_TO_MDO_SEC_Test in Interrupt  Method",       SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_TO_MDO_DED_Test,                  "MSS_TO_MDO_DED_Test in Interrupt  Method",       SDL_APP_NOT_RUN },
    {SDL_ECC_BUS_SAFETY_MSS_TO_MDO_RED_Test,                  "MSS_TO_MDO_RED_Test in Interrupt  Method",       SDL_APP_NOT_RUN },
    /* DAP_R232 */
    {SDL_ECC_BUS_SAFETY_DAP_R232_RED_Test,                    "DAP_R232_RED_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
    /* MSS_SCRP */
    {SDL_ECC_BUS_SAFETY_MSS_SCRP_RED_Test,                    "MSS_SCRP_RED_Test in Interrupt  Method",         SDL_APP_NOT_RUN },
     /* MSS CR5A_AXI_WR */
    {SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR_RED_Test,             "MSS_CR5A_AXI_WR_RED_Test in Interrupt  Method",  SDL_APP_NOT_RUN },
    /* MSS CR5B_AXI_WR */
    {SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR_RED_Test,             "MSS_CR5B_AXI_WR_RED_Test in Interrupt Method",   SDL_APP_NOT_RUN },
    /* MSS CR5A_AXI_RD */
    {SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_RED_Test,             "MSS_CR5A_AXI_RD_RED_Test in Interrupt Method",   SDL_APP_NOT_RUN },
    /* MSS CR5B_AXI_RD */
    {SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_RED_Test,             "MSS_CR5B_AXI_RD_RED_Test in Interrupt Method",   SDL_APP_NOT_RUN },
    /* MSS CR5A_AXI_S */
    {SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_RED_Test,              "MSS_CR5A_AXI_S_RED_Test in Interrupt Method",    SDL_APP_NOT_RUN },
    /* MSS CR5B_AXI_S */
    {SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_RED_Test,              "MSS_CR5B_AXI_S_RED_Test in Interrupt Method",    SDL_APP_NOT_RUN },

    {SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_RED_Test,             "MSS_CR5B_AXI_RD_RED_Test in Interrupt Method",   SDL_APP_NOT_RUN },
    /* MSS CR5A_AXI_S */
    {SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_RED_Test,              "MSS_CR5A_AXI_S_RED_Test in Interrupt Method",    SDL_APP_NOT_RUN },
    /* MSS CR5B_AXI_S */
    {SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_RED_Test,              "MSS_CR5B_AXI_S_RED_Test in Interrupt Method",    SDL_APP_NOT_RUN },

    /* Node MSS_CPSW */
    {SDL_ECC_BUS_SAFETY_MSS_CPSW_RED_Test,                    "MSS_CPSW_RED_Test in Interrupt Method",          SDL_APP_NOT_RUN },

#endif

    {NULL,                                                    "TERMINATING CONDITION",                            SDL_APP_NOT_RUN }
};

#if defined (SUBSYS_MSS)
volatile bool mssSecFlag = FALSE;
volatile bool SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_DAP_R232+1U];
#endif

#if defined (SUBSYS_MSS)
/* Event BitMap for ECC ESM callback for MSS */
SDL_ESM_NotifyParams ECC_BUS_SAFETY_TestparamsMSS[30U] =
{
    {
        /* Event BitMap for ECC ESM callback for MSS TPTC A0 WR */
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_MSS_TPTCA0_WR ,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for MSS TPTC A1 WR */
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_MSS_TPTCA1_WR,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for MSS TPTC B0 WR*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_MSS_TPTCB0_WR,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for MSS TPTC A0 RD*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_MSS_TPTCA0_RD,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for MSS TPTC A1 RD*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_MSS_TPTCA1_RD,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for MSS TPTC B0 RD*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_MSS_TPTCB0_RD,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for MSS SEC*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_MSS_AGG_SEC_BUS_SAFETY,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_SEC_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS CR5A AHB*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_CR5A_AHB,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS CR5B AHB*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_CR5B_AHB,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS CR5A AXI_S*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_CR5A_SLV,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS CR5B AXI_S*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_CR5B_SLV,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS MBOX*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_MSS_MBOX,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_MBOX_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
           /* Event BitMap for ECC ESM callback for RED for MSS CR5A AXI_WR*/
           .groupNumber = SDL_INTR_GROUP2_NUM,
           .errorNumber = SDL_ESMG2_BUS_SAFETY_CR5A_WR,
           .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
           .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
           .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for RED for MSS CR5B AXI_WR*/
        .groupNumber = SDL_INTR_GROUP2_NUM,
        .errorNumber = SDL_ESMG2_BUS_SAFETY_CR5B_WR,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS CR5A AXI_RD*/
        .groupNumber = SDL_INTR_GROUP2_NUM,
        .errorNumber = SDL_ESMG2_BUS_SAFETY_CR5A_RD,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS CR5B AXI_RD*/
        .groupNumber = SDL_INTR_GROUP2_NUM,
        .errorNumber = SDL_ESMG2_BUS_SAFETY_CR5B_RD,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for  MSS L2 A*/
        .groupNumber = SDL_INTR_GROUP2_NUM,
        .errorNumber = SDL_ESMG2_BUS_SAFETY_MSS_L2BANKA,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_L2_A_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for  MSS L2 B*/
        .groupNumber = SDL_INTR_GROUP2_NUM,
        .errorNumber = SDL_ESMG2_BUS_SAFETY_MSS_L2BANKB,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_L2_B_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for  MSS GPADC*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_GPADC,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_GPADC_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for  MSS DMM SLV*/
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_DMM_SLAVE,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for  MSS DMM */
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_DMM_MST,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_DMM_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS PCR */
        .groupNumber = SDL_INTR_GROUP2_NUM,
        .errorNumber = SDL_ESMG2_BUS_SAFETY_PCRA,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_PCR_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS PCR */
        .groupNumber = SDL_INTR_GROUP2_NUM,
        .errorNumber = SDL_ESMG2_BUS_SAFETY_PCRB,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_PCR2_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
        /* Event BitMap for ECC ESM callback for DED and RED for MSS PCR */
        .groupNumber = SDL_INTR_GROUP_NUM,
        .errorNumber = SDL_ESMG1_BUS_SAFETY_CCPSW,
        .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
        .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
        .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_CPSW_DED_RED_ESM_ApplicationCallbackFunction,
    },
    {
          /* Event BitMap for ECC ESM callback for DED and RED for MSS MCRC*/
          .groupNumber = SDL_INTR_GROUP_NUM,
          .errorNumber = SDL_ESMG1_BUS_SAFETY_MCRC,
          .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
          .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
          .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_MCRC_DED_RED_ESM_ApplicationCallbackFunction,
     },
     {
          /* Event BitMap for ECC ESM callback for DED and RED for MSS QSPI*/
          .groupNumber = SDL_INTR_GROUP_NUM,
          .errorNumber = SDL_ESMG1_BUS_SAFETY_QSPI,
          .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
          .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
          .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_QSPI_DED_RED_ESM_ApplicationCallbackFunction,
     },
     {
          /* Event BitMap for ECC ESM callback for DED and RED for MSS SWBUF*/
          .groupNumber = SDL_INTR_GROUP_NUM,
          .errorNumber = SDL_ESMG1_BUS_SAFETY_MSS_RET_RAM,
          .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
          .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
          .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_SWBUF_DED_RED_ESM_ApplicationCallbackFunction,
     },
     {
          /* Event BitMap for ECC ESM callback for DED and RED for MSS_TO_MDO*/
          .groupNumber = SDL_INTR_GROUP_NUM,
          .errorNumber = SDL_ESMG1_BUS_SAFETY_MDO,
          .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
          .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
          .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_TO_MDO_DED_RED_ESM_ApplicationCallbackFunction,
     },
     {
          /* Event BitMap for ECC ESM callback for DED and RED for DAP_R232*/
          .groupNumber = SDL_INTR_GROUP_NUM,
          .errorNumber = SDL_ESMG1_BUS_SAFETY_DAP_RS232,
          .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
          .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
          .callBackFunction = &SDL_ECC_BUS_SAFETY_DAP_R232_DED_RED_ESM_ApplicationCallbackFunction,
     },
     {
          /* Event BitMap for ECC ESM callback for DED and RED for SCRP*/
          .groupNumber = SDL_INTR_GROUP_NUM,
          .errorNumber = SDL_ESMG1_BUS_SAFETY_SCRP,
          .setIntrPriorityLvl = SDL_INTR_PRIORITY_LVL_LOW,
          .enableInfluenceOnErrPin = SDL_ENABLE_ERR_PIN,
          .callBackFunction = &SDL_ECC_BUS_SAFETY_MSS_SCRP_DED_RED_ESM_ApplicationCallbackFunction,
     },

};
#endif


SDL_ESM_OpenParams gEsmOpenParams=
{
    TRUE
    /* boolean value to indicate if old ESM pending errors should be cleared or not
          This field will be set by SysCfg.*/
};


/* Define the application interface */
typedef struct sdlMCRCApp_s
{
    int32_t  (*application)(void);   /* The code that runs the application */
    char      *name;                  /* The application name */
    int32_t    status;            /* App Status */
} sdlMCRCApp_t;

/**
 *  \brief MCRC configuration parameter structure.
 */
typedef struct
{
    SDL_MCRC_InstType    instance;
    /**< Base address of MCRC instance. */
    SDL_MCRC_Channel_t  mcrcChannelNumber;
    /**< MCRC channel to use. */
    SDL_MCRC_ModeType   mcrcMode;
    /**< MCRC operational mode. */
    uint32_t            mcrcPatternSize;
    /**< Pattern size. */
    uint32_t            mcrcPatternCount;
    /**< Pattern count. This is calculated in program.*/
    uint32_t            mcrcSectorCount;
    /**< sector count. */
    uint32_t            mcrcWatchdogPreload;
    /**< Watchdog preload value. */
    uint32_t            mcrcBlockPreload;
    /**< Block preload value. */
    uint32_t            mcrcSignHigh;
    /**< MSB 32 bits Pre-calculated Signature value . */
    uint32_t            mcrcSignLow;
    /**< LSB 32 bits Pre-calculated Signature value . */
    uint32_t            dataSize;
    /**< Specify size of data(in Bytes) on which MCRC is to be performed. */
    uint32_t            sourceMemory;
    /**< Specify memory address on which MCRC is to be performed. */
} SDL_MCRC_ConfigParams_t;

sdlMCRCApp_t  sdlmcrcAppList[] = {
	{mcrcAutoCPU_main,      "MCRCAutoCPU_main",     	 SDL_APP_NOT_RUN },
    {NULL,                  "TERMINATING CONDITION",     SDL_APP_NOT_RUN }
};

static uint8_t gMCRCSrcBuffer[MCRC_APP_USER_DATA_SIZE] __attribute__((aligned(CacheP_CACHELINE_ALIGNMENT)));
/* Buffer to store predefined CRC value */
static uint8_t gTestSignBuff[MCRC_APP_CRC_SIGN_SIZE] __attribute__((aligned(CacheP_CACHELINE_ALIGNMENT)));

uint64_t autoModeTime, cpuModeTime;

/** Defines the various MCRC use cases. */
static    SDL_MCRC_ConfigParams_t params_crc[MCRC_USECASES] =
{
    {


        MCRC_INSTANCE,

        (uint32_t) SDL_MCRC_CHANNEL_1,
        (uint32_t) SDL_MCRC_OPERATION_MODE_AUTO,
        4U,
        MCRC_APP_CRC_PATTERN_CNT,
        MCRC_APP_CRC_SECT_CNT,
        MCRC_DEF_WATCHDOG_PRELOAD,
        MCRC_DEF_BLOCK_PRELOAD,
		0x00000000,
        0x00000000,
        MCRC_APP_USER_DATA_SIZE,
		(uint32_t) &gMCRCSrcBuffer[0],
    },
	{


        MCRC_INSTANCE,

        (uint32_t) SDL_MCRC_CHANNEL_2,
        (uint32_t) SDL_MCRC_OPERATION_MODE_AUTO,
        4U,
        MCRC_APP_CRC_PATTERN_CNT,
        MCRC_APP_CRC_SECT_CNT,
        MCRC_DEF_WATCHDOG_PRELOAD,
        MCRC_DEF_BLOCK_PRELOAD,
        0x01C133AD,
        0xAB4DD50F,
        MCRC_APP_USER_DATA_SIZE,
		(uint32_t) &gMCRCSrcBuffer[0],
    },
};


extern SDL_ESM_NotifyParams ECC_BUS_SAFETY_TestparamsMSS[30U];


HwiP_Object gHwiObjects[NUM_HWI_OBJS];
uint32_t gHwiAvail[NUM_HWI_OBJS];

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

static void SDL_DCCAppPrint(char * str)
{
    DebugP_log(str);
}

static int32_t sdlApp_dplInit_dcc(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {   
        #ifdef SUBSYS_MSS
        DebugP_log("Error: Init Failed\r\n");
        #endif
    }

    return ret;
}

static void SDL_DCCAppGetClkRatio(uint32_t  refClkFreq,
                              uint32_t  testClkFreq,
                              uint32_t *refClkRatioNum,
                              uint32_t *testClkRatioNum)
{
    uint32_t loopCnt, hcf = 1U;

    for (loopCnt = 1;
         (loopCnt <= refClkFreq) && (loopCnt <= testClkFreq);
         loopCnt++)
    {
        if ((refClkFreq % loopCnt == 0) && (testClkFreq % loopCnt == 0))
        {
            hcf = loopCnt;
        }
    }
    *refClkRatioNum  = (refClkFreq / hcf);
    *testClkRatioNum = (testClkFreq / hcf);
}

static void SDL_DCCAppSetSeedVals(uint32_t       refClkFreq,
                                  uint32_t       testClkFreq,
                                  uint32_t       refClkRatioNum,
                                  uint32_t       testClkRatioNum,
                                  uint32_t       drfitPer,
                                  SDL_DCC_config *configParams)
{
    uint32_t maxFreqKHz, maxCntLimit;
    uint32_t maxRefCnt, minRefCnt;
    uint64_t mulVar;

    /* Find maximum frequency between test and reference clock */
    if (refClkFreq > testClkFreq)
    {
        maxFreqKHz  = refClkFreq;
        maxCntLimit = APP_DCC_SRC0_MAX_VAL;
    }
    else
    {
        maxFreqKHz  = testClkFreq;
        maxCntLimit = APP_DCC_SRC1_MAX_VAL;
    }
    /* Calculate seed values for 0% drift */
    if (maxFreqKHz == refClkFreq)
    {
        configParams->clk0Seed = maxCntLimit / refClkRatioNum;
        configParams->clk0Seed = configParams->clk0Seed * refClkRatioNum;
        mulVar = ((uint64_t) (configParams->clk0Seed) *
                  (uint32_t) (testClkRatioNum));
        configParams->clk1Seed   = (uint32_t) (mulVar / refClkRatioNum);
        configParams->clk0ValidSeed = refClkRatioNum;
    }
    else
    {
        configParams->clk1Seed = maxCntLimit / testClkRatioNum;
        configParams->clk1Seed = configParams->clk1Seed * testClkRatioNum;
        mulVar = ((uint64_t) (configParams->clk1Seed) *
                  (uint32_t) (refClkRatioNum));
        configParams->clk0Seed   = (uint32_t) (mulVar / testClkRatioNum);
        configParams->clk0ValidSeed = 1U;
    }
    /* Applying allowed drift */
    if (((APP_DCC_SRC0_MAX_VAL + APP_DCC_SRC0_VALID_MAX_VAL) <
         (configParams->clk0Seed * (100U + drfitPer) / 100U)))
    {
        /* Seed values with drift exceeds maximum range */
        SDL_DCCAppPrint(APP_DCC_STR ": Seed values with drift exceeds"
                        " allowed range\r\n");
        SDL_DCCAppPrint(APP_DCC_STR ": Application will run with 0% "
                        " allowed drift\r\n");
    }
    else if (100U < drfitPer)
    {
        /* Error percentage is greater than 100 */
        SDL_DCCAppPrint(APP_DCC_STR ": Warning Wrong drift %,Not applying drift\r\n");
        SDL_DCCAppPrint(APP_DCC_STR ": Application will run with 0% drift\r\n");
    }
    else
    {
        maxRefCnt = (configParams->clk0Seed * (100U + drfitPer) / 100U);
        minRefCnt = (configParams->clk0Seed * (100U - drfitPer) / 100U);
        if (APP_DCC_SRC0_VALID_MAX_VAL < (maxRefCnt - minRefCnt))
        {
            SDL_DCCAppPrint(APP_DCC_STR ": Warning Seed value for valid count "
                        "exceeds allowed range.\r\n");
            SDL_DCCAppPrint(APP_DCC_STR ": Application will run with 0 allowed"
                        " drift.\r\n");
        }
        else
        {
            if (maxRefCnt == minRefCnt)
            {
                configParams->clk0ValidSeed = 1U;
            }
            else
            {
                configParams->clk0Seed   = minRefCnt;
                configParams->clk0ValidSeed = (maxRefCnt - minRefCnt);
            }
        }
    }
    SDL_DCCAppPrint(APP_DCC_STR ": Seed values calculation done.\r\n");
}

void SDL_DCCA_clockInit( void )
{
    HW_WR_FIELD32(SDL_MSS_RCM_U_BASE+SDL_MSS_RCM_MSS_MCANA_CLK_SRC_SEL,\
        SDL_MSS_RCM_MSS_MCANA_CLK_SRC_SEL_MSS_MCANA_CLK_SRC_SEL_CLKSRCSEL, 0X111U);
    HW_WR_FIELD32(SDL_MSS_RCM_U_BASE+SDL_MSS_RCM_MSS_MCANA_CLK_DIV_VAL,\
        SDL_MSS_RCM_MSS_MCANA_CLK_DIV_VAL_MSS_MCANA_CLK_DIV_VAL_CLKDIVR, 0X777U);
         /* frequency division will be like -> if we want to divide frequency by n,
   we should write division value n-1. */
    HW_WR_FIELD32(SDL_MSS_RCM_U_BASE+SDL_MSS_RCM_MSS_RTIA_CLK_SRC_SEL,\
        SDL_MSS_RCM_MSS_RTIA_CLK_SRC_SEL_MSS_RTIA_CLK_SRC_SEL_CLKSRCSEL, 0X333U);
    HW_WR_FIELD32(SDL_MSS_RCM_U_BASE+SDL_MSS_RCM_MSS_RTIA_CLK_DIV_VAL,\
        SDL_MSS_RCM_MSS_RTIA_CLK_DIV_VAL_MSS_RTIA_CLK_DIV_VAL_CLKDIVR, 0X000U);

    HW_WR_FIELD32(SDL_DSS_RCM_U_BASE + SDL_DSS_RCM_DSS_RTIA_CLK_SRC_SEL,\
         SDL_DSS_RCM_DSS_RTIA_CLK_SRC_SEL_DSS_RTIA_CLK_SRC_SEL_CLKSRCSEL, 0X222U);
    HW_WR_FIELD32(SDL_DSS_RCM_U_BASE+SDL_DSS_RCM_DSS_RTIA_CLK_DIV_VAL,\
        SDL_DSS_RCM_DSS_RTIA_CLK_DIV_VAL_DSS_RTIA_CLK_DIV_VAL_CLKDIV, 0X000U);
     HW_WR_FIELD32((SDL_DSS_RCM_U_BASE + SDL_DSS_RCM_DSS_WDT_CLK_SRC_SEL),\
       SDL_DSS_RCM_DSS_WDT_CLK_SRC_SEL_DSS_WDT_CLK_SRC_SEL_CLKSRCSEL, 0X333);
    HW_WR_FIELD32((SDL_DSS_RCM_U_BASE + SDL_DSS_RCM_DSS_WDT_CLK_DIV_VAL),\
       SDL_DSS_RCM_DSS_WDT_CLK_DIV_VAL_DSS_WDT_CLK_DIV_VAL_CLKDIV, 0X111);


}

int32_t SDL_ESM_applicationCallbackFunction_DCC(SDL_ESM_Inst esmInst,int grpChannel, int intSrc, void *arg)
{
    int32_t retVal = SDL_PASS;

    DebugP_log("\nInterrupt is generated to ESM\r\n");
    DebugP_log("    ESM Call back function called : instType 0x%x, intType 0x%x, " \
                "grpChannel 0x%x, intSrc 0x%x \r\n",
                esmInst, grpChannel, intSrc);
    DebugP_log("    Take action \r\n");

    isrFlag = DCC_INTERRUPT;

    /* Clear DCC event */
    SDL_DCC_clearIntr(gCurDccInst, SDL_DCC_INTERRUPT_ERR);

    return retVal;
}



static void SDL_DCCAppDoneIntrISR(void *arg)
{
    SDL_DCC_clearIntr(gCurDccInst, SDL_DCC_INTERRUPT_DONE);
    doneIsrFlag  = 1U;
}

static int32_t SDL_DCCAppRegisterIsr(uint32_t uc, pSDL_DPL_HwipHandle *handle)
{
    int32_t retVal = SDL_EFAIL;
    SDL_DPL_HwipParams intrParams;

    intrParams.intNum      = DCC_Test_UseCaseArray[uc].intNum;
    intrParams.callback    = &SDL_DCCAppDoneIntrISR;
    intrParams.callbackArg = 0x0;

    /* Register call back function for DCC Done interrupt */
    retVal = SDL_DPL_registerInterrupt(&intrParams, handle);

    return (retVal);
}

static void SDL_DCCAppDeRegisterIsr(pSDL_DPL_HwipHandle handle)
{
    SDL_DPL_deregisterInterrupt(handle);
}

static int32_t SDL_DCCAppWaitForCompletion(void)
{
    int32_t retVal;

    /* Wait for completion interrupt / or error flag*/
    while ((0U == doneIsrFlag) && (0U == isrFlag));

    /* Ensure no error */
    if (isrFlag == DCC_INTERRUPT)
    {
        retVal = SDL_EFAIL;
    }
    else
    {
        retVal = SDL_PASS;
    }
    return (retVal);
}


static void ecc_bus_safety_testExecute(void)
{
    /* Declarations of variables */
    int32_t    result = SDL_APP_PASS;
    int32_t    count;
    uint64_t testStartTime;
    uint64_t testEndTime;
    uint64_t diffTime;
   
#if defined (SUBSYS_MSS)
    for( count =0; count<30U; count++)
    {
	    result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_BUS_SAFETY_TestparamsMSS[count],NULL,NULL);
    }
#endif

    if( SDL_APP_PASS== result)
    {
        DebugP_log("\n ECC BUS SAFETY TEST START : starting\r\n");
        for ( count = 0; sdlEccBusSafetyAppTestList[count].application != NULL; count++)
        {
            /* Get start time of test */
            testStartTime = ClockP_getTimeUsec();
            result = sdlEccBusSafetyAppTestList[count].application();
            /* Record test end time */
            testEndTime = ClockP_getTimeUsec();
            diffTime = testEndTime-testStartTime;
            sdlEccBusSafetyAppTestList[count].status = result;
            sdlEccBusSafetyAppTestList[count].test_time =diffTime;
        }
        result = SDL_APP_PASS;
        for ( count = 0; sdlEccBusSafetyAppTestList[count].application != NULL; count++)
        {
            if (sdlEccBusSafetyAppTestList[count].status != SDL_APP_PASS)
            {
                DebugP_log("\n Applications Name: %s  FAILED and Time taken for the Test is %d  micro secs \r\n", sdlEccBusSafetyAppTestList[count].name, (uint32_t)sdlEccBusSafetyAppTestList[count].test_time);
                result = SDL_APP_FAILED;
                break;
            }
            else
            {
                DebugP_log("\nApplications Name: %s  PASSED  and Time taken for the Test is %d  micro secs \r\n", sdlEccBusSafetyAppTestList[count].name ,(uint32_t)sdlEccBusSafetyAppTestList[count].test_time );
            }
        }
        if (result == SDL_APP_PASS)
        {
            DebugP_log("\n All tests have passed for ECC Bus Safety Applaiction. \r\n");
        }
        else
        {
            DebugP_log("\n Few/all tests Failed for ECC Bus Safety Applaiction. \r\n");
        }
    }
    else
    {
        DebugP_log("\n ESM init Fail \r\n");
    }
   
}

/*
 *   In this test, EDMA transfer in A synchronized transfer is verified
 *   in polling mode.
 */

static void test_edmaATransfer(uint32_t busSftyNode, uint32_t dmaCh, uint32_t tcc,uint32_t param, uint32_t queNum,uint32_t edmaNum )
{
    uint32_t            loopCnt = 0;
    uint32_t            baseAddr, regionId;
    int32_t             testStatus = SystemP_SUCCESS;
    baseAddr = EDMA_getBaseAddr(gEdmaHandle[edmaNum]);
    DebugP_assert(baseAddr != 0);

    regionId = EDMA_getRegionId(gEdmaHandle[edmaNum]);
    DebugP_assert(regionId < SOC_EDMA_NUM_REGIONS);

    testStatus = EDMA_allocDmaChannel(gEdmaHandle[edmaNum], &dmaCh);
    DebugP_assert(testStatus == SystemP_SUCCESS);

    testStatus = EDMA_allocTcc(gEdmaHandle[edmaNum], &tcc);
    DebugP_assert(testStatus == SystemP_SUCCESS);

    testStatus = EDMA_allocParam(gEdmaHandle[edmaNum], &param);
    DebugP_assert(testStatus == SystemP_SUCCESS);

    /*
     * Initialize the source address with a pattern
     * initialize dst address with zero/another pattern (optional)
     */
    srcBuffPtr = (uint32_t *) gEdmaTestSrcBuff_BUS;
    dstBuffPtr = (uint32_t *) gEdmaTestDstBuff_BUS;

#if defined (SUBSYS_MSS)
   if(busSftyNode == SDL_ECC_BUS_SAFETY_MSS_PCR)
   {
       dstBuffPtr = (uint32_t *) (SDL_MSS_CTRL_U_BASE);
       srcBuffPtr = (uint32_t *) (SDL_MSS_L2_U_BASE);
   }
   else if(busSftyNode == SDL_ECC_BUS_SAFETY_MSS_PCR2)
   {
       dstBuffPtr = (uint32_t *) (SDL_MSS_GPADC_REG_U_BASE);
       srcBuffPtr = (uint32_t *) (SDL_MSS_L2_U_BASE);
   }
   else
   {
       dstBuffPtr = (uint32_t *) gEdmaTestDstBuff_BUS;
   }
#endif

    /* Request channel */
    EDMA_configureChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
         dmaCh, tcc, param, queNum);

    /* Disable the interrupt for the channel to transfer in polled mode */
    EDMA_disableEvtIntrRegion(baseAddr, regionId, dmaCh);

    /* Program Param Set */
    EDMA_ccPaRAMEntry_init(&edmaParam1);
    edmaParam1.srcAddr       = (uint32_t) SOC_virtToPhy(srcBuffPtr);
    edmaParam1.destAddr      = (uint32_t) SOC_virtToPhy(dstBuffPtr);
    edmaParam1.aCnt          = (uint16_t) EDMA_TEST_A_COUNT_BUS;
    edmaParam1.bCnt          = (uint16_t) EDMA_TEST_B_COUNT_BUS;
    edmaParam1.cCnt          = (uint16_t) EDMA_TEST_C_COUNT_BUS;
    edmaParam1.bCntReload    = (uint16_t) EDMA_TEST_B_COUNT_BUS;
    edmaParam1.srcBIdx       = (int16_t) EDMA_TEST_A_COUNT_BUS;
    edmaParam1.destBIdx      = (int16_t) EDMA_TEST_A_COUNT_BUS;
    edmaParam1.srcCIdx       = (int16_t) EDMA_TEST_A_COUNT_BUS;
    edmaParam1.destCIdx      = (int16_t) EDMA_TEST_A_COUNT_BUS;
    edmaParam1.linkAddr      = 0xFFFFU;
    edmaParam1.opt          |=
        (EDMA_OPT_TCINTEN_MASK | EDMA_OPT_ITCINTEN_MASK |
         ((((uint32_t)tcc) << EDMA_OPT_TCC_SHIFT) & EDMA_OPT_TCC_MASK));
    EDMA_setPaRAM(baseAddr, param, &edmaParam1);
    /*
     * Transfer is done in A sync mode
     * Number of triggers required are B_COUNT * C_COUNT
     */
    for(loopCnt = 0; loopCnt < (EDMA_TEST_B_COUNT_BUS * EDMA_TEST_C_COUNT_BUS); loopCnt++)
    {
        EDMA_enableTransferRegion(baseAddr, regionId, dmaCh,
             EDMA_TRIG_MODE_MANUAL);
        EDMA_clrIntrRegion(baseAddr, regionId, tcc);
    }
    /* Free channel */
    EDMA_freeChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
         dmaCh, EDMA_TRIG_MODE_MANUAL, tcc, queNum);

    /* Free the EDMA resources managed by driver. */
    testStatus = EDMA_freeDmaChannel(gEdmaHandle[edmaNum], &dmaCh);
    DebugP_assert(testStatus == SystemP_SUCCESS);
    testStatus = EDMA_freeTcc(gEdmaHandle[edmaNum], &tcc);
    DebugP_assert(testStatus == SystemP_SUCCESS);
    testStatus = EDMA_freeParam(gEdmaHandle[edmaNum], &param);
    DebugP_assert(testStatus == SystemP_SUCCESS);

}

#if defined (SUBSYS_MSS)
/********************************************************************************************************
*   ESM Callback Function for SEC
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_SEC_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                int32_t grpChannel,
                                                                int32_t vecNum,
                                                                void *arg)
{
    int32_t retVal = SDL_PASS;
    /*  MSS_TPTC_A0_RD */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD );
    /*  MSS_TPTC_A1_RD */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD );
    /*  MSS_TPTC_B0_RD */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD );
    /* MSS_MBOX */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_MBOX );
 /*  MSS_MCRC */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_MCRC);
     /*  MSS_QSPI */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_QSPI);
    /*  MSS_SWBUF */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_SWBUF);
    /*  MSS_TO_MDO */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_TO_MDO);
    /*  DAP_R232 */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_DAP_R232);
    /*  MSS_AXI_CR5A_RD */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD );
    /*  MSS_AXI_CR5B_RD */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD );
    /*  MSS_AXI_CR5A_S */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S );
    /*  MSS_AXI_CR5B_S */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S );
    /*  MSS_PCR */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_PCR);
    /*  MSS_PCR2 */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_PCR2);
    /* MSS_L2_A */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_L2_A);
    /* MSS_L2_B */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_L2_B);
    /* MSS_GPADC */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_GPADC);
    /* MSS_GPADC */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_GPADC);
    /* MSS_DMM_SLV */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_DMM_SLV);
    /* MSS_DMM_SLV */
    SDL_ECC_BUS_SAFETY_MSS_secErrorClear(SDL_ECC_BUS_SAFETY_MSS_CPSW);
    mssSecFlag = TRUE;
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_MBOX ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_MBOX_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_MBOX ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_MBOX )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_MBOX] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_MBOX] = FALSE;
    }
    return retVal;
}


/********************************************************************************************************
*   For Node MSS_TPTC_A0_RD ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_TPTC_A1_RD ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_TPTC_B0_RD ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD] = FALSE;
    }
    return retVal;
}



/********************************************************************************************************
*   For Node MSS_TPTC_A0_WR ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_TPTC_A1_WR ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_TPTC_B0_WR ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node MSS_CR5A_AXI ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if(SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR ))
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR] = TRUE;
    }
    else
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_CR5B_AXI ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if(SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR ))
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR] = TRUE;
    }
    else
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR] = FALSE;
    }
    return retVal;
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                                void *arg)
{
    int32_t retVal = SDL_PASS;
    if(SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB ))
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB] = TRUE;
    }
    else
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node MSS_CR5B_AHB ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if(SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB ))
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB] = TRUE;
    }
    else
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_CR5A_AXI_RD ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if(SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD ))
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD] = TRUE;
    }
    else
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD] = FALSE;
    }
    return retVal;
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if(SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD ))
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD] = TRUE;
    }
    else
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD] = FALSE;
    }
    return retVal;
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if(SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S ))
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S] = TRUE;
    }
    else
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S] = FALSE;
    }
    return retVal;
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if(SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S ))
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S] = TRUE;
    }
    else
    {
    SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_MCRC ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_MCRC_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_MCRC ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_MCRC )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_MCRC] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_MCRC] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node MSS_QSPI ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_QSPI_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_QSPI ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_QSPI )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_QSPI] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_QSPI] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node MSS_SWBUF ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_SWBUF_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_SWBUF ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_SWBUF)))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_SWBUF] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_SWBUF] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node MSS_TO_MDO ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TO_MDO_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_TO_MDO ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_TO_MDO )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TO_MDO] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_TO_MDO] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node MSS_SCRP ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_SCRP_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_SCRP ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_SCRP )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_SCRP] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_SCRP] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node DAP_R232 ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_DAP_R232_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_DAP_R232 ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_DAP_R232 )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_DAP_R232] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_DAP_R232] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node MSS_L2_A ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_L2_A_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_L2_A ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_L2_A )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_L2_A] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_L2_A] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node MSS_L2_B ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_L2_B_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_L2_B ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_L2_B )))

    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_L2_B] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_L2_B] = FALSE;
    }
    return retVal;
}
/********************************************************************************************************
*   For Node MSS_GPADC ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_GPADC_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_GPADC ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_GPADC )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_GPADC] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_GPADC] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_DMM_SLV ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_DMM_SLV ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_DMM_SLV )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_DMM_SLV] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_DMM_SLV] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_DMM ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if(SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_DMM))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_DMM] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_DMM] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_PCR ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_PCR_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_PCR ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_PCR )))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_PCR] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_PCR] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_PCR2 ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_PCR2_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_PCR2 ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_PCR2)))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_PCR2] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_PCR2] = FALSE;
    }
    return retVal;
}

/********************************************************************************************************
*   For Node MSS_CPSW ESM Callback Function
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CPSW_DED_RED_ESM_ApplicationCallbackFunction(SDL_ESM_Inst instance,
                                                                               int32_t grpChannel,
                                                                               int32_t vecNum,
                                                                               void *arg)
{
    int32_t retVal = SDL_PASS;
    if ((SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_dedErrorClear(SDL_ECC_BUS_SAFETY_MSS_CPSW ))&&
    (SDL_PASS == SDL_ECC_BUS_SAFETY_MSS_redErrorClear(SDL_ECC_BUS_SAFETY_MSS_CPSW)))
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CPSW] = TRUE;
    }
    else
    {
        SDL_MSS_intrFlg[SDL_ECC_BUS_SAFETY_MSS_CPSW] = FALSE;
    }
    return retVal;
}
#endif

#if defined (SUBSYS_MSS)
/********************************************************************************************************
*   For Node MSS_MBOX
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_MBOX_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_MBOX,SDL_MSS_MBOX_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_MBOX_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_MBOX,SDL_MSS_MBOX_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_MBOX_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_MBOX,SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_TPTC_A0_RD
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_TPTC_A1_RD
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD,0U));
}
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_RD, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}


/********************************************************************************************************
*   For Node MSS_TPTC_B0_RD
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD,0U));
}
int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}
/********************************************************************************************************
*   For Node MSS_TPTC_A0_WR
*********************************************************************************************************/

int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_WR, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}
/********************************************************************************************************
*   For Node MSS_TPTC_A1_WR
*********************************************************************************************************/

int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_A1_WR, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_TPTC_B0_WR
*********************************************************************************************************/

int32_t SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_WR, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_CR5A_AHB_RED_TEST
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB_RED_Test()
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_CR5A_AHB, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}
/********************************************************************************************************
*   For Node MSS_CR5B_AHB_RED_TEST
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB_RED_Test()
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_CR5B_AHB, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_CR5A_AXI_WR
*********************************************************************************************************/

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_WR, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_CR5B_AXI_WR
*********************************************************************************************************/

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_WR, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_CR5A_AXI_RD
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_RD, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_CR5B_AXI_RD
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_RD, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_CR5A_AXI_S
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_CR5A_AXI_S, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_CR5B_AXI_S
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_CR5B_AXI_S, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_MCRC
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_MCRC_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_MCRC,SDL_MSS_MCRC_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_MCRC_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_MCRC,SDL_MSS_MCRC_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_MCRC_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_MCRC, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_QSPI
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_QSPI_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_QSPI,SDL_MSS_QSPI_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_QSPI_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_QSPI,SDL_MSS_QSPI_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_QSPI_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_QSPI, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_SWBUF
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_SWBUF_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_SWBUF,SDL_MSS_SWBUF_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_SWBUF_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_SWBUF,SDL_MSS_SWBUF_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_SWBUF_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_SWBUF, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_TO_MDO
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_TO_MDO_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_TO_MDO, 0xCA000000U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_TO_MDO_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_TO_MDO, 0xCA000000U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_TO_MDO_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_TO_MDO, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node DAP_R232
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_DAP_R232_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_DAP_R232, 0U));
}

int32_t SDL_ECC_BUS_SAFETY_DAP_R232_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_DAP_R232, 0U));
}

int32_t SDL_ECC_BUS_SAFETY_DAP_R232_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_DAP_R232, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_SCRP
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_SCRP_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_SCRP, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_PCR
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_PCR_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_PCR,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_PCR_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_PCR,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_PCR_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_PCR, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_PCR2
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_PCR2_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_PCR2,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_PCR2_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_PCR2,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_PCR2_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_PCR2, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_CPSW
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_CPSW_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_CPSW,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CPSW_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_CPSW,0U));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_CPSW_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_CPSW, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}
/********************************************************************************************************
*   For Node MSS_L2_A
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_L2_A_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_L2_A,SDL_MSS_L2_A_BASE_END));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_L2_A_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_L2_A,SDL_MSS_L2_A_BASE_END));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_L2_A_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_L2_A, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}
/********************************************************************************************************
*   For Node MSS_L2_B
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_L2_B_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_L2_B,SDL_MSS_L2_B_BASE_START));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_L2_B_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_L2_B,SDL_MSS_L2_B_BASE_START));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_L2_B_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_L2_B, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_GPADC
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_GPADC_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_GPADC,SDL_MSS_GPADC_DATA_RAM_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_GPADC_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_GPADC,SDL_MSS_GPADC_DATA_RAM_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_GPADC_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_GPADC, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}
/********************************************************************************************************
*   For Node MSS_DMM_SLV
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_SEC_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_SEC_test(SDL_ECC_BUS_SAFETY_MSS_DMM_SLV,SDL_MSS_DMM_A_DATA_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_DED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_DED_test(SDL_ECC_BUS_SAFETY_MSS_DMM_SLV,SDL_MSS_DMM_A_DATA_U_BASE));
}

int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_SLV_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_DMM_SLV, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

/********************************************************************************************************
*   For Node MSS_DMM
*********************************************************************************************************/
int32_t SDL_ECC_BUS_SAFETY_MSS_DMM_RED_Test(void)
{
    return (SDL_ECC_BUS_SAFETY_MSS_RED_test(SDL_ECC_BUS_SAFETY_MSS_DMM, SDL_ECC_BUS_SAFETY_FI_GLOBAL_SAFE, SDL_ECC_BUS_SAFETY_MAIN_CMD_INTERFACE));
}

#endif

#if defined (SUBSYS_MSS)
/********************************************************************************************************
*   For SEC
*********************************************************************************************************/
static int32_t SDL_ECC_BUS_SAFETY_MSS_SEC_test(uint32_t busSftyNode ,uint32_t addr)
{
    int32_t ret_val = SDL_EFAIL;
    uint32_t timeout = SDL_ECC_BUS_SAFETY_TIMEOUT;
    uint32_t writeData = 0x1234567U;
    uint32_t dmaCh = 0U;
    uint32_t tcc = 0U;
    uint32_t param = 0U;
    uint32_t queNum = 0U;
    uint32_t edmaNum = 0U;
    ret_val = SDL_ECC_BUS_SAFETY_MSS_secExecute(busSftyNode,addr,writeData);
    if(ret_val !=SDL_PASS )
    {
        ret_val = SDL_EFAIL;
    }
    else
    {
        if(((SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD <= busSftyNode )&&(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD>=busSftyNode)) ||
            (SDL_ECC_BUS_SAFETY_MSS_PCR == busSftyNode) || (SDL_ECC_BUS_SAFETY_MSS_PCR2 == busSftyNode ))
        {
            /* get EDMA parameter */
            SDL_ECC_BUS_SAFETY_MSS_getEDMAParameters(busSftyNode,&dmaCh, &tcc, &param, &queNum, &edmaNum );
            /* initiate the EDMA transfer */
            test_edmaATransfer(busSftyNode,dmaCh,tcc,param,queNum,edmaNum );
        }
        else if (SDL_ECC_BUS_SAFETY_MSS_CPSW ==busSftyNode  )
        {
            /* CPSW SetUP */
            setup_CPSW();
            /* CPSW Transfer */
            cpsw_transfer();
        }
        else
        {
            /* do nothing */
        }
        /* wait for error notification from ESM, or for timeout */
        /* fault injection gets deasserted in ISR */
        while((mssSecFlag!=TRUE) && (timeout!=0U))
        {
            timeout--;
        }
        if(mssSecFlag==TRUE)
        {
            mssSecFlag=FALSE;
            ret_val = SDL_PASS;
        }
        else
        {
            ret_val = SDL_EFAIL;
        }
    }
    return ret_val;
}

/********************************************************************************************************
*   For DED
*********************************************************************************************************/
static int32_t SDL_ECC_BUS_SAFETY_MSS_DED_test(uint32_t busSftyNode ,uint32_t addr)
{
    int32_t ret_val = SDL_EFAIL;
    uint32_t timeout = SDL_ECC_BUS_SAFETY_TIMEOUT;
    uint32_t writeData = 0x1234567U;
    uint32_t dmaCh = 0U;
    uint32_t tcc = 0U;
    uint32_t param = 0U;
    uint32_t queNum = 0U;
    uint32_t edmaNum = 0U;
    ret_val = SDL_ECC_BUS_SAFETY_MSS_dedExecute(busSftyNode,addr,writeData);
    if(ret_val !=SDL_PASS )
    {
        ret_val = SDL_EFAIL;
    }
    else
    {
        if(((SDL_ECC_BUS_SAFETY_MSS_TPTC_A0_RD <= busSftyNode )&&(SDL_ECC_BUS_SAFETY_MSS_TPTC_B0_RD>=busSftyNode)) ||
            (SDL_ECC_BUS_SAFETY_MSS_PCR == busSftyNode) || (SDL_ECC_BUS_SAFETY_MSS_PCR2 == busSftyNode ))
        {
        SDL_ECC_BUS_SAFETY_MSS_getEDMAParameters(busSftyNode,&dmaCh, &tcc, &param, &queNum, &edmaNum );
        test_edmaATransfer(busSftyNode,dmaCh,tcc,param,queNum,edmaNum );
        }
        else if (SDL_ECC_BUS_SAFETY_MSS_CPSW ==busSftyNode  )
        {
            /* CPSW SetUP */
            setup_CPSW();
            /* CPSW Transfer */
            cpsw_transfer();
        }
        else
        {
            /* do nothing */
        }
        /* wait for error notification from ESM, or for timeout */
        /* fault injection gets deasserted in ISR */
        while((SDL_MSS_intrFlg[busSftyNode]!=TRUE) && (timeout!=0U))
        {
            timeout--;
        }
        if(SDL_MSS_intrFlg[busSftyNode]==TRUE)
        {
            SDL_MSS_intrFlg[busSftyNode]=FALSE;
            ret_val = SDL_PASS;
        }
        else
        {
             ret_val = SDL_EFAIL;
        }
    }
    return ret_val;
}
/********************************************************************************************************
*   For RED
*********************************************************************************************************/
static int32_t SDL_ECC_BUS_SAFETY_MSS_RED_test(uint32_t busSftyNode, SDL_ECC_BUS_SAFETY_busSftyFiType fiType, SDL_ECC_BUS_SAFETY_busSftyFiRedType redType)
{
    int32_t ret_val = SDL_EFAIL;
    uint32_t timeout = SDL_ECC_BUS_SAFETY_TIMEOUT;
    ret_val= SDL_ECC_BUS_SAFETY_MSS_redExecute(busSftyNode, fiType, redType);
    if(ret_val !=SDL_PASS )
    {
        ret_val = SDL_EFAIL;
    }
    else
    {
        /* wait for error notification from ESM, or for timeout */
        /* fault injection gets deasserted in ISR */
        while((SDL_MSS_intrFlg[busSftyNode]!=TRUE) && (timeout!=0U))
        {
            timeout--;
        }
        if(SDL_MSS_intrFlg[busSftyNode]==TRUE)
        {
            SDL_MSS_intrFlg[busSftyNode]=FALSE;
            ret_val = SDL_PASS;
        }
        else
        {
            ret_val = SDL_EFAIL;
        }
    }
    return ret_val;
}

#endif


/*********************************************************************
 * @fn      Parity_sdlFuncTest
 *
 * @brief   Execute ECC sdl function test
 *
 * @param   None
 *
 * @return  0 : Success; < 0 for failures
 **********************************************************************/
static int32_t Parity_sdlFuncTest(void)
{
    int32_t result = SDL_EFAIL;
    int32_t retVal = 0u;
	int32_t paramstatus=0u;
	int32_t i=0;
	
#if defined(R5F_INPUTS)
	DebugP_log("\r\nMSS TPCC PARITY Example : Started\r\n");
	
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_Testparams[0],NULL,NULL);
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
		DebugP_log("\r\nMSS TPCCA Parity \r\n");
        paramstatus = SDL_ECC_tpccParity(SDL_TPCC0A, \
								 PARITY_MSS_A_ENABLE, \
								 SDL_MSS_TPCCA_PARAM_REG1, \
								 PARAMSET_VAL_1);	
		DebugP_log("\r\nParam Register = %x\r\n", paramstatus);
		
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		/*wait for delay */
		for (i =0 ; i < 200 ; i = i + 1 );
		
		if(esmError == true)
		{
			DebugP_log("\r\nMSS TPCCA Parity : Completed\r\n");
			esmError = false;
		}
		else{
			retVal = -1;
			DebugP_log("\r\nMSS TPCCA Parity : Failed\r\n");
		}
	}
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &ECC_Testparams[1],NULL,NULL);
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
		DebugP_log("\r\nMSS TPCCB Parity \r\n");
        paramstatus = SDL_ECC_tpccParity(SDL_TPCC0B, \
								 PARITY_MSS_B_ENABLE, \
								 SDL_MSS_TPCCB_PARAM_REG1, \
								 PARAMSET_VAL_1);	
		DebugP_log("\r\nParam Register = %x\r\n", paramstatus);
		
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		/*wait for delay */
		for (i =0 ; i < 200 ; i = i + 1 );
		
		if(esmError == true)
		{
			DebugP_log("\r\nMSS TPCCB Parity : Completed\r\n");
			esmError = false;
		}
		else{
			retVal = -1;
			DebugP_log("\r\nMSS TPCCB Parity : Failed\r\n");
		}
	}
#endif
#if defined(C66_INPUTS)

	
	
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &ECC_TestparamsDSS[0],NULL,NULL);
        if (result != SDL_PASS) {
            
            retVal = -1;
        } else {
            ;
        }
    }
	
    if (retVal == 0)
    {		
		
        paramstatus = SDL_ECC_tpccParity(SDL_DSS_TPCCA, \
								 PARITY_DSS_ENABLE, \
								 SDL_DSS_TPCCA_PARAM_REG1, \
								 PARAMSET_VAL_1);	
		
		
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		/*wait for delay */
		for (i =0 ; i < 200 ; i = i + 1 );
		
		if(esmError == true)
		{
			
			esmError = false;
		}
		else{
			retVal = -1;
			
		}
	}
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &ECC_TestparamsDSS[1],NULL,NULL);
        if (result != SDL_PASS) {
            /* print error and quit */
            
            retVal = -1;
        } else {
            
        }
    }
	
    if (retVal == 0)
    {		
		
        paramstatus = SDL_ECC_tpccParity(SDL_DSS_TPCCB, \
								 PARITY_DSS_ENABLE, \
								 SDL_DSS_TPCCB_PARAM_REG1, \
								 PARAMSET_VAL_1);
		
		
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		
		for (i =0 ; i < 200 ; i = i + 1 );
		
		if(esmError == true)
		{
			
			esmError = false;
		}
		else{
			retVal = -1;
			
		}
	}
	if (retVal == 0) {
        /* Initialize ESM module */
        result = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &ECC_TestparamsDSS[2],NULL,NULL);
        if (result != SDL_PASS) {
            /* print error and quit */
            
            retVal = -1;
        } else {
           
        }
    }
	
    if (retVal == 0)
    {		
		
        paramstatus = SDL_ECC_tpccParity(SDL_DSS_TPCCC, \
								 PARITY_DSS_ENABLE, \
								 SDL_DSS_TPCCC_PARAM_REG1, \
								 PARAMSET_VAL_1);
		
		
		/* Wait until ESM interrupt happens */
		while(esmError !=true);
		
		for (i =0 ; i < 200 ; i = i + 1 );
		
		if(esmError == true)
		{
			
			esmError = false;
		}
		else{
			retVal = -1;
			
		}
	}
#endif		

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
static int32_t sdlApp_dplInit_parity(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {   
        #ifdef SUBSYS_MSS
        DebugP_log("\r\nError: Init Failed\r\n");
        #endif
    }

    return ret;
}

/* ECC Function module test */
int32_t Parity_funcTest(void)
{
    int32_t testResult = 0;

    /*Initializing the DPL*/
    sdlApp_dplInit_parity();

    /*Execute ECC sdl function test*/
    testResult = Parity_sdlFuncTest();

    return (testResult);
}

int32_t SDL_ESM_applicationCallbackFunction(SDL_ESM_Inst esmInstType,
                                           int32_t grpChannel,
                                           int32_t intSrc,
                                           void *arg)
{

     DebugP_log("\r\nESM Call back function called : instType 0x%x, " \
                "grpChannel 0x%x, intSrc 0x%x \r\n", 
                esmInstType, grpChannel, intSrc);
     DebugP_log("\r\nTake action \r\n");

#if defined(R5F_INPUTS)
	/* Disable parity for TPCC0 */
	SDL_REG32_WR(0x02120160, 0x00);
#endif
#if defined(C66_INPUTS)
	/* Disable parity for TPCCA */
	SDL_REG32_WR(0x060200BC, 0x4);
	/* Disable parity for TPCCB */
	SDL_REG32_WR(0x060200C0, 0x4);
	/* Disable parity for TPCCC */
	SDL_REG32_WR(0x060200C4, 0x4);
#endif	
	esmError = true;

    return 0;
}

static int32_t sdlApp_dplInit_mcrc(void)
{
    SDL_ErrType_t ret = SDL_PASS;

    ret = SDL_TEST_dplInit();
    if (ret != SDL_PASS)
    {
        DebugP_log("\r\nError: Init Failed\n");
    }

    return ret;
}

void EDMA_mcrcInit(void)
{
   Drivers_open();
   Board_driversOpen();
}

void EDMA_mcrcDeinit(void)
{
    Board_driversClose();
    Drivers_close();
}

int32_t mcrcAutoCPU_main(void)
{
	int32_t         			retVal = SDL_PASS;
	int32_t                     retVal1 = SDL_PASS;
	uint32_t 					testCase = 0;
    SDL_MCRC_SignatureRegAddr_t psaSignRegAddr, crcRegAddr;
    uint32_t              		patternCnt, sectCnt;
    SDL_MCRC_InstType 			instance;
    SDL_MCRC_Channel_t          mcrcChannel;
	uint8_t   					*srcBuffPtr;
	uint32_t            		*signBuffPtr;
    uint32_t 					IntrMask = 0x1U;
	/* EDMA driver init */
    uint32_t            		baseAddr, regionId;
    int32_t             		testStatus = SystemP_SUCCESS;
    uint32_t            		intrStatus,loopCnt = 0;
    EDMACCPaRAMEntry   			edmaParam0, edmaParam1;
    uint32_t            		dmaCh0=0, tcc0=0, param0=0, dmaCh1=0, tcc1=0, param1=0;
	Edma_IntrObject 			intrObj;
	SDL_MCRC_Signature_t        psaSignRegVal,refSignVal;
	
	for(testCase=0;testCase<MCRC_USECASES;testCase++)
	{
		DebugP_log("\r\nMCRC AUTO CPU mode on Channel %d: Transfer Test Started...\r\n", testCase+1);
		
		for (loopCnt = 0U; loopCnt < MCRC_APP_USER_DATA_SIZE; loopCnt++)
		{
			gMCRCSrcBuffer[loopCnt] = (uint8_t)loopCnt;
		}
		CacheP_wb((void *)gMCRCSrcBuffer, MCRC_APP_USER_DATA_SIZE, CacheP_TYPE_ALL);
	
		/* Get the reference crc sign value. The reference crc sign value is retrieved
		by performing auto cpu mode CRC on the same set of data used for autoCPU mode.
		This is done in the test app to get the reference value for the test, but is
		not required for using auto-CPU mode. */
		if ((0U == params_crc[testCase].mcrcSignHigh) &&
			(0U == params_crc[testCase].mcrcSignLow))
		{
			DebugP_log("\r\nCalculating Reference MCRC signature Value.\n");
			instance = params_crc[testCase].instance;
			mcrcChannel  = params_crc[testCase].mcrcChannelNumber;
			patternCnt  = params_crc[testCase].mcrcPatternSize;
			sectCnt     = params_crc[testCase].mcrcSectorCount;
			uint32_t *srcBufferPtr;
			
			/* Reset the CRC channel*/
			SDL_MCRC_channelReset(instance, mcrcChannel);
			/* Get CRC PSA signature register address */
			SDL_MCRC_getPSASigRegAddr(instance, mcrcChannel, &psaSignRegAddr);
			
			/* Configure CRC channel */
			SDL_MCRC_configCRCType(instance, mcrcChannel);
			SDL_MCRC_config(instance, mcrcChannel, patternCnt, sectCnt, SDL_MCRC_OPERATION_MODE_FULLCPU);
			
			/* Get CRC PSA signature register address */
			SDL_MCRC_getPSASigRegAddr(instance, mcrcChannel, &psaSignRegAddr);
						
			srcBufferPtr = (uint32_t *)gMCRCSrcBuffer;
			signBuffPtr = (uint32_t *)gTestSignBuff;
			
			cpuModeTime = ClockP_getTimeUsec();
			/* compute the MCRC by writing the data buffer on which MCRC computation is needed */
			for (loopCnt = 0; loopCnt < MCRC_APP_CRC_PATTERN_CNT; loopCnt++)
			{
				HW_WR_REG32(psaSignRegAddr.regL, srcBufferPtr[loopCnt]);
			}
			
			/* Fetch MCRC signature value */
			SDL_MCRC_getPSASig(instance, mcrcChannel, &refSignVal);
			DebugP_log("\r\n MCRC signature value : 0x%x%xU\r\n",
					refSignVal.regH,
					refSignVal.regL);
			CacheP_wb((void *)signBuffPtr, params_crc[testCase].mcrcPatternSize, CacheP_TYPE_ALL);
			cpuModeTime = ClockP_getTimeUsec() - cpuModeTime;
			DebugP_log("\r\nMCRC Full Mode Computation Time: %dus\r\n", cpuModeTime);
		}
		else{
			DebugP_log("\r\nUsing Pre-Defined Reference MCRC signature Value.\n");
			refSignVal.regH = params_crc[testCase].mcrcSignHigh;
			refSignVal.regL = params_crc[testCase].mcrcSignLow;
			DebugP_log("\r\nPre-defined MCRC signature value : 0x%x%xU\n",
						refSignVal.regH,
						refSignVal.regL);
		}
		if(retVal == SDL_PASS){
			patternCnt  = params_crc[testCase].dataSize / params_crc[testCase].mcrcPatternSize;
		    sectCnt     = params_crc[testCase].mcrcSectorCount;
		    instance    = params_crc[testCase].instance;
		    mcrcChannel  = params_crc[testCase].mcrcChannelNumber;

		    /* Reset the CRC channel*/
		    SDL_MCRC_channelReset(instance, mcrcChannel);
		    SDL_MCRC_config(instance, mcrcChannel, patternCnt, sectCnt, params_crc[testCase].mcrcMode);
		    SDL_MCRC_configCRCType(instance, mcrcChannel);

		    SDL_MCRC_getPSASigRegAddr(instance, mcrcChannel, &psaSignRegAddr);
		    SDL_MCRC_getCRCRegAddr(instance, mcrcChannel, &crcRegAddr);

		    gTestSignBuff[0]=params_crc[testCase].mcrcSignLow;
		    gTestSignBuff[1]=params_crc[testCase].mcrcSignHigh;

		    /* Initialize and Configure MCRC channel */
		    retVal = SDL_MCRC_init(params_crc[testCase].instance,
		                params_crc[testCase].mcrcChannelNumber,
		                params_crc[testCase].mcrcWatchdogPreload,
		                params_crc[testCase].mcrcBlockPreload);
		    if(SDL_PASS != retVal)
		    {
		        DebugP_log("[Error] mcrcAutoCPU channel intialization failed!!\n");
		    }

		    SDL_MCRC_enableIntr(instance, mcrcChannel,IntrMask);
		    retVal = SDL_MCRC_config(instance, mcrcChannel, patternCnt, sectCnt, params_crc[testCase].mcrcMode);

			baseAddr = EDMA_getBaseAddr(gEdmaHandle[0]);
			DebugP_assert(baseAddr != 0);

			regionId = EDMA_getRegionId(gEdmaHandle[0]);
			DebugP_assert(regionId < SOC_EDMA_NUM_REGIONS);


			if(testCase==0)
			{
				dmaCh0 = MCRC_DMCH_VALUE0;
			}
			else
			{
				dmaCh0 = MCRC_DMCH_VALUE1;
			}
			testStatus = EDMA_allocDmaChannel(gEdmaHandle[0], &dmaCh0);
			DebugP_assert(testStatus == SystemP_SUCCESS);



			tcc0 = EDMA_RESOURCE_ALLOC_ANY;
			testStatus = EDMA_allocTcc(gEdmaHandle[0], &tcc0);
			DebugP_assert(testStatus == SystemP_SUCCESS);

			param0 = EDMA_RESOURCE_ALLOC_ANY;
			testStatus = EDMA_allocParam(gEdmaHandle[0], &param0);
			DebugP_assert(testStatus == SystemP_SUCCESS);
	
			dmaCh1 = EDMA_RESOURCE_ALLOC_ANY;
			testStatus = EDMA_allocDmaChannel(gEdmaHandle[0], &dmaCh1);
			DebugP_assert(testStatus == SystemP_SUCCESS);

			tcc1 = EDMA_RESOURCE_ALLOC_ANY;
			testStatus = EDMA_allocTcc(gEdmaHandle[0], &tcc1);
			DebugP_assert(testStatus == SystemP_SUCCESS);

			param1 = EDMA_RESOURCE_ALLOC_ANY;
			testStatus = EDMA_allocParam(gEdmaHandle[0], &param1);
			DebugP_assert(testStatus == SystemP_SUCCESS);
	
			srcBuffPtr = (uint8_t *)gMCRCSrcBuffer;

			signBuffPtr[0] = (uint32_t)refSignVal.regL;
			signBuffPtr[1] = (uint32_t)refSignVal.regH;
	
			CacheP_wb((void *)signBuffPtr, MCRC_APP_CRC_PATTERN_SIZE, CacheP_TYPE_ALL);
	
			EDMA_configureChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
						dmaCh0, tcc0, param0, EDMA_TEST_EVT_QUEUE_NO_CRC);
			EDMA_configureChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
						dmaCh1, tcc1, param1, EDMA_TEST_EVT_QUEUE_NO_CRC);
				
			/* Disable the interrupt for the channel*/
			EDMA_enableEvtIntrRegion(baseAddr, regionId, dmaCh0);
	
			/* Program Param Set */
			EDMA_ccPaRAMEntry_init(&edmaParam0);
			edmaParam0.srcAddr      = (uint32_t)SOC_virtToPhy(signBuffPtr);
			edmaParam0.destAddr     = (uint32_t)(crcRegAddr.regL);
			edmaParam0.aCnt         = (uint16_t)EDMA_TEST_A_COUNT_MCRC;
			edmaParam0.bCnt         = (uint16_t)EDMA_TEST_B_COUNT_MCRC;
			edmaParam0.cCnt         = (uint16_t)EDMA_TEST_C_COUNT_MCRC;
			edmaParam0.bCntReload   = (uint16_t)0;
			edmaParam0.srcBIdx      = (int16_t)EDMA_PARAM_BIDX(0);
			edmaParam0.destBIdx     = (int16_t)0;
			edmaParam0.srcCIdx      = (int16_t)0;
			edmaParam0.destCIdx     = (int16_t)0;
			edmaParam0.linkAddr     = 0xFFFFU;
			edmaParam0.srcBIdxExt   = (int8_t)EDMA_PARAM_BIDX_EXT(0);
			edmaParam0.destBIdxExt  = 0;
			edmaParam0.opt |=
				(EDMA_OPT_SYNCDIM_MASK |
				((((uint32_t)tcc0) << EDMA_OPT_TCC_SHIFT) & EDMA_OPT_TCC_MASK));
			/* config.paramSetConfig.sourceAddressingMode = (uint8_t) EDMA_ADDRESSING_MODE_LINEAR; */
			edmaParam0.opt |= (EDMA_ADDRESSING_MODE_LINEAR << EDMA_TPCC_OPT_SAM_SHIFT) & EDMA_TPCC_OPT_SAM_MASK;
			/* config.paramSetConfig.destinationAddressingMode = (uint8_t) EDMA_ADDRESSING_MODE_LINEAR; */
			edmaParam0.opt |= (EDMA_ADDRESSING_MODE_LINEAR << EDMA_TPCC_OPT_DAM_SHIFT) & EDMA_TPCC_OPT_DAM_MASK;
			edmaParam0.opt |= (EDMA_FIFO_WIDTH_64BIT << EDMA_TPCC_OPT_FWID_SHIFT) & EDMA_TPCC_OPT_FWID_MASK;

			/* Program Param Set */
			EDMA_ccPaRAMEntry_init(&edmaParam1);
			edmaParam1.srcAddr      = (uint32_t)SOC_virtToPhy(srcBuffPtr);
			edmaParam1.destAddr     = (uint32_t)(psaSignRegAddr.regL);
			edmaParam1.aCnt         = (uint16_t)(params_crc[testCase].mcrcPatternSize);
			edmaParam1.bCnt         = (uint16_t)MCRC_APP_CRC_PATTERN_CNT;
			edmaParam1.cCnt         = (uint16_t)MCRC_APP_CRC_SECT_CNT;
			edmaParam1.bCntReload   = (uint16_t)MCRC_APP_CRC_PATTERN_CNT;
			edmaParam1.srcBIdx      = (int16_t)EDMA_PARAM_BIDX(params_crc[testCase].mcrcPatternSize);
			edmaParam1.destBIdx     = (int16_t)0;
			edmaParam1.srcCIdx      = (int16_t)0;
			edmaParam1.destCIdx     = (int16_t)0;
			edmaParam1.linkAddr     = 0xFFFFU;
			edmaParam1.srcBIdxExt   = (int8_t)EDMA_PARAM_BIDX_EXT(params_crc[testCase].mcrcPatternSize);
			edmaParam1.destBIdxExt  = 0;
			edmaParam1.opt |=
				(EDMA_OPT_TCINTEN_MASK | EDMA_OPT_SYNCDIM_MASK |
				((((uint32_t)tcc1) << EDMA_OPT_TCC_SHIFT) & EDMA_OPT_TCC_MASK));
			/* config.paramSetConfig.sourceAddressingMode = (uint8_t) EDMA_ADDRESSING_MODE_LINEAR; */
			edmaParam1.opt |= (EDMA_ADDRESSING_MODE_LINEAR << EDMA_TPCC_OPT_SAM_SHIFT) & EDMA_TPCC_OPT_SAM_MASK;
			/* config.paramSetConfig.destinationAddressingMode = (uint8_t) EDMA_ADDRESSING_MODE_FIFO_WRAP; */
			edmaParam1.opt |= (EDMA_ADDRESSING_MODE_FIFO_WRAP << EDMA_TPCC_OPT_DAM_SHIFT) & EDMA_TPCC_OPT_DAM_MASK;
			edmaParam1.opt |= (EDMA_FIFO_WIDTH_32BIT << EDMA_TPCC_OPT_FWID_SHIFT) & EDMA_TPCC_OPT_FWID_MASK;
	
			EDMA_setPaRAM(baseAddr, param0, &edmaParam0);
			EDMA_setPaRAM(baseAddr, param1, &edmaParam1);
	
			testStatus = SemaphoreP_constructBinary(&gEdmaTransferDoneSem, 0);
			DebugP_assert(SystemP_SUCCESS == testStatus);

			/* Register interrupt */
			intrObj.tccNum = tcc1;
			intrObj.cbFxn = &EDMA_regionIsrFxn;
			intrObj.appData = (void *)&gEdmaTransferDoneSem;
			testStatus = EDMA_registerIntr(gEdmaHandle[0], &intrObj);
			DebugP_assert(testStatus == SystemP_SUCCESS);
	
			autoModeTime = ClockP_getTimeUsec();
			EDMA_enableTransferRegion(baseAddr, regionId, dmaCh0,
	                          EDMA_TRIG_MODE_EVENT);
						
			/* Trigger channel dma2 using SW */
			for (loopCnt = 0; loopCnt < (MCRC_APP_CRC_SECT_CNT); loopCnt++)
			{	
				EDMA_enableTransferRegion(baseAddr, regionId, dmaCh1, EDMA_TRIG_MODE_MANUAL);
				SemaphoreP_pend(&gEdmaTransferDoneSem, SystemP_WAIT_FOREVER);
			}

			autoModeTime = ClockP_getTimeUsec() - autoModeTime;

			testStatus = EDMA_unregisterIntr(gEdmaHandle[0], &intrObj);
			SemaphoreP_destruct(&gEdmaTransferDoneSem);
			DebugP_assert(testStatus == SystemP_SUCCESS);
	
			/* Free channel */
			EDMA_freeChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
					dmaCh0, EDMA_TRIG_MODE_MANUAL, tcc0, EDMA_TEST_EVT_QUEUE_NO_CRC);
			EDMA_freeChannelRegion(baseAddr, regionId, EDMA_CHANNEL_TYPE_DMA,
					dmaCh1, EDMA_TRIG_MODE_MANUAL, tcc1, EDMA_TEST_EVT_QUEUE_NO_CRC);
			
			/* Free the EDMA resources managed by driver. */
			testStatus = EDMA_freeDmaChannel(gEdmaHandle[0], &dmaCh0);
			DebugP_assert(testStatus == SystemP_SUCCESS);
			testStatus = EDMA_freeTcc(gEdmaHandle[0], &tcc0);
			DebugP_assert(testStatus == SystemP_SUCCESS);
			testStatus = EDMA_freeParam(gEdmaHandle[0], &param0);
			DebugP_assert(testStatus == SystemP_SUCCESS);
			testStatus = EDMA_freeDmaChannel(gEdmaHandle[0], &dmaCh1);
			DebugP_assert(testStatus == SystemP_SUCCESS);
			testStatus = EDMA_freeTcc(gEdmaHandle[0], &tcc1);
			DebugP_assert(testStatus == SystemP_SUCCESS);
			testStatus = EDMA_freeParam(gEdmaHandle[0], &param1);
			DebugP_assert(testStatus == SystemP_SUCCESS);
	
	
			/* Get MCRC PSA signature register address */
			SDL_MCRC_getPSASectorSig(instance, mcrcChannel, &psaSignRegVal);
			SDL_MCRC_getIntrStatus(instance, mcrcChannel, &intrStatus);

			if(((refSignVal.regH == psaSignRegVal.regH) &&
			(refSignVal.regL == psaSignRegVal.regL)) && (intrStatus == 0))
			{
				DebugP_log("\r\nSector signature matches - Passed\n");
				DebugP_log("\r\nCalculated MCRC signature value : 0x%08x%08xU\n",
									psaSignRegVal.regH,
									psaSignRegVal.regL);
				DebugP_log("\r\nEDMA Data transfer completed !!\r\n");
				DebugP_log("\r\nMCRC Auto Mode Computation Time: %dus\r\n", autoModeTime);
				retVal = SDL_PASS;
			}
			else
			{
				retVal = SDL_EFAIL;
				DebugP_log("\r\nSector signature does not match.");
				DebugP_log("\r\nSome tests have failed!!\r\n");
				DebugP_log("\r\nExpected MCRC signature value : 0x%x%xU\n",
					refSignVal.regH,
					refSignVal.regL);
				DebugP_log("\r\nCalculated MCRC signature value : 0x%08x%08xU\n",
					psaSignRegVal.regH,
					psaSignRegVal.regL);
			}
			SDL_MCRC_clearIntr(instance, mcrcChannel, SDL_MCRC_CHANNEL_IRQSTATUS_RAW_MAIN_ALL);
		}
	}	
    EDMA_mcrcDeinit();
	return (retVal + retVal1);
}

static void EDMA_regionIsrFxn(Edma_IntrHandle intrHandle, void *args)
{
    SemaphoreP_Object *semObjPtr = (SemaphoreP_Object *)args;
    DebugP_assert(semObjPtr != NULL);
    SemaphoreP_post(semObjPtr);
}

/*===========================================================================*/
/*                         Function definitions                              */
/*===========================================================================*/

void test_sdl_dcc_test_app (void)
{
    /* Declarations of variables */
    int32_t  retVal;
    uint32_t clk0Freq, clk1Freq, refClkRatioNum, testClkRatioNum;
    SDL_DCC_config configParams;
    uint32_t i;
    #ifdef SUBSYS_MSS
    DebugP_log("\r\n DCC Test Application\r\n");
    #endif
    /* Init Dpl */
    sdlApp_dplInit_dcc();
    SDL_DCCA_clockInit();

    for (i = 0; i < NUM_USE_CASES; i++)
    {   

        DebugP_log("\r\nUSECASE: %d\r\n", i);
        DebugP_log("\r\nSource clock: %s \r\n", DCC_Test_UseCaseArray[i].srcStr);
        DebugP_log("\r\nTest clock: %s\r\n", DCC_Test_UseCaseArray[i].testStr);

        gCurDccInst = DCC_Test_UseCaseArray[i].dccInst;
        clk0Freq = DCC_Test_UseCaseArray[i].clk0Freq;
        clk1Freq = DCC_Test_UseCaseArray[i].clk1Freq;
        
            #if defined (R5F_INPUTS)
            gESM_Params.groupNumber=ESM_ERROR_GROUP_1;
            if(gCurDccInst==SDL_DCC_INST_MSS_DCCA)
            {
                gESM_Params.errorNumber=DCCA_MSS_ESM_ERROR;
            }
            else if (gCurDccInst==SDL_DCC_INST_MSS_DCCD)
            {
                gESM_Params.errorNumber=DCCD_MSS_ESM_ERROR;
            }

                retVal = SDL_ESM_init(SDL_ESM_INST_MSS_ESM, &gESM_Params, &esmOpenParams, NULL);
            #endif
            #if defined (C66_INPUTS)
            gESM_Params.groupNumber=ESM_ERROR_GROUP_2;
            if(gCurDccInst==SDL_DCC_INST_DSS_DCCA)
            {
                gESM_Params.errorNumber=DCCA_DSS_ESM_ERROR;
            }
            else if (gCurDccInst==SDL_DCC_INST_DSS_DCCB)
            {
                gESM_Params.errorNumber=DCCB_DSS_ESM_ERROR;
            }



                retVal = SDL_ESM_init(SDL_ESM_INST_DSS_ESM, &gESM_Params, &esmOpenParams, NULL);
            #endif

            if (retVal == SDL_PASS)
            {
                #ifdef SUBSYS_MSS
                DebugP_log("\r\nDCC_Test_init: Init ESM complete \r\n");
                #endif
            }
            else
            {
                #ifdef SUBSYS_MSS
                /* print error and quit */
                DebugP_log("\r\nDCC_Test_init: Error initializing ESM: result = %d\r\n", retVal);
                #endif
            }

        

        if (DCC_Test_UseCaseArray[i].errorTest == 0x1)
        {
            /* Deliberately change the Reference Clock to 2 times to
             * introduce the error in the clock ratio
             */
            clk1Freq *= 2;
        }

        if (SDL_PASS == retVal)
        {
            /* Get clock ratio */
            SDL_DCCAppGetClkRatio(clk0Freq,
                                  clk1Freq,
                                  &refClkRatioNum,
                                  &testClkRatioNum);

            configParams.mode    = DCC_Test_UseCaseArray[i].mode;
            configParams.clk0Src = DCC_Test_UseCaseArray[i].clk0;
            configParams.clk1Src = DCC_Test_UseCaseArray[i].clk1;

            /* Get the seed values for given clock selections and allowed drift */
            SDL_DCCAppSetSeedVals(clk0Freq,
                                  clk1Freq,
                                  refClkRatioNum,
                                  testClkRatioNum,
                                  APP_DCC_TEST_CLOCK_SRC_1_DRIFT,
                                  &configParams);


            retVal = SDL_DCC_configure(DCC_Test_UseCaseArray[i].dccInst, &configParams);

            if (SDL_PASS == retVal)
            {
                retVal = SDL_DCC_verifyConfig(DCC_Test_UseCaseArray[i].dccInst, &configParams);
            }
            else
            {
                retVal = SDL_EFAIL;
            }

            if (retVal == SDL_PASS)
            {
                /* Enable ERROR interrupt */
                SDL_DCC_enableIntr(DCC_Test_UseCaseArray[i].dccInst, SDL_DCC_INTERRUPT_ERR);

                /*
		 * Check for single-shot mode and enable interrupt for Done notification
                 * then wait for completion.
                 */
                if (DCC_Test_UseCaseArray[i].mode != SDL_DCC_MODE_CONTINUOUS)
                {
                    pSDL_DPL_HwipHandle handle;

                    SDL_DCCAppRegisterIsr(i, &handle);

                    /* Enable DONE interrupt(only for single shot mode) */
                    SDL_DCC_enableIntr(DCC_Test_UseCaseArray[i].dccInst, SDL_DCC_INTERRUPT_DONE);

                    SDL_DCC_enable(DCC_Test_UseCaseArray[i].dccInst);

                    if (SDL_PASS == SDL_DCCAppWaitForCompletion())
                    {
                        SDL_DCCAppPrint(APP_DCC_STR ": DCC Generated completion interrupt \r\n");
                        SDL_DCCAppPrint(APP_DCC_STR ": No Clock Drift was observed \r\n");
                    }
                    else
                    {
                        SDL_DCCAppPrint(APP_DCC_STR ": Error : DCC Generated error interrupt\r\n");
                        SDL_DCCAppPrint(APP_DCC_STR ": Error interrupt is not expected \r\n");
                        retVal = SDL_EFAIL;
                    }

                    SDL_DCCAppDeRegisterIsr(handle);
                    isrFlag = DCC_NO_INTERRUPT;
                    doneIsrFlag = 0x0;
                }
                else
                {
                    if (DCC_Test_UseCaseArray[i].errorTest == 0x1)
                    {
                        SDL_DCCAppPrint(APP_DCC_STR ": Enabling DCC and waiting for "
                                        "Error interrupt \r\n");
                    }
                    else
                    {
                        SDL_DCCAppPrint(APP_DCC_STR ": Enabling DCC and running for some time \r\n");
                    }

                    SDL_DCC_enable(DCC_Test_UseCaseArray[i].dccInst);

                    /* Wait for error notification */

                    volatile int32_t j = 0;
                    /* Wait for the ESM interrupt to report the error */
                    do {
                        j++;
                        if (j > 0x0FFFFFF)
                        {
                            /* Timeout for the wait */
                            break;
                        }

                    } while (isrFlag == DCC_NO_INTERRUPT);

                    if (isrFlag == DCC_INTERRUPT)
                    {
                        DebugP_log(APP_DCC_STR ": DCC Generated Error interrupt \r\n");
                        DebugP_log(APP_DCC_STR ": Indicating clock drift/change \r\n");
                        if (DCC_Test_UseCaseArray[i].errorTest == 0x0)
                        {
                            DebugP_log(APP_DCC_STR ":    Error Event was not expected \r\n");
                            retVal = SDL_EFAIL;
                        }
                    }
                    else
                    {
                        if (DCC_Test_UseCaseArray[i].errorTest == 0x1)
                        {
                            DebugP_log(APP_DCC_STR ": Could not generate Error interrupt \r\n");
                            retVal = SDL_EFAIL;
                        }
                    }
                    isrFlag = DCC_NO_INTERRUPT;
                }
                SDL_DCC_disable(DCC_Test_UseCaseArray[i].dccInst);
                /*esm is not supported for DSP core so manually clear intrrupt for pooling mode */
                #if defined (SOC_AM273X) || defined (SOC_AWR294X) || defined (C66_INPUTS)
                SDL_DCC_clearIntr(DCC_Test_UseCaseArray[i].dccInst, SDL_DCC_INTERRUPT_ERR);
                #endif
            }
        }
        else
        {
             DebugP_log(APP_DCC_STR ": Error : Could not derive clock "
                        "frequency!!!\r\n");
        }

        if (retVal != SDL_PASS)
        {
            DebugP_log("\r\nUC-%d Failed\r\n", i);
            break;
        }
        else
        {
            DebugP_log("\r\nUC-%d Completed Successfully\r\n", i);
        }
    }

    if (retVal == SDL_PASS)
    {
        DebugP_log("\r\n All tests have passed for DCC Test Applaiction. \r\n");
    }
    else
    {
        DebugP_log("\r\n Few/all tests Failed for for DCC Test Applaiction. \r\n");
    }
}

void sdl_ecc_bus_safety_test_main(void *args)
{
    /* Declarations of variables */
    int32_t    result = SDL_APP_PASS;
    /* Init Dpl */
    result = SDL_TEST_dplInit();
    if (result != SDL_PASS)
    {
       DebugP_log("Error: DPL Init Failed\r\n");
    }

    DebugP_log("\n ECC BUS SAFETY Test Application\r\n");

    ecc_bus_safety_testExecute();
}

void sdl_mcrc_autocpu_test_app (void *args)
{
    /* Declarations of variables */
    int32_t    result = SDL_APP_PASS;
    int32_t    i;

    /* Init Dpl */
    sdlApp_dplInit_mcrc();

    DebugP_log("\r\n MCRC Test Application\r\n");

    for ( i = 0; sdlmcrcAppList[i].application != NULL; i++)
    {
        result = sdlmcrcAppList[i].application();
        sdlmcrcAppList[i].status = result;
    }
    result = SDL_APP_PASS;
    for ( i = 0; sdlmcrcAppList[i].application != NULL; i++)
    {
        if (sdlmcrcAppList[i].status != SDL_APP_PASS)
        {
            DebugP_log("\r\nTest Name: %s  FAILED \r\n", sdlmcrcAppList[i].name);
            result = SDL_APP_FAILED;
            break;
        }
        else
        {
            DebugP_log("\r\nTest Name: %s  PASSED \n", sdlmcrcAppList[i].name);
        }
    }

    if (result == SDL_APP_PASS)
    {
        DebugP_log("\r\n All tests have passed for MCRC Test Applaiction. \n");
    }
    else
    {
        DebugP_log("\r\n Few/all tests Failed for MCRC Test Appliaction. \n");
    }
}

void parity_main(void *args)
{
    int32_t    testResult;

    #ifdef SUBSYS_MSS
    DebugP_log("\r\n TPCC Parity Test Application for MSS Instance\r\n");
    #endif
    testResult = Parity_funcTest();

    if (testResult == SDL_PASS)
    {   
        #ifdef SUBSYS_MSS
        DebugP_log("\r\nAll tests have passed for TPCC Parity Test Application. \r\n");
        #endif
    }
    else
    {
        #ifdef SUBSYS_MSS
        DebugP_log("\r\nSome tests have failed for TPCC Parity Test Application. \r\n");
        #endif
        #ifdef SUBSYS_DSS
        BOOT_INFO_REG2 |= 0x16;
        #endif
    }

}

/*=================================================================================================================================*/
/**
 * @brief Main function of the file. Sets up the execution order for various safety mechanisms
 * 
 * @param args 
 */
void empty_main(void *args)
{
    /* Open drivers to open the UART driver for console */
    Drivers_open();
    Board_driversOpen();
    
#ifdef SUBSYS_DSS
    parity_main(NULL);
#endif  
#ifdef SUBSYS_MSS
    test_sdl_dcc_test_app();
    sdl_ecc_bus_safety_test_main(NULL);
    sdl_mcrc_autocpu_test_app(NULL);
    Drivers_open();
    parity_main(NULL);
    Drivers_close();
    Drivers_open();
    sensor_config(RL_AR_DEVICETYPE_294X, RL_PLATFORM_MSS);
    DebugP_log("All tests have completed!!\r\n");
#endif
    
    Board_driversClose();
    Drivers_close();
}
/*=============================================================================================================================*/

/*********************************************************************************************************************************

mmWaveLink Functions
**********************************************************************************************************************************/
#ifdef SUBSYS_MSS
/**
 * @brief Sets up the device for chirping and monitoring 
 * 
 */

ADCBuf_Handle             adcbufHandle;
int32_t sensor_config(uint8_t platformType, uint8_t platformCore)
{
    int32_t           retVal;
    HwiP_Params       hwiPrms;
    ADCBuf_Params     ADCBufparams;
    
    int32_t framePeriodicity = 0;
    
    int32_t resultMonitoringReport = -1;
    /* init SOC specific modules */
    System_init();
    Board_init();
    Drivers_open();
    
    /*****************************************************************************
     * Initialize ADCBUF driver
     *****************************************************************************/
    ADCBuf_init();

    /* ADCBUF Params initialize */
    ADCBuf_Params_init(&ADCBufparams);
    ADCBufparams.chirpThresholdPing = 1;
    ADCBufparams.chirpThresholdPong = 1;
    ADCBufparams.continousMode  = 0;
    
    adcbufHandle = ADCBuf_open(0, &ADCBufparams);
    if (adcbufHandle == NULL)
    {
         DebugP_log("\r\nError: Unable to open the ADCBUF Instance\r\n");
        return -1;
    }
     DebugP_log("\r\nDebug: ADCBUF Instance %p has been reopened successfully\r\n", adcbufHandle);


    /* Register chirp interrupt */
    HwiP_Params_init(&hwiPrms);
    hwiPrms.isPulse     =1;
    hwiPrms.intNum      = CSL_MSS_INTR_DFE_CHIRP_CYCLE_START;
    hwiPrms.callback    = &Mmwavelink_chirpAvailInterrupCallBackFunc;
    hwiPrms.args        = (void *)NULL;
    
    if(SystemP_SUCCESS != HwiP_construct(&hwiChirpStartHwiObject, &hwiPrms))
    {
       retVal = -1;
    }
    else
    {
       HwiP_enableInt((uint32_t)CSL_MSS_INTR_DFE_CHIRP_CYCLE_START);
    }

    /* Register frame interrupt */
    HwiP_Params_init(&hwiPrms);
    hwiPrms.isPulse     =1;
    hwiPrms.intNum      = CSL_MSS_INTR_DFE_FRAME_START_TO_MSS;
    hwiPrms.callback    = &Mmwavelink_frameInterrupCallBackFunc;
    hwiPrms.args        = (void *)NULL;
    
    if(SystemP_SUCCESS != HwiP_construct(&hwiFrameStartHwiObject, &hwiPrms))
    {
       retVal = -1;
    }
    else
    {
       HwiP_enableInt((uint32_t)CSL_MSS_INTR_DFE_FRAME_START_TO_MSS);
    }

    /* Debug Message: */
     DebugP_log ("\r\n*****************************************r\n");
     DebugP_log ("\r\nDebug: Launching the mmwaveLink\r\n");
     DebugP_log ("\r\n******************************************\r\n");

    
    framePeriodicity = (FRAME_PRIODICITY_VAL*5)/1000000;
    

     /* Setup and initialize the mmWave Link: */
    if (MmwaveLink_initLink (platformType, platformCore ) < 0)
    {
         DebugP_log ("\r\nmmWave Link Initialization Fail\r\n");
        return -1;
    }
     DebugP_log ("\r\nmmWave Link Initialization Pass\r\n");

    /* Get radarSS bootup status */
    if (MmwaveLink_getRfBootupStatus () < 0)
    {
         DebugP_log ("\r\nGet radarSS bootup status Fail\r\n");
        return -1 ;
    }
     DebugP_log ("\r\nGet radarSS bootup status Pass\r\n");

    /* mmWave Link set Async event configuration */
    if (MmwaveLink_setRfDevCfg(0x0) < 0)
    {
         DebugP_log ("\r\nSet Async event config Fail\r\n");
        return -1;
    }
     DebugP_log ("\r\nSet Async event config status Pass\r\n");
 

    /* Set device HSI clock */
    if (MmwaveLink_setHsiClk() < 0)
    {
         DebugP_log ("\r\nSet HSI clock Fail\r\n");
        return -1;
    }
     DebugP_log ("\r\nSet HSI clock status Pass\r\n");

    /* Set device ACK timeout to any value beteen min and max */
    if (mmwaveLink_configAckTimeout(ACK_TIMEOUT_VAL) < 0)
    {
         DebugP_log ("\r\nSet ACK timeout Fail\r\n");
        return -1;
    }
     DebugP_log ("\r\nSet ACK timeout status Pass\r\n");

    /* Get Device Die ID Status */
    if (mmwaveLink_getDieIdStaus() < 0)
    {
         DebugP_log ("\r\nGet Device Die ID Status Fail\n");
        return -1;
    }
     DebugP_log ("\r\nGet Device Die ID Status Pass\n");

    /* Set mmWave Link Channel Configuration to the BSS */
    if (MmwaveLink_setChannelConfig(false, 0) < 0)
    {
         DebugP_log ("\r\nSet mmWave Link Channel Config Fail\r\n");
        return -1;
    }
     DebugP_log ("\r\nSet mmWave Link Channel Config Pass\r\n");

    /* Set mmWave Link ADC Out Configuration to the BSS */
    if (MmwaveLink_setAdcOutConfig() < 0)
    {
         DebugP_log ("\r\nSet mmWave Link ADC Out Config Fail\r\n");
        return -1;
    }
     DebugP_log ("\r\nSet mmWave Link ADC Out Config Pass\r\n");

    #ifdef SOC_AWR294X
    /* configure AdcBuffer based on sample size and rx-channels */
    MmwaveLink_adcBufConfig();
    #endif
     /* mmWave Link Enable/Disable Calibration */
    if (MmwaveLink_setInitTimeCalibConfig(1, platformType) < 0)
    {
         DebugP_log ("\r\nmmWave Link Enable/Disable Calibration Fail\r\n");
        return -1;
    }
     DebugP_log ("\r\nmmWave Link Enable/Disable Calibration Pass\r\n");

    /* mmWave Link RF Init/Calibration */
    if (MmwaveLink_rfCalibration() < 0)
    {
         DebugP_log ("\r\nmmWave Link RF Calibration Fail\r\n");
        return -1;
    }
     DebugP_log ("\r\nmmWave Link RF Calibration Pass\r\n");

    /* mmWave Link Calib/Monitoring config */
    if (MmwaveLink_setCalMonConfig() < 0)
    {
         DebugP_log ("\r\nmmWave Link Calib/Monitoring config Fail\r\n");
        return -1;
    }
     DebugP_log ("\r\nmmWave Link Calib/Monitoring config Pass\r\n");

    /* mmWave Link set profile configuration */
        if (MmwaveLink_setProfileConfig() < 0)
        {
             DebugP_log ("\r\nSet mmWave Link Profile config Fail\r\n");
            return -1;
        }
         DebugP_log ("\r\nSet mmWave Link Profile config Pass\r\n");
    /* mmWave Link set Chirp configuration */
        if (MmwaveLink_setChirpConfig() < 0)
        {
             DebugP_log ("\r\nSet mmWave Link Chirp config Fail\r\n");
            return -1;
        }
         DebugP_log ("\r\nSet mmWave Link Chirp config Pass\r\n");

    /* mmWave Link set Frame configuration */
            if (MmwaveLink_setFrameConfig(false, 0) < 0)
            {
                 DebugP_log ("\r\nSet mmWave Link Frame config Fail\r\n");
                return -1;
            }
     /* mmWave RF Monitoring */
            if (MmwaveLink_monitoring(platformType) < 0)
            {
                 DebugP_log ("\r\nStart Monitoring Fail\r\n");
                return -1;
            }
             DebugP_log ("\r\nStart Monitoring Pass\r\n");

            /* Re-initialize chirp & frame interrupts count */
            gLinkFrameCnt = 0;
            gLinkChirpCnt = 0;

            /* Sensor Start */
            if (MmwaveLink_sensorStart() < 0)
            {
                 DebugP_log ("\r\nSensor Start Fail\r\n");
                return -1;
            }
             DebugP_log ("\r\nSensor Start\r\n");

            /* Wait for X frames as per code requirment*/
            ClockP_usleep(framePeriodicity*1000U*2);
            
            /* sensor Stop */
            if (MmwaveLink_sensorStop() < 0)
            {
                 DebugP_log ("\r\nSensor Stop Fail\r\n");
                return -1;
            }
             DebugP_log ("\r\nSensor Stop\r\n");

            /* Print Monitoring Results  */
            resultMonitoringReport = MmwaveLink_CheckMonitoringReport(gLinkFrameCnt);
            
            if(resultMonitoringReport < 0)
            {
                 DebugP_log ("\r\nMonitoring results Fail\r\n");
            }
            else
            {
                 DebugP_log ("\r\nMonitoring results Pass\r\n");
            }
            MmwaveLink_printMonitoringResult();
            return retVal;

}

/**
 *  @b Description
 *  @n
 *      Interrupt handler callback for frame start ISR.
 *
 *  @retval
 *      Not Applicable.
 */
void Mmwavelink_frameInterrupCallBackFunc(void* arg)
{
    
     /* increment Frame count */
    gLinkFrameCnt++;
    gLinkChirpCnt = 0;
}

/**
 *  @b Description
 *  @n
 *      Interrupt handler callback for chirp available ISR.
 *
 *  @retval
 *      Not Applicable.
 */
void Mmwavelink_chirpAvailInterrupCallBackFunc(void* arg)
{   
    /* increment the Chirp count for current frame */
    gLinkChirpCnt++;
}
#endif
