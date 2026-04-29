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

#ifndef PROFILE_SWITCH_H_
#define PROFILE_SWITCH_H_

#include "motion_detect.h"

/*
 * profile_switch.h
 *
 */
#ifdef MULTI_PASS_MODE
MmwDemo_MSS_MCB mode1DetectParams;
MmwDemo_MSS_MCB mode2DetectParams;
MmwDemo_MSS_MCB mode3DetectParams;

extern volatile char *mode_1_cmdstring[];
extern volatile char *mode_2_cmdstring[];
extern volatile char *mode_3_cmdstring[];

// Maximum number of commands in mode_1_profile, mode_2_profile, mode_3_profile
#define MAX_MODE_1_CMD 45
#define MAX_MODE_2_CMD 45
#define MAX_MODE_3_CMD 45

#define FIRST_TEN_FRAMES 10
#endif

void profileSwitch_change_modes_after_deepsleep();
void mmwDemo_ProfileSwitchStateMachine();
void mmwDemo_ChirpConfigSwitch_Calc();
void mmwDemo_switchFromFirstPassToSecondPass();
void mmwDemo_switchFromSecondPassToFirstPass();
void mmwDemo_switchFromSecondPassToThirdPass();
void mmwDemo_switchFromThirdPassToFirstPass();
void mmwDemo_disable_clock_gating_for_FECSS_reconfig();
void mmwDemo_saveMode(MmwDemo_MSS_MCB *modeToSave);
void mmwDemo_loadMode(MmwDemo_MSS_MCB *modeToLoad);


#endif /* PROFILE_SWITCH_H_ */
