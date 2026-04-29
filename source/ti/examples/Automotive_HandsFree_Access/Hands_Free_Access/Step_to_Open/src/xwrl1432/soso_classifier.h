/*!
 *  \file   featExtract.h
 *
 *  \brief  Header file for step-on step-off classifier module
 *
 * Copyright (C) 2023 Texas Instruments Incorporated
 *
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *    Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 *    Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the
 *    distribution.
 *
 *    Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 *  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 *  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 *  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 *  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 *  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 *  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 *  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 *  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
*/

#ifndef SOSO_CLASSIFIER_H_
#define SOSO_CLASSIFIER_H_

/* DEMO PARAMETERS */
#define ENERGY_VAL_ANALYSIS_POINTS      10 // number of energy_val values to record for analysis
#define MAX_NUM_POINTS_PER_FRAME        3 // maximum number of minor motion points per frame which will be recorded
#define RESET_COOLDOWN                  5 // minimum number of frames between consecutive resets

/* Feature output structure */
typedef struct {
    //float rangeAverageSink; // Smallest range value recorded for a given step-in/step-out sequence
    float dopAverageSink; // Smallest doppler average value recorded for a given step-in/step-out sequence
    float dopAverageSinkIndex; // Index into classifierMinorMotPoints corresponding to frame where dopAverageSink was recorded
    float dopAveragePeak; // Largest doppler average value recorded for a given step-in/step-out sequence
    float dopAveragePeakIndex; // Index into classifierMinorMotPoints corresponding to frame where dopAveragePeak was recorded
    float energyValPeakBeginning; // Largest energy_val value recorded for beginning of step-in/step-out sequence
    float energyValPeakBeginningIndex; // Index into classifierMinorMotPoints corresponding to frame where energyValPeakBeginning was recorded
    float energyValPeakEnd; // Largest energy_val value recorded for ending of step-in/step-out sequence
    float energyValPeakEndIndex; // Index into classifierMinorMotPoints corresponding to frame where energyValPeakEnding was recorded
} SOSO_Classifier_Feature_Data;

// circular shifts minor motion points
void SOSO_classifier_pre_proc();

// sets values to proper initial values
void SOSO_classifier_reset();

// predicts if data shows that we have seen a step
int SOSO_classifier_predict();

// calculates energy val bins from fields in testSetupCfg
void calculate_energy_val_bins();

// calculates size of minor motion point cloud buffer and frames between first and second energy val peak
void calculate_algo_times();

#endif /* SOSO_CLASSIFIER_H_ */
