/*
 * Copyright (C) 2023 Texas Instruments Incorporated
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 *   Redistributions of source code must retain the above copyright
 *   notice, this list of conditions and the following disclaimer.
 *
 *   Redistributions in binary form must reproduce the above copyright
 *   notice, this list of conditions and the following disclaimer in the
 *   documentation and/or other materials provided with the
 *   distribution.
 *
 *   Neither the name of Texas Instruments Incorporated nor the names of
 *   its contributors may be used to endorse or promote products derived
 *   from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

/* File which has functions of classifier pre-proc and post proc defined for SOSO demo */

#include <string.h>
#include <math.h>
#include <datapath/dpif/dpif_pointcloud.h>

#include "soso_classifier.h"
#include "gesture_recognition.h"
#include "mmw_cli.h"

extern MmwDemo_MSS_MCB gMmwMssMCB;
float energyValBaseline;
volatile int flagEnergyValBaseline = 0;
volatile int reset_counter = 0;

/*
 * filter_minor_motion_point_cloud
 *      DESCRIPTION: determines if the majority of minor motion points recorded during step indicate a step to the middle
 *      INPUTS: none
 *      OUTPUTS: 1 -- majority of points within step interval indicate center step
 *               0 -- majority of points within step interval indicate left/right step
 *      SIDE EFFECTS: none
 * */
static int filter_minor_motion_point_cloud() {
    uint8_t y_bins[3] = {0, 0, 0};
    uint8_t x_bins[3] = {0, 0, 0};

    for (int i = gMmwMssMCB.SSCFeatureData->energyValPeakBeginningIndex; i <= gMmwMssMCB.SSCFeatureData->energyValPeakEndIndex; i++) {
        for (int j = 0; j < MAX_NUM_POINTS_PER_FRAME; j++) {
            // if point is out of bounds or uninitialized, ignore it in our bins calculation
            // this allows us to largely filter out random noise points minor motion point cloud gives
            if ((gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].x == 0 && gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].y == 0) ||
                (gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].x < gMmwMssMCB.SSCCfg.xLowThreshold) ||
                (gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].x > gMmwMssMCB.SSCCfg.xHighThreshold) ||
                (gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].y < gMmwMssMCB.SSCCfg.yLowThreshold) ||
                (gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].y > gMmwMssMCB.SSCCfg.yHighThreshold)) {
                continue;
            }

            // now group remaining points into bins
            if (gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].x < gMmwMssMCB.SSCCfg.xLowThresholdBins) {
                x_bins[0]++;
            } else if (gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].x > gMmwMssMCB.SSCCfg.xHighThresholdBins) {
                x_bins[2]++;
            } else {
                x_bins[1]++;
            }

            if (gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].y < gMmwMssMCB.SSCCfg.yLowThresholdBins) {
                y_bins[0]++;
            } else if (gMmwMssMCB.SSCMinorMotPoints[(i*MAX_NUM_POINTS_PER_FRAME) + j].y > gMmwMssMCB.SSCCfg.yHighThresholdBins) {
                y_bins[2]++;
            } else {
                y_bins[1]++;
            }
        }
    }
    return (y_bins[1] > y_bins[2]) && (y_bins[1] > y_bins[0]) && (x_bins[1] > x_bins[2]) && (x_bins[1] > x_bins[0]);
}

/*
 * calculate_mean
 *      DESCRIPTION: calculates mean of certain number of points from passed buffer
 *      INPUTS: input_buf -- buffer containing floating-point values to take mean of
 *              num_terms -- number of terms (including beginning of buffer) to take mean over
 *      OUTPUTS: mean of points from passed buffer
 *      SIDE EFFECTS: none
 * */
static float calculate_mean(float *input_buf, uint32_t num_terms) {
    float mean = 0.0;
    for (int i = 0; i < num_terms; i++) {
        mean += input_buf[i];
    }
    mean /= num_terms;
    return mean;
}

/*
 * calculate_energy_val_bins
 *      DESCRIPTION: calculates range bins to use for energy val based on dimensions sent in via testSetupCfg
 *      INPUTS: none
 *      OUTPUTS: none
 *      SIDE EFFECTS: sets values for energyValBinMin and energyValBinMax
 * */
void calculate_energy_val_bins() {
    float max_distance_from_EVM = sqrt((gMmwMssMCB.SetupCfg.groundDistance*gMmwMssMCB.SetupCfg.groundDistance)
                                       + (gMmwMssMCB.SetupCfg.farthestDistance*gMmwMssMCB.SetupCfg.farthestDistance));
    float min_distance_from_EVM = sqrt((gMmwMssMCB.SetupCfg.groundDistance*gMmwMssMCB.SetupCfg.groundDistance)
                                       + (gMmwMssMCB.SetupCfg.closestDistance*gMmwMssMCB.SetupCfg.closestDistance));
    gMmwMssMCB.energyValBinMin = (int)floorf(min_distance_from_EVM/gMmwMssMCB.range_step);
    gMmwMssMCB.energyValBinMax = (int)ceilf(max_distance_from_EVM/gMmwMssMCB.range_step);
}

/*
 * calculate_algo_times
 *      DESCRIPTION: calculates minor motion analysis points and peak gap frames to account for max and min step length
 *      INPUTS: none
 *      OUTPUTS: none
 *      SIDE EFFECTS: sets values for minorMotionAnalysisPoints and peakGapFrames
 */
void calculate_algo_times() {
    gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints = ceilf(gMmwMssMCB.SSCCfg.maxStepLength/(gMmwMssMCB.frameCfg.w_FramePeriodicity/gSocClk));
    gMmwMssMCB.SSCCfg.peakGapFrames = floorf(gMmwMssMCB.SSCCfg.minStepLength/(gMmwMssMCB.frameCfg.w_FramePeriodicity/gSocClk));
}

/*
 * calculate_stddev
 *      DESCRIPTION: calculates standard deviation of passed points
 *      INPUTS: buf -- buffer of floats to calculate standard deviation of
 *              num_points -- number of points to use in standard deviation calculation
 *      OUTPUTS: standard deviation of passed points
 *      SIDE EFFECTS: none
 */
static float calculate_stddev(float *buf, uint32_t num_points) {
    float stddev = 0.0;
    float mean = calculate_mean(buf, num_points);
    for (int i = 0; i < num_points; i++) {
        stddev += (buf[i] - mean) * (buf[i] - mean);
    }
    stddev /= num_points;
    stddev = sqrtf(stddev);
    return stddev;
}

/*
 * SOSO_classifier_pre_proc
 *      DESCRIPTION: prepares minor motion point buffer to receive new minor motion point
 *      INPUTS: none
 *      OUTPUTS: none
 *      SIDE EFFECTS: shifts minor motion point buffer over so the last spot (i.e. index 99 for a length 100 buffer) is free, zeroes out last spot
 * */
void SOSO_classifier_pre_proc() {
    for(int i = 0; i < (gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints - 1) * MAX_NUM_POINTS_PER_FRAME; ++i)
    {
        gMmwMssMCB.SSCMinorMotPoints[i] = gMmwMssMCB.SSCMinorMotPoints[i+MAX_NUM_POINTS_PER_FRAME];
    }
    // zero out final slots so we don't have duplicate points from previous frame
    memset(gMmwMssMCB.SSCMinorMotPoints + ((gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints - 1) * MAX_NUM_POINTS_PER_FRAME), 0, MAX_NUM_POINTS_PER_FRAME * sizeof(DPIF_PointCloudCartesian));
}

/*
 * SOSO_classifier_reset
 *      DESCRIPTION: resets classifier feature data to predetermined values
 *      INPUTS: none
 *      OUTPUTS: none
 *      SIDE EFFECTS: sets all fields in SSCFeatureData to predetermined reset value
 * */
void SOSO_classifier_reset() {
    gMmwMssMCB.SSCFeatureData->dopAveragePeak = 0.0;
    gMmwMssMCB.SSCFeatureData->dopAveragePeakIndex = 0.0;
    gMmwMssMCB.SSCFeatureData->dopAverageSink = 0.0;
    gMmwMssMCB.SSCFeatureData->dopAverageSinkIndex = 0.0;
    gMmwMssMCB.SSCFeatureData->energyValPeakBeginning = 0.0;
    gMmwMssMCB.SSCFeatureData->energyValPeakBeginningIndex = gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints; // because of how we separate the first energy_val peak from the second, set this high
    gMmwMssMCB.SSCFeatureData->energyValPeakEnd = 0.0;
    gMmwMssMCB.SSCFeatureData->energyValPeakEndIndex = gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints; // should also be fine at 0, but set same as other energy_val peak index for consistency
}

/*
 * SOSO_classifier_predict
 *      DESCRIPTION: predicts if the data from all frames for the current step indicates a step in the detection area has occurred
 *      INPUTS: none
 *      OUTPUTS: 1 -- step detected
 *               0 -- step not detected
 *      SIDE EFFECTS: calls SOSO_classifier_reset if energy_val has stabilized or if step was detected
 * */
int SOSO_classifier_predict() {

    // determine if energy_val is consistent (if foot isn't close to detection area it will be stable)
    float stddev = calculate_stddev(gMmwMssMCB.SSCEnergyValData, ENERGY_VAL_ANALYSIS_POINTS);

    // if we haven't gotten a baseline yet, check if energy_val is stable
    if (!flagEnergyValBaseline) {
        if (stddev < gMmwMssMCB.SSCCfg.energyValVariationThreshold) {
            energyValBaseline = calculate_mean(gMmwMssMCB.SSCEnergyValData, ENERGY_VAL_ANALYSIS_POINTS);
            flagEnergyValBaseline = 1; // set flag indicating we've found baseline
        }
    } else {
        // circular shift peak/sink indices according to point data which has been shifted
        if (gMmwMssMCB.SSCFeatureData->dopAverageSinkIndex > 0) {
            gMmwMssMCB.SSCFeatureData->dopAverageSinkIndex -= 1;
        }
        if (gMmwMssMCB.SSCFeatureData->dopAveragePeakIndex > 0) {
            gMmwMssMCB.SSCFeatureData->dopAveragePeakIndex -= 1;
        }
        if (!(gMmwMssMCB.SSCFeatureData->energyValPeakBeginningIndex >= gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints)) {
            if (gMmwMssMCB.SSCFeatureData->energyValPeakBeginningIndex <= 0) {
                gMmwMssMCB.SSCFeatureData->energyValPeakBeginningIndex = gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints;
            } else {
                gMmwMssMCB.SSCFeatureData->energyValPeakBeginningIndex -= 1;
            }
        }
        if (!(gMmwMssMCB.SSCFeatureData->energyValPeakEndIndex >= gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints)) {
            if (gMmwMssMCB.SSCFeatureData->energyValPeakEndIndex <= 0) {
                gMmwMssMCB.SSCFeatureData->energyValPeakEndIndex = gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints;
            } else {
                gMmwMssMCB.SSCFeatureData->energyValPeakEndIndex -= 1;
            }
        }
        reset_counter++;

        // if energy_val is stable (i.e. we don't have a step currently being processed) reset peaks and sinks
        // we need RESET_COOLDOWN so we don't reset dopAverageSink before energy_val begins to increase from step
        // also adjust energyValBaseline in case environment has changed
        if ((stddev < gMmwMssMCB.SSCCfg.energyValVariationThreshold) && (reset_counter > RESET_COOLDOWN)) {
            SOSO_classifier_reset();
            reset_counter = 0;
            energyValBaseline = calculate_mean(gMmwMssMCB.SSCEnergyValData, ENERGY_VAL_ANALYSIS_POINTS);
        }

        // check for sink in doppler average
        if (gMmwMssMCB.featOutput->dopplerAvg < gMmwMssMCB.SSCFeatureData->dopAverageSink) {
            gMmwMssMCB.SSCFeatureData->dopAverageSink = gMmwMssMCB.featOutput->dopplerAvg;
            gMmwMssMCB.SSCFeatureData->dopAverageSinkIndex = gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints - 1;
        }

        // check for first peak in energy_val corresponding to step in (use index of doppler sink to determine if peak is first)
        if ((gMmwMssMCB.SSCEnergyValData[ENERGY_VAL_ANALYSIS_POINTS - 1] > gMmwMssMCB.SSCFeatureData->energyValPeakBeginning) &&
                ((gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints - gMmwMssMCB.SSCFeatureData->dopAverageSinkIndex - 1) < gMmwMssMCB.SSCCfg.peakGapFrames)) {
            gMmwMssMCB.SSCFeatureData->energyValPeakBeginning = gMmwMssMCB.SSCEnergyValData[ENERGY_VAL_ANALYSIS_POINTS - 1];
            gMmwMssMCB.SSCFeatureData->energyValPeakBeginningIndex = gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints - 1;
        }

        // check for second peak in energy_val corresponding to step out (use index of first energy val peak to determine if this peak is second)
        if ((gMmwMssMCB.SSCEnergyValData[ENERGY_VAL_ANALYSIS_POINTS - 1] > gMmwMssMCB.SSCFeatureData->energyValPeakEnd) &&
                ((gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints - gMmwMssMCB.SSCFeatureData->energyValPeakBeginningIndex - 1) > gMmwMssMCB.SSCCfg.peakGapFrames)) {
            gMmwMssMCB.SSCFeatureData->energyValPeakEnd = gMmwMssMCB.SSCEnergyValData[ENERGY_VAL_ANALYSIS_POINTS - 1];
            gMmwMssMCB.SSCFeatureData->energyValPeakEndIndex = gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints - 1;
        }

        // check for peak in doppler average
        if (gMmwMssMCB.featOutput->dopplerAvg > gMmwMssMCB.SSCFeatureData->dopAveragePeak) {
            gMmwMssMCB.SSCFeatureData->dopAveragePeak = gMmwMssMCB.featOutput->dopplerAvg;
            gMmwMssMCB.SSCFeatureData->dopAveragePeakIndex = gMmwMssMCB.SSCCfg.minorMotionAnalysisPoints - 1;
        }

        // check all sinks/peaks against thresholds
        if ((gMmwMssMCB.SSCFeatureData->dopAveragePeak > gMmwMssMCB.SSCCfg.dopAvePosThreshold) &&
            (gMmwMssMCB.SSCFeatureData->dopAverageSink < gMmwMssMCB.SSCCfg.dopAveNegThreshold) &&
            (gMmwMssMCB.SSCFeatureData->dopAveragePeakIndex > gMmwMssMCB.SSCFeatureData->dopAverageSinkIndex) &&
            (gMmwMssMCB.SSCFeatureData->energyValPeakBeginning > (energyValBaseline + gMmwMssMCB.SSCCfg.energyValThresholdOffset)) &&
            (gMmwMssMCB.SSCFeatureData->energyValPeakEnd > (energyValBaseline + gMmwMssMCB.SSCCfg.energyValThresholdOffset)) &&
            (gMmwMssMCB.SSCFeatureData->energyValPeakEndIndex > gMmwMssMCB.SSCFeatureData->energyValPeakBeginningIndex)) {
            int ret_val = filter_minor_motion_point_cloud();
            SOSO_classifier_reset();
            return ret_val;
        }
    }
    return 0;
}
