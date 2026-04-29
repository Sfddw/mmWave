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

/* Standard Include Files*/
#include <stdint.h>

/* mmwWave SDK Include Files*/
#include <ti/datapath/dpif/dpif_pointcloud.h>
#include <ti/control/dpm/dpm.h>

/* Demo Include Files*/
#define GTRACK_3D
#include <ti/alg/gtrack/gtrack.h>
#include "objectdetection.h"
//#include "../include/mmw_output.h"
//#include "mmw_mss.h"

#define GTRACK_HEAP_MEM_SIZE (60 * 1024U)
#define INVDET_EPSILON       0.000001
#define ANGLE_OF_TILT        (float)0.707

volatile uint32_t gGtrackPointCloudConversionTime = 0;
volatile uint32_t gGtrackStepTime                 = 0;
volatile uint32_t gransacTime                     = 0;
volatile uint32_t gTransmitTime                   = 0;
volatile uint32_t gNumPoints                      = 0;
volatile uint32_t gNumFiltered                    = 0;
volatile uint32_t gNumTracks                      = 0;

GTRACK_measurementPoint gGtrackPointCloud[GTRACK_NUM_POINTS_MAX] __attribute__((aligned(32)));
GTRACK_measurementPoint gGtrackPointCloudFiltered[GTRACK_NUM_POINTS_MAX] __attribute__((aligned(32)));
GTRACK_targetDesc       gTargetDescr[GTRACK_NUM_TRACKS_MAX] __attribute__((aligned(32)));

uint16_t gIndxInlier[GTRACK_NUM_POINTS_MAX] __attribute__((aligned(32)));

// These definitions come from the CLI
extern bool     gRansacEnabled;
extern uint16_t gRansacIterations;
extern float    gRansacThresh;

static uint32_t ransacFitPolynomial(GTRACK_measurementPoint *data, uint16_t *idxInlier, uint16_t numDetectedPts, uint16_t maxNumIterations, float threshold, MmwDemo_Ego_Velocity *ransacStats);


uint32_t gtrack_ransac_proc(int numObj, DPIF_PointCloudCartesian *DPIFPointCloudPtr, DPIF_PointCloudSideInfo *DPIFSideInfoPtr, MmwDemo_Ego_Velocity *ransacStats)
{
    float    x, y, z, vel, snr, range, azim;
    uint16_t mNum = 0;
    gNumPoints    = numObj;
    // pointcloud conversion
    if (gRansacEnabled)
    {
        int i;
        for (i = 0; i < numObj; i++)
        {

            x   = DPIFPointCloudPtr[i].x;
            y   = DPIFPointCloudPtr[i].y;
            z   = DPIFPointCloudPtr[i].z;
            vel = DPIFPointCloudPtr[i].velocity;

            snr = ((float)DPIFSideInfoPtr[i].snr) / 10.0;
            snr = powf(10, snr / 20);

            range = (float)sqrtf(x * x + y * y + z * z);
            azim  = atan2f(x, y);

            gGtrackPointCloud[i].vector.range   = range;
            gGtrackPointCloud[i].vector.azimuth = azim;
            gGtrackPointCloud[i].vector.elev    = 0;
            gGtrackPointCloud[i].vector.doppler = vel;
            gGtrackPointCloud[i].snr            = snr;
        }

        mNum = numObj;
        ransacFitPolynomial(&gGtrackPointCloud[0], &gIndxInlier[0], mNum, gRansacIterations, gRansacThresh, ransacStats);
    }

    return 0;
}


/**
 *  @b Description
 *  @n
 *       This function computes the inverse of 3x3 matrix.
 *       Matrix is real, single precision floating point.
 *       Matrix is in row-major order
 *
 *  @param[in]  A
 *       Matrix A
 *  @param[out]  det_out
 *       det_out = determinant;
 *  @param[out]  inv
 *       inv = inverse(A);
 *
 *
 *  @retval
 *      errCode: -1 if determinant of given matrix is 0
 */

int ransacMatrixInv(const float *A, float *det_out, float *inv)
{
    float det;
    float invdet;

    det = A[0] * (A[4] * A[8] - A[7] * A[5]) -
        A[1] * (A[3] * A[8] - A[5] * A[6]) +
        A[2] * (A[3] * A[7] - A[4] * A[6]);

    if (det <= 0.0 + INVDET_EPSILON && det >= 0.0 - INVDET_EPSILON)
    {
        return -1;
    }

    invdet = 1.0 / det;
    // invdet = _rcpsp(det);
    // invdet = invdet * (2.0f - det * invdet);

    inv[0] = (A[4] * A[8] - A[7] * A[5]) * invdet;
    inv[1] = (A[2] * A[7] - A[1] * A[8]) * invdet;
    inv[2] = (A[1] * A[5] - A[2] * A[4]) * invdet;
    inv[3] = (A[5] * A[6] - A[3] * A[8]) * invdet;
    inv[4] = (A[0] * A[8] - A[2] * A[6]) * invdet;
    inv[5] = (A[3] * A[2] - A[0] * A[5]) * invdet;
    inv[6] = (A[3] * A[7] - A[6] * A[4]) * invdet;
    inv[7] = (A[6] * A[1] - A[0] * A[7]) * invdet;
    inv[8] = (A[0] * A[4] - A[3] * A[1]) * invdet;

    *det_out = det;

    return 0;
}


// xData -> azimuth, yData->radial velocity
// idxInlier to be excluded
static uint32_t ransacFitPolynomial(GTRACK_measurementPoint *data, uint16_t *idxInlier, uint16_t numDetectedPts, uint16_t maxNumIterations, float threshold, MmwDemo_Ego_Velocity *ransacStats)
{
    uint32_t idx, idxRandNum, idxIteration;
    uint32_t numPtsInlier, bestCountInlier;
    float    yFit, errFit;
    float    det;
    float    xData[3], yData[3];
    float    Amat[9]   = { 1, 0, 0, 1, 0, 0, 1, 0, 0 };
    float    P[3]      = { 0, 0, 0 }; // Current Polynomial model fit
    float    P_Best[3] = { 0, 0, 0 }; // Best Polynomial model fit
    float    invA[9];

    // Initializations
    bestCountInlier = 0;

    for (idxIteration = 0; idxIteration < maxNumIterations; idxIteration++)
    {

        // (A) Select random data points
        // DSP_urand32_init(seed, polynomial, state);

        for (idx = 0; idx < 3; idx++)
        {
            idxRandNum = rand() / (RAND_MAX + 1.0) * (numDetectedPts - 1);
            xData[idx] = data[idxRandNum].vector.azimuth;
            yData[idx] = data[idxRandNum].vector.doppler;
        }

        // (B) Fit a polynomial to randomly selected points
        Amat[1] = xData[0];
        Amat[2] = xData[0] * xData[0];
        Amat[4] = xData[1];
        Amat[5] = xData[1] * xData[1];
        Amat[7] = xData[2];
        Amat[8] = xData[2] * xData[2];

        if (ransacMatrixInv(Amat, &det, invA) != 0)
        {
            // determinant for this iteration was 0. skip this.
            continue;
        }
        ransacStats->confidence = det;
        // Compute the model parameters
        P[0] = invA[0] * yData[0] + invA[1] * yData[1] + invA[2] * yData[2];
        P[1] = invA[3] * yData[0] + invA[4] * yData[1] + invA[5] * yData[2];
        P[2] = invA[6] * yData[0] + invA[7] * yData[1] + invA[8] * yData[2];

        // (C) Check for all the data points with the model to Find the Outliers
        numPtsInlier = 0;
        for (idx = 0; idx < numDetectedPts; idx++)
        {
            yFit   = P[0] + P[1] * data[idx].vector.azimuth + P[2] * data[idx].vector.azimuth * data[idx].vector.azimuth;
            errFit = fabsf(yFit - data[idx].vector.doppler);
            if (errFit < threshold)
            {
                numPtsInlier++;
            }
        }

        // (D) Update the "BEST" model
        if (numPtsInlier > bestCountInlier)
        {
            bestCountInlier = numPtsInlier;
            P_Best[0]       = P[0];
            P_Best[1]       = P[1];
            P_Best[2]       = P[2];
        }
    }
    ransacStats->velocity = P_Best[0] / ANGLE_OF_TILT;
    return 0;
}
