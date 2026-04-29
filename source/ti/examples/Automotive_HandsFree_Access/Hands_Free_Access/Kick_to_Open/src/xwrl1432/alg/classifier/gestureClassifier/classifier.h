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

#ifndef CLASSIFIER_H
#define CLASSIFIER_H


#ifdef __cplusplus
extern "C"
{
#endif


#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stddef.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include <float.h>


    /* OSAL definition for MEX code generation. Comment out if needed (i.e., when the PC MEX is built) */
    // #define OSAL_MEX

#ifndef OSAL_MEX
#include <kernel/dpl/HeapP.h>
#endif

/* Use one of the following defines only required for the demo*/
#define K2O_DEMO
// #define NEARRANGE_DEMO
// #define LONGRANGE_DEMO
//#define LOWPOWER_DEMO

/* Algorithm Error codes */
#define CLASSIFIER_ERRNO_BASE (-9000) /* Base error code for CLASSIFIER algorithm */
#define CLASSIFIER_EOK        (0) /* Error code: No errors */
#define CLASSIFIER_ENOMEM     (CLASSIFIER_ERRNO_BASE - 1) /* Error Code: Out of memory */


    /* Module config */
    typedef struct
    {
        int32_t num_frames; /* Number of frames */
        int32_t num_features; /* Number of features */
        int32_t num_classes; /* Number of classes */

        float   *scratchBuffer; /* Scratch memory needed for computations. Keep NULL to request internal allocation */
        uint32_t scratchBufferSizeInBytes; /* Module needs (CLASSIFIER_BUFFER_SIZE_NEEDED * sizeof(float)) bytes */
    } Classifier_moduleConfig;


    /* Declarations of the classifier API functions */
    extern void *classifier_create(Classifier_moduleConfig *config, int32_t *errCode);
    extern void  classifier_predict(void *handle, const float *features_ip, float *predictions);
    extern void  classifier_delete(void *handle);


    /* Declarations of memory allocation functions. Call these functions to allocate or free memory */
    void *classifier_malloc(uint32_t sizeInBytes);
    void  classifier_free(void *pFree, uint32_t sizeInBytes);


#ifdef __cplusplus
}
#endif

#endif /* CLASSIFIER_H */
