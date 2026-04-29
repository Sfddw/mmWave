import struct
import sys
import serial
import binascii
import time
import numpy as np
import math

import os
import datetime

# Local File Imports
from parseTLVs import *
from gui_common import *
import global_settings

totalPacketLen = 0

def parseStandardFrame(frameData):
    headerStruct = 'Q8I'
    frameHeaderLen = struct.calcsize(headerStruct)
    tlvHeaderLength = 8
    outputDict = {}
    outputDict['error'] = 0

    try:
        # Read in frame Header
        magic, version, totalPacketLen, platform, frameNum, timeCPUCycles, numDetectedObj, numTLVs, subFrameNum = struct.unpack(headerStruct, frameData[:frameHeaderLen])
    except:
        print('Error: Could not read frame header')
        outputDict['error'] = 1
    
    # Move frameData ptr to start of 1st TLV    
    frameData = frameData[frameHeaderLen:]
    # Save frame number to output
    outputDict['frameNum'] = frameNum
    outputDict['numTLVs'] = numTLVs
    outputDict['numDetectedObj'] = numDetectedObj

    # Initialize the point cloud struct since it is modified by multiple TLV's
    # Each point has the following: X, Y, Z, Doppler, SNR, Noise, Track index
    outputDict['pointCloud'] = np.zeros((numDetectedObj, 7), np.float64)

    # if global_settings.demo_type == DEMO_NAME_HECR:
    outputDict['detObj_compact'] = np.zeros((numDetectedObj, 4))

    # Initialize the track indexes to a value which indicates no track
    outputDict['pointCloud'][:, 6] = 255
    
    # Defining the default dictionary for tracked data. Gets overwritten in case Track TLV is found
    outputDict['trackedObj'] = nullTracker()
    status = 1
    # Find and parse all TLV's
    for i in range(numTLVs):
        try:
            tlvType, tlvLength = tlvHeaderDecode(frameData[:tlvHeaderLength])
            outputDict['tlvType'] = tlvType
            frameData = frameData[tlvHeaderLength:]
        except:
            print('TLV Header Parsing Failure')
            outputDict['error'] = 2

        if (outputDict['error'] == 2):
            print("Ignored frame due to parsing error")
            break
        # Detected Points
        if (tlvType == MMWDEMO_OUTPUT_MSG_DETECTED_POINTS):
            outputDict['numDetectedPoints'], outputDict['pointCloud'] = parsePointCloudTLV(frameData[:tlvLength], tlvLength, outputDict['pointCloud'])
            demo = global_settings.demo_type
            # if demo == DEMO_NAME_OOB_2944:
            #     outputDict['detObj_compact'], outputDict['byteVecIdx_compact'] = getDetObj(frameData[:tlvLength], numDetectedObj, 0, tlvLength)

        elif(tlvType == MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO):
            outputDict['pointCloud'] = parseSideInfoTLV(frameData[:tlvLength], tlvLength, outputDict['pointCloud'])
        
        # Range Profile
        elif (tlvType == MMWDEMO_OUTPUT_MSG_RANGE_PROFILE):
            outputDict['rangeProfile'] = parseRangeProfileTLV(frameData[:tlvLength])

        elif(tlvType == MMWDEMO_OUTPUT_MSG_NOISE_PROFILE):
            pass
        
        elif (tlvType == MMWDEMO_OUTPUT_MSG_AZIMUT_STATIC_HEAT_MAP):
            pass

        elif (tlvType == MMWDEMO_OUTPUT_MSG_RANGE_DOPPLER_HEAT_MAP):
            pass
        
        elif (tlvType == MMWDEMO_OUTPUT_MSG_STATS):
            pass

        elif (tlvType == MMWDEMO_OUTPUT_MSG_AZIMUT_ELEVATION_STATIC_HEAT_MAP):
            pass
        
        elif (tlvType == MMWDEMO_OUTPUT_MSG_TEMPERATURE_STATS):
            pass

        #Ransac Filter mask for moving object detection
        elif (tlvType == MMWDEMO_OUTPUT_MSG_RANSAC_FILTER_MASK):
            time.sleep(0.02)
            if tlvLength >= OBJ_RANSAC_FILTER_BYTES*numDetectedObj:
                outputDict['detObj_RansacFilter'], outputDict['byteVecIdx_Ransac'] = getRansacFilter(frameData[:tlvLength], numDetectedObj, 0,tlvLength)
        
        #Tracking TLV
        elif(tlvType == MMWDEMO_OUTPUT_MSG_TRACKER):
            if tlvLength >= OBJ_TRACKER_STRUCT_SIZE_BYTES_TARGET:
                outputDict['trackedObj'], outputDict['byteVecIdx'] = getTracker(frameData[:tlvLength],0,tlvLength) #0 byteVecidx
        
        #Output SNR TLV
        elif (tlvType == MMWDEMO_OUTPUT_SNR):
            pass
        
        #Compact point cloud - range, elev and azim information
        elif (tlvType == MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_COMPACT):
            if global_settings.demo_type == DEMO_NAME_HECR:
                outputDict['detObj_compact'], outputDict['byteVecIdx_compact'] = getDetObjCompact(frameData[:tlvLength], numDetectedObj, 0, tlvLength)

        else:
            print ("Warning: invalid TLV type:",(tlvType))
            status = -1
            continue
        # Move to next TLV
        frameData = frameData[tlvLength:]
    return outputDict, status

# Decode TLV Header
def tlvHeaderDecode(data):
    tlvType, tlvLength = struct.unpack('2I', data)
    return tlvType, tlvLength

