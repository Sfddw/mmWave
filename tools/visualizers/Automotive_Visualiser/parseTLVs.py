import struct
import sys
import serial
import binascii
import time
import numpy as np
import math
import os
import datetime
import numpy
import copy
# Local File Imports
from gui_common import *

OBJ_RANSAC_FILTER_BYTES = 1
OBJ_TRACKER_STRUCT_SIZE_BYTES_TARGET = 40
OBJ_STRUCT_SIZE_BYTES = 16
OBJ_STRUCT_SIZE_BYTES_COMPACT = 8

# ================================================== Common Helper Functions ==================================================

# Convert 3D Spherical Points to Cartesian
# Assumes sphericalPointCloud is an numpy array with at LEAST 3 dimensions
# Order should be Range, Elevation, Azimuth
def sphericalToCartesianPointCloud(sphericalPointCloud):
    shape = sphericalPointCloud.shape
    cartestianPointCloud = sphericalPointCloud.copy()
    if (shape[1] < 3):
        print('Error: Failed to convert spherical point cloud to cartesian due to numpy array with too few dimensions')
        return sphericalPointCloud

    # Compute X
    # Range * sin (azimuth) * cos (elevation)
    cartestianPointCloud[:,0] = sphericalPointCloud[:,0] * np.sin(sphericalPointCloud[:,1]) * np.cos(sphericalPointCloud[:,2]) 
    # Compute Y
    # Range * cos (azimuth) * cos (elevation)
    cartestianPointCloud[:,1] = sphericalPointCloud[:,0] * np.cos(sphericalPointCloud[:,1]) * np.cos(sphericalPointCloud[:,2]) 
    # Compute Z
    # Range * sin (elevation)
    cartestianPointCloud[:,2] = sphericalPointCloud[:,0] * np.sin(sphericalPointCloud[:,2])
    return cartestianPointCloud


# ================================================== Parsing Function For Individual TLV's ==================================================

# Point Cloud TLV from SDK
def parsePointCloudTLV(tlvData, tlvLength, pointCloud):
    pointStruct = '4f'  # X, Y, Z, and Doppler
    pointStructSize = struct.calcsize(pointStruct)
    numPoints = int(tlvLength/pointStructSize)

    for i in range(numPoints):
        try:
            x, y, z, doppler = struct.unpack(pointStruct, tlvData[:pointStructSize])
        except:
            numPoints = i
            print('Error: Point Cloud TLV Parser Failed')
            break
        tlvData = tlvData[pointStructSize:]
        pointCloud[i,0] = x 
        pointCloud[i,1] = y
        pointCloud[i,2] = z
        pointCloud[i,3] = doppler
    return numPoints, pointCloud
# Side info TLV from SDK
def parseSideInfoTLV(tlvData, tlvLength, pointCloud):
    pointStruct = '2H'  # Two unsigned shorts: SNR and Noise
    pointStructSize = struct.calcsize(pointStruct)
    numPoints = int(tlvLength/pointStructSize)

    for i in range(numPoints):
        try:
            snr, noise = struct.unpack(pointStruct, tlvData[:pointStructSize])
        except:
            numPoints = i
            print('Error: Side Info TLV Parser Failed')
            break
        tlvData = tlvData[pointStructSize:]
        # SNR and Noise are sent as uint16_t which are measured in 0.1 dB Steps
        pointCloud[i,4] = snr * 0.1
        pointCloud[i,5] = noise * 0.1
    return pointCloud

# Range Profile Parser
# MMWDEMO_OUTPUT_MSG_RANGE_PROFILE
def parseRangeProfileTLV(tlvData):
    rangeProfile = []
    rangeDataStruct = 'I' # Every range bin gets a uint32_t
    rangeDataSize = struct.calcsize(rangeDataStruct)

    numRangeBins = int(len(tlvData)/rangeDataSize)
    for i in range(numRangeBins):
        # Read in single range bin data
        try:
            rangeBinData = struct.unpack(rangeDataStruct, tlvData[:rangeDataSize])
        except:
            print(f'Error: Range Profile TLV Parser Failed To Parse Range Bin Number ${i}')
            break
        rangeProfile.append(rangeBinData[0])

        # Move to next value
        tlvData = tlvData[rangeDataSize:]
    return rangeProfile

#Class defn for Object detection
class getDetObject:
    x = None
    y = None
    z = None
    doppler = None
    numObj = 0
    range = None
    azimSPQ = None
    elevSPQ = None
    rangeIdx= 0
    dopplerIdx = None

detObj = getDetObject()

#Class defn for tracking object
class trackObject:
    posX = None
    posY = None
    posZ = None
    velX = None
    velY = None
    velZ = None
    accX = None
    accY = None 
    accZ = None
    state = None
    numTLV = 0
    range = []
    doppler = []
trackObj = trackObject()

#Class definition for Ransac Filter mask
class getDetObject_RansacFilter:
    RansacFilter=[]

Ransac_Filter_obj = getDetObject_RansacFilter()

#Object detection function
def getDetObj(bytevec, numDetectedObj, idx, tlvLen):
    detObj.x = []
    detObj.y = []
    detObj.z = []
    detObj.doppler = []
    detObj.numObj = 0
    detObj.range = []
    len_bytevec = len(bytevec)
    if len_bytevec < idx + 4:
        idx = len_bytevec
    if tlvLen > 0:
        detObj.numObj = numDetectedObj
        if len_bytevec < idx + detObj.numObj*OBJ_STRUCT_SIZE_BYTES:
            detObj.numObj = 0
            idx = len_bytevec
        bytes = bytevec[idx:detObj.numObj*OBJ_STRUCT_SIZE_BYTES+idx]
        idx = idx + detObj.numObj*OBJ_STRUCT_SIZE_BYTES
        bytes = np.reshape(bytes, (detObj.numObj,OBJ_STRUCT_SIZE_BYTES))
        bytesToWordFac = np.array([1, 256, 65536, 16777216]).transpose()
        #Extracting 4 bits and multiplying by corresponding multiplier and adding the result together for each object
        detObj.x = int(bytes[:,0:4] @ bytesToWordFac)
        detObj.y = int(bytes[:,4:8] @ bytesToWordFac)
        detObj.z = int(bytes[:,8:12] @ bytesToWordFac)
        detObj.doppler = int(bytes[:,12:16] @ bytesToWordFac)
        detObj.range = np.sqrt(np.multiply(detObj.y,detObj.y)+ np.multiply(detObj.x,detObj.x) + np.multiply(detObj.z,detObj.z))
    return detObj, idx

def getRansacFilter(bytevec, numDetectedObj, idx, tlvLength):
   
    len_bytevec = len(bytevec)
    if len_bytevec < idx + 2:
        idx = len_bytevec
    if tlvLength > 0:
        detObj_RansacFilter_numObj = numDetectedObj
        if len_bytevec < idx + detObj_RansacFilter_numObj*OBJ_RANSAC_FILTER_BYTES:
            detObj_RansacFilter_numObj = 0; 
            idx = len_bytevec
        bytes = bytevec[0:detObj_RansacFilter_numObj*OBJ_RANSAC_FILTER_BYTES]
        idx = idx + detObj_RansacFilter_numObj*OBJ_RANSAC_FILTER_BYTES
        bytes = np.reshape(bytes, (OBJ_RANSAC_FILTER_BYTES,detObj_RansacFilter_numObj))
        Ransac_Filter_obj.RansacFilter = bytes[0,:]        
    return Ransac_Filter_obj, idx

def getDetObjCompact(bytevec, numDetectedObj, idx, tlvLength):
    detObj.azimSPQ = []
    detObj.elevSPQ = []
    detObj.rangeIdx = []
    detObj.dopplerIdx = []
    detObj.numObj = 0
    len_bytevec = len(bytevec)
    if len_bytevec < idx + 4:
        idx = len_bytevec
    if tlvLength > 0:
        detObj.numObj = numDetectedObj
        if len_bytevec < idx + detObj.numObj*OBJ_STRUCT_SIZE_BYTES_COMPACT:
            detObj.numObj = 0; 
            idx = len_bytevec
        bytes = bytevec[0:int(detObj.numObj*OBJ_STRUCT_SIZE_BYTES_COMPACT)]
        idx = idx + detObj.numObj*OBJ_STRUCT_SIZE_BYTES_COMPACT
        bytes = np.reshape(bytes, ( detObj.numObj,OBJ_STRUCT_SIZE_BYTES_COMPACT))
        array_mul = np.matrix([1,256]).transpose()
        #Extracting 2 bits and multiplying by corresponding multiplier and adding the result together for each object
        detObj.azimSPQ =bytes[:,0:2]@array_mul
        for i in range(detObj.numObj):
            if (detObj.azimSPQ[i]>32767 ): #In case of overflow
                detObj.azimSPQ[i] = detObj.azimSPQ[i] - 65536
        detObj.elevSPQ =bytes[:,2:4]@array_mul
        for i in range(detObj.numObj):
            if (detObj.elevSPQ[i]>32767 ): #In case of overflow
                detObj.elevSPQ[i] = detObj.elevSPQ[i] - 65536
        #Extracting 2 bits and multiplying by corresponding multiplier and adding the result together for each object
        detObj.rangeIdx = np.array(bytes[:,4:6])@array_mul #[detObj.rangeIdx (typecast(uint8([bytes(5:6,i)]),'int16'))];
        
        #Extracting 2 bits and multiplying by corresponding multiplier and adding the result together for each object
        detObj.dopplerIdx = np.array(bytes[:,6:8])@array_mul #[detObj.dopplerIdx (typecast(uint8([bytes(7:8,i)]),'int16'))];
        for i in range(detObj.numObj):
            if (detObj.dopplerIdx[i]>32767 ):#In case of overflow
                detObj.dopplerIdx[i] = detObj.dopplerIdx[i] - 65536
        
        rangeStep = 1.32637119
        dopplerStep = 0.106392793
        
        azimSinPhase = np.double(detObj.azimSPQ)/32767.0 

        try:
            for i in range(detObj.numObj):
                    if (abs(azimSinPhase[i])>1): #In case of overflow
                        azimSinPhase[i]=0
        
            azimCosPhase = np.sqrt(1 - np.multiply(azimSinPhase,azimSinPhase))
            elevSinPhase = np.double(detObj.elevSPQ)/32767.0; 
            for i in range(detObj.numObj):
                    if (abs(elevSinPhase[i])>1): #In case of overflow
                        elevSinPhase[i]=0 
            elevCosPhase = np.sqrt(1 - np.multiply(elevSinPhase,elevSinPhase))
            detObj.range = np.double(detObj.rangeIdx) * rangeStep # index*resolution
            detObj.z = np.multiply((detObj.range),(elevSinPhase)) # z = r*sin(elev)
            detObj.x = np.multiply(np.multiply(detObj.range , elevCosPhase), azimSinPhase) #x = r*cos(elev)*sin(azim)
            detObj.y = np.multiply(np.multiply(detObj.range , elevCosPhase), azimCosPhase) #y = r*cos(elev)*cos(azim)
            detObj.doppler = np.double(detObj.dopplerIdx) * dopplerStep # index*resolution
        except IndexError as e:
            print("Index Error: ")
    det_obj = copy.deepcopy(detObj)
    return det_obj, idx

#Function for default Tracker object data. Initialising to None. 
def nullTracker():
    trackObj.posX = None
    trackObj.posY = None
    trackObj.posZ = None
    trackObj.velX = None
    trackObj.velY = None
    trackObj.velZ = None
    trackObj.accX = None
    trackObj.accY = None
    trackObj.accZ = None
    trackObj.state = None
    trackObj.range = None
    trackObj.doppler = None
    trackObj.numTLV = 0
    return trackObj

def getTracker(bytevec, idx, tlvLen):
    
   
    trackObj.posX = []
    trackObj.posY = []
    trackObj.posZ = []
    trackObj.velX = []
    trackObj.velY = []
    trackObj.velZ = []
    trackObj.accX = []
    trackObj.accY = []
    trackObj.accZ = []
    trackObj.state = []
    trackObj.range = []
    trackObj.doppler = []
    len_bytevec = len(bytevec)
    if len_bytevec < idx + 4:
        idx = len_bytevec
    if tlvLen > 0:
        trackObj.numTLV = tlvLen/OBJ_TRACKER_STRUCT_SIZE_BYTES_TARGET
        if len_bytevec < idx + trackObj.numTLV*OBJ_TRACKER_STRUCT_SIZE_BYTES_TARGET:
            trackObj.numTLV = 0
            idx = len_bytevec
        bytes = bytevec[0:int(trackObj.numTLV*OBJ_TRACKER_STRUCT_SIZE_BYTES_TARGET)]
        idx = idx + trackObj.numTLV*OBJ_TRACKER_STRUCT_SIZE_BYTES_TARGET
        bytes = np.reshape(bytes, (int(trackObj.numTLV),int(OBJ_TRACKER_STRUCT_SIZE_BYTES_TARGET)))
        bytesToWordFac = np.matrix([1,256,65536,16777216]).transpose()
        #Extracting 4 bits and multiplying by corresponding multiplier and adding the result together for each object
        trackObj.posX = (np.uint32(bytes[:,0:4] @ bytesToWordFac)).view(np.single)
        trackObj.posY = (np.uint32(bytes[:,4:8] @ bytesToWordFac)).view(np.single)
        trackObj.posZ =(np.uint32(bytes[:,8:12] @ bytesToWordFac)).view(np.single)
        trackObj.velX =(np.uint32(bytes[:,12:16] @ bytesToWordFac)).view(np.single)
        trackObj.velY =(np.uint32(bytes[:,16:20] @ bytesToWordFac)).view(np.single)
        trackObj.velZ =(np.uint32(bytes[:,20:24] @ bytesToWordFac)).view(np.single)
        trackObj.accX =(np.uint32(bytes[:,24:28] @ bytesToWordFac)).view(np.single)
        trackObj.accY =(np.uint32(bytes[:,28:32] @ bytesToWordFac)).view(np.single)
        trackObj.accZ =(np.uint32(bytes[:,32:36] @ bytesToWordFac)).view(np.single)
        trackObj.state =(np.uint32(bytes[:,36:40] @ bytesToWordFac)).view(np.single)
        #Getting range and doppler of tracked object
        trackObj.range = np.sqrt(np.multiply(trackObj.posY,trackObj.posY) + np.multiply(trackObj.posX,trackObj.posX))
        trackObj.doppler = (np.multiply(trackObj.velY,trackObj.posY) + np.multiply(trackObj.velX,trackObj.posX))/trackObj.range
    tracked_obj = copy.deepcopy(trackObj)
    return tracked_obj, idx
