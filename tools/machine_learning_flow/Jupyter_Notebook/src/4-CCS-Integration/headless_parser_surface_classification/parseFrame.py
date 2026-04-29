
# Local File Imports
from parseTLVs import *
from parseCommon import *

def parseStandardFrame(frameData, DEBUG):
    headerStruct = 'Q8I'
    frameHeaderLen = struct.calcsize(headerStruct)
    tlvHeaderLength = 8
    frameNum = 0
    totalPacketLen = 0
    numDetectedObj = 0
    numTLVs = 0

    outputDict = {}
    outputDict['error'] = 0

    try:
        # Read in frame Header
        magic, version, totalPacketLen, platform, frameNum, timeCPUCycles, numDetectedObj, numTLVs, subFrameNum = struct.unpack(
            headerStruct, frameData[:frameHeaderLen])
    except:
        print('Error: Could not read frame header')
        outputDict['error'] = 1

    if DEBUG: print("\nframe, numObjs:", frameNum, numDetectedObj)
    if DEBUG: print("numTLV's:", numTLVs)

    # Move frameData ptr to start of 1st TLV
    frameData = frameData[frameHeaderLen:]

    # Save frame number to output
    outputDict['frameNum'] = frameNum
    outputDict['totalPacketLen'] = totalPacketLen

    # Initialize the point cloud struct since it is modified by multiple TLV's
    # Each point has the following: X, Y, Z, Doppler, SNR, Noise, Track index
    outputDict['pointCloud'] = np.zeros((numDetectedObj, 7), np.float64)
    # Initialize the track indexes to a value which indicates no track
    outputDict['pointCloud'][:, 6] = 255

    # Find and parse all TLV's
    for i in range(numTLVs):
        # print ("Frame Data at start of TLV: ", frameData[:10])
        try:
            tlvType, tlvLength = tlvHeaderDecode(frameData[:tlvHeaderLength])
            frameData = frameData[tlvHeaderLength:]
            # deb_gp         tlvLength = tlvLength - tlvHeaderLength     # removed for the presence demo.
            if DEBUG: print("TLV type, headerlength, datalength:", tlvType, tlvHeaderLength, tlvLength)
        except:
            print('TLV Header Parsing Failure')
            outputDict['error'] = 2
        # print ("Frame Data before tlv parse: ", frameData[:10])

        if (outputDict['error'] == 2):
            print("Ignored frame due to parsing error")
            break
        # Range Profile Major
        elif (tlvType == MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR):
            outputDict['rangeProfileMajor'] = parseRangeProfileTLV(frameData[:tlvLength])
            # print("TLV Type: MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR")
            # print(outputDict['rangeProfileMajor'])
        # Range Profile Minor
        elif (tlvType == MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MINOR):
            outputDict['rangeProfileMinor'] = parseRangeProfileTLV(frameData[:tlvLength])
        elif (tlvType == MMWDEMO_OUTPUT_MSG_SURFACE_CLASSIFICATION):
            outputDict['classifier_info'] = frameData[:tlvLength]
            outputDict['surfaceType'], outputDict['classificationResult'] = parseClassTLV(frameData[:tlvLength], tlvLength)
            print(outputDict['surfaceType'], ": ", outputDict['classificationResult'])
        else:
            print("Warning: invalid TLV type: %d" % (tlvType))

        # Move to next TLV
        frameData = frameData[tlvLength:]
    return outputDict

# Decode TLV Header
def tlvHeaderDecode(data):
    tlvType, tlvLength = struct.unpack('2I', data)
    return tlvType, tlvLength
