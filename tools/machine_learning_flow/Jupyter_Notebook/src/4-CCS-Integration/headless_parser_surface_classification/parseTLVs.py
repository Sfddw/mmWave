import struct
import numpy as np




# ================================================== Parsing Function For Individual TLV's ==================================================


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


surfaceTypes = (0, "SURFACE_TYPE_WET_DRY", "SURFACE_TYPE_GRASS_NOTGRASS")
liquidClass = ("DRY", "WET")
grassClass = ("NOTGRASS", "GRASS")

def parseClassTLV(tlvData, tlvLength):
    ## TlvData = header + length + type(4) + result(4)
    classStruct = 'If'
    surfaceType, classificationResult = struct.unpack(classStruct, tlvData[:tlvLength])
    if classificationResult > 0.5:
        classificationResult = 1
    else:
        classificationResult = 0
    if surfaceType == 1:
        return surfaceTypes[surfaceType], liquidClass[int(classificationResult)]
    elif surfaceType == 2:
        return surfaceTypes[surfaceType], grassClass[int(classificationResult)]

