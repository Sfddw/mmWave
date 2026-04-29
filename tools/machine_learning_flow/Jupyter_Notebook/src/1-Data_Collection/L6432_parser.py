# ****************************************************************************
# * (C) Copyright 2020, Texas Instruments Incorporated. - www.ti.com
# ****************************************************************************
# *
# *  Redistribution and use in source and binary forms, with or without
# *  modification, are permitted provided that the following conditions are
# *  met:
# *
# *    Redistributions of source code must retain the above copyright notice,
# *    this list of conditions and the following disclaimer.
# *
# *    Redistributions in binary form must reproduce the above copyright
# *    notice, this list of conditions and the following disclaimer in the
# *     documentation and/or other materials provided with the distribution.
# *
# *    Neither the name of Texas Instruments Incorporated nor the names of its
# *    contributors may be used to endorse or promote products derived from
# *    this software without specific prior written permission.
# *
# *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
# *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
# *  PARTICULAR TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
# *  A PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT  OWNER OR
# *  CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
# *  EXEMPLARY, ORCONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
# *  PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
# *  PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
# *  LIABILITY, WHETHER IN CONTRACT,  STRICT LIABILITY, OR TORT (INCLUDING
# *  NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# *  SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
# *

# import the required Python packages
import enum
import struct
import math
import binascii
import codecs
from enum import Enum

TC_PASS = 0
TC_FAIL = 1
TC_SHORTRUN = 2



def getUint32(data):
    """!
       This function coverts 4 bytes to a 32-bit unsigned integer.

        @param data : 1-demension byte array  
        @return     : 32-bit unsigned integer
    """
    return (data[0] +
            data[1] * 256 +
            data[2] * 65536 +
            data[3] * 16777216)


def getUint16(data):
    """!
       This function coverts 2 bytes to a 16-bit unsigned integer.

        @param data : 1-demension byte array
        @return     : 16-bit unsigned integer
    """
    return (data[0] +
            data[1] * 256)


def getHex(data):
    """!
       This function coverts 4 bytes to a 32-bit unsigned integer in hex.

        @param data : 1-demension byte array
        @return     : 32-bit unsigned integer in hex
    """
    return (binascii.hexlify(data[::-1]))


def checkMagicPattern(data):
    """!
       This function check if data arrary contains the magic pattern which is the start of one mmw demo output packet.  

        @param data : 1-demension byte array
        @return     : 1 if magic pattern is found
                      0 if magic pattern is not found 
    """
    found = 0
    if (data[0] == 2 and data[1] == 1 and data[2] == 4 and data[3] == 3 and data[4] == 6 and data[5] == 5 and data[
        6] == 8 and data[7] == 7):
        found = 1
    return found


def parser_helper(data, readNumBytes):
    """!
       This function is called by parser_one_mmw_demo_output_packet() function or application to read the input buffer, find the magic number, header location, the length of frame, the number of detected object and the number of TLV contained in this mmw demo output packet.

        @param data                   : 1-demension byte array holds the the data read from mmw demo output. It ignorant of the fact that data is coming from UART directly or file read.  
        @param readNumBytes           : the number of bytes contained in this input byte array  
            
        @return headerStartIndex      : the mmw demo output packet header start location
        @return totalPacketNumBytes   : the mmw demo output packet lenght           
        @return numDetObj             : the number of detected objects contained in this mmw demo output packet          
        @return numTlv                : the number of TLV contained in this mmw demo output packet           
        @return subFrameNumber        : the sbuframe index (0,1,2 or 3) of the frame contained in this mmw demo output packet
    """

    headerStartIndex = -1

    for index in range(readNumBytes):
        if checkMagicPattern(data[index:index + 8:1]) == 1:
            headerStartIndex = index
            break

    if headerStartIndex == -1:  # does not find the magic number i.e output packet header
        totalPacketNumBytes = -1
        numDetObj = -1
        numTlv = -1
        subFrameNumber = -1
        platform = -1
        frameNumber = -1
        timeCpuCycles = -1
    else:  # find the magic number i.e output packet header
        version = getUint32(data[headerStartIndex + 8:headerStartIndex + 12:1])
        totalPacketNumBytes = getUint32(data[headerStartIndex + 12:headerStartIndex + 16:1])
        platform = getHex(data[headerStartIndex + 16:headerStartIndex + 20:1])
        frameNumber = getUint32(data[headerStartIndex + 20:headerStartIndex + 24:1])
        timeCpuCycles = getUint32(data[headerStartIndex + 24:headerStartIndex + 28:1])
        numDetObj = getUint32(data[headerStartIndex + 28:headerStartIndex + 32:1])
        numTlv = getUint32(data[headerStartIndex + 32:headerStartIndex + 36:1])
        subFrameNumber = getUint32(data[headerStartIndex + 36:headerStartIndex + 40:1])

    # print("headerStartIndex    = %d" % (headerStartIndex))
    # print("totalPacketNumBytes = %d" % (totalPacketNumBytes))
    # print("platform            = %s" % (platform))
    # print("frameNumber         = %d" % (frameNumber))
    # print("timeCpuCycles       = %d" % (timeCpuCycles))
    # print("numDetObj           = %d" % (numDetObj))
    # print("numTlv              = %d" % (numTlv))
    # print("subFrameNumber      = %d" % (subFrameNumber))

    return headerStartIndex, totalPacketNumBytes, numDetObj, numTlv, frameNumber


def parser_one_mmw_demo_output_packet(data, readNumBytes):
    """!
       This function is called by application. Firstly it calls parser_helper() function to find the start location of the mmw demo output packet, then extract the contents from the output packet.
       Each invocation of this function handles only one frame at a time and user needs to manage looping around to parse data for multiple frames.

        @param data                   : 1-demension byte array holds the the data read from mmw demo output. It ignorant of the fact that data is coming from UART directly or file read.  
        @param readNumBytes           : the number of bytes contained in this input byte array  
            
        @return result                : parser result. 0 pass otherwise fail
        @return headerStartIndex      : the mmw demo output packet header start location
        @return totalPacketNumBytes   : the mmw demo output packet lenght           
        @return numDetObj             : the number of detected objects contained in this mmw demo output packet          
        @return numTlv                : the number of TLV contained in this mmw demo output packet           
        @return subFrameNumber        : the sbuframe index (0,1,2 or 3) of the frame contained in this mmw demo output packet
        @return detectedX_array       : 1-demension array holds each detected target's x of the mmw demo output packet
        @return detectedY_array       : 1-demension array holds each detected target's y of the mmw demo output packet
        @return detectedZ_array       : 1-demension array holds each detected target's z of the mmw demo output packet
        @return detectedV_array       : 1-demension array holds each detected target's v of the mmw demo output packet
        @return detectedRange_array   : 1-demension array holds each detected target's range profile of the mmw demo output packet
        @return detectedAzimuth_array : 1-demension array holds each detected target's azimuth of the mmw demo output packet
        @return detectedElevAngle_array : 1-demension array holds each detected target's elevAngle of the mmw demo output packet
        @return detectedSNR_array     : 1-demension array holds each detected target's snr of the mmw demo output packet
        @return detectedNoise_array   : 1-demension array holds each detected target's noise of the mmw demo output packet
    """

    headerNumBytes = 40
    TLV_HEADER_SIZE = 8  # 8 byte headers = 2 x 32bit.
    PI = 3.14159265

    detectedNoise_array = []
    rangeProfile_array = []
    rangeProfile_size = 0
    result = TC_PASS
    tlvIndex = 1

    # A sum to track the frame packet length for verification for transmission integrity 
    totalLenCheck = 0   

    # call parser_helper() function to find the output packet header start location and packet size 
    (headerStartIndex, totalPacketNumBytes, numDetObj, numTlv, frameNumber) = parser_helper(data, readNumBytes)

    headerStruct = 'Q8I'
    frameHeaderLen = struct.calcsize(headerStruct)
    data = data[frameHeaderLen:]

    if headerStartIndex == -1:
        result = TC_FAIL
        print("************ Frame Fail, cannot find the magic words *****************")
    else:
        # check for errors in the header
        if headerStartIndex + totalPacketNumBytes > readNumBytes:
            result = TC_FAIL
            print("********** Frame Fail, readNumBytes may not long enough ***********")
        elif numDetObj <= 0:
            result = TC_SHORTRUN
            print("************ Frame Fail, numDetObj = %d *****************" % (numDetObj))
        else:
            while tlvIndex < numTlv:
                # Find and parse all TLV's
                # tlvStart = headerStartIndex + headerNumBytes

                tlvType1 = getUint32(data[0:4:1])
                tlvLen = getUint32(data[4:8:1])
                offset = TLV_HEADER_SIZE

                # print("Frame:", frameNumber)
                # print("    type %s" % tlvType1)
                # print("    len %d bytes" % tlvLen)

                # MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR = 302
                if tlvType1 == 302 and tlvLen < totalPacketNumBytes:
                    # TLV type 302 contains Array of profile points at 0th Doppler (stationary objects).
                    # The points represent the sum of magnitudes of received antennas expressed in Q9 format.
                    # 256 samples/chirp = 128 x 32bit samples.
                    rangeProfile_size = tlvLen / 4
                    # print (tlvLen)
                    for obj in range(int(rangeProfile_size)):
                        p = getUint32(data[offset:offset + 4:1])
                        # print(p)
                        offset = offset + 4
                        rangeProfile_array.append(p)
                    # end of for obj in range(tlvLen/2)
                data = data[TLV_HEADER_SIZE + tlvLen:]
                tlvIndex+=1

        return result, headerStartIndex, totalPacketNumBytes, numDetObj, numTlv, frameNumber, \
               rangeProfile_array, rangeProfile_size


# Decode TLV Header
def tlvHeaderDecode(data):
    print("Data: ", data)
    tlvType, tlvLength = struct.unpack('2I', data)
    print("tlvType: ", tlvType)
    print("tlvLength: ", tlvLength)
    return tlvType, tlvLength
