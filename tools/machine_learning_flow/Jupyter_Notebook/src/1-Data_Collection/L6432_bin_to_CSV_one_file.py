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
# *  EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
# *  PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
# *  PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
# *  LIABILITY, WHETHER IN CONTRACT,  STRICT LIABILITY, OR TORT (INCLUDING
# *  NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
# *  SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
# *
# ****************************************************************************

import os
import sys
import csv
# import the parser function 
from L6432_parser import parser_one_mmw_demo_output_packet

TC_PASS = 0
TC_FAIL = 1
TC_SHORTRUN = 2

##################################################################################
# INPUT CONFIGURATION
##################################################################################
# get the captured file name
if len(sys.argv) > 1:
    capturedFileFolder = sys.argv[1]
    binStart = int(sys.argv[2])
    binEnd = int(sys.argv[3])

    # Check that we have some files to parse
    # arrFiles = os.listdir(capturedFileFolder)
    arrFiles = [f for f in os.listdir(capturedFileFolder) if os.path.isfile(os.path.join(capturedFileFolder, f))]
    if len(arrFiles) < 1:
        print("No input files")
        exit(-1)
    else:
        print("Number of files: ", len(arrFiles))

else:
    print("Usage: <Folder where binaries are stored> <start bin> <end bin>")
    print("Example: L6432_bin_to_CSV.py dataset-binary/ 6 31")
    exit(-1)

##################################################################################
# parse the file list to see what we have.
##################################################################################

# init local variables
iLoop = 0

# Traverse through the input file list
while iLoop < len(arrFiles):
    totalBytesParsed = 0
    numFramesParsed = 0
    rangeProfile_size = 0
    totalPacketNumBytes = 0

    # extract some variables from the binary filename
    capturedFileName = arrFiles[iLoop]
    fileComponents = capturedFileName.split('_')
    captureClass = fileComponents[1]
    captureTime = fileComponents[2]
    captureRun = (fileComponents[3].split('.'))[0]
    iLoop += 1

    # derive the major class, grass or other
    if captureClass.find('grass') > -1:
        majorClass = 'grass'
    elif captureClass.find('not') > -1:
        majorClass = 'not'
    elif captureClass.find('NULL') > -1:
        majorClass = 'NULL'
        continue


    # create the output filenames for the rangeprofile data, label data, and folder name
    outLabelname = 'mmwave_' + captureClass + '_' + captureTime + '_' + str(binStart) + '_' + str(
        binEnd) + '_rangeprofile_' + captureRun + '.label'
    outFilename = 'mmwave_' + captureClass + '_' + str(binStart) + '_' + str(binEnd) + '_rangeprofile.csv'

    outFoldername = 'mmwave_' + captureClass + '_' + captureTime + '_' + str(binStart) + '_' + str(
        binEnd) + '_rangeprofile'

    # Open, read and close the input file.
    capturedFile = capturedFileFolder + '\\' + capturedFileName
    fp = open(capturedFile, 'rb')
    fileNumBytes = os.path.getsize(capturedFile)
    print("\nreadNumBytes: ", capturedFileName, fileNumBytes)
    # print("Range bins:", binStart, "to", binEnd)
    print("Class:", captureClass)
    # print("Run: ", captureRun)
    allBinData = fp.read()
    fp.close()

    ##################################################################################
    # USE L6432_parser.py SCRIPT TO PARSE ABOVE INPUT FILES
    ##################################################################################

    # parser_one_mmw_demo_output_packet extracts only one complete frame at a time
    # so call this in a loop till end of file
    firstFrame = True
    ignorefirstFrames = 10
    ignoreCount = 0
    frameSequenceCheck = -1
    csvfile = None

    while totalBytesParsed < fileNumBytes:
        # parser_one_mmw_demo_output_packet function already prints the
        # parsed data to stdio. So showcasing only saving the data to arrays
        # here for further custom processing
        x = fileNumBytes - totalBytesParsed
        y = allBinData[totalBytesParsed::1]

        # check if we still have enough bytes to read complete frame, and read new frame
        if x > totalPacketNumBytes:
            parser_result, \
            headerStartIndex, \
            totalPacketNumBytes, \
            numDetObj, \
            numTlv, \
            frameNumber, \
            rangeProfile_array, \
            rangeProfile_size = parser_one_mmw_demo_output_packet(y, x)
        else:
            break
        if parser_result == TC_FAIL or parser_result == TC_SHORTRUN:
            break
        # check if we need to ignore this frame.
        if firstFrame and ignoreCount != ignorefirstFrames:
            ignoreCount += 1
            totalBytesParsed += (headerStartIndex + totalPacketNumBytes)
            # numFramesParsed += 1
        else:
            # Check frame sequencing
            if frameSequenceCheck != frameNumber - 1:
                if firstFrame:
                    firstFrame = False
                    # print("First frame ", frameNumber)
                    frameSequenceCheck = frameNumber
                else:
                    print("Error in Frame sequencing: expected/got ", frameSequenceCheck + 1, frameNumber)
                    frameSequenceCheck = frameNumber    # re-sequence
                    # break
            else:
                frameSequenceCheck = frameNumber    #good

            # Check the parser result
            # print("Parser result: ", parser_result)
            if parser_result == TC_PASS:
                totalBytesParsed += (headerStartIndex + totalPacketNumBytes)
                numFramesParsed += 1

                # Dump all rangProfile objects to 2 csv files, one for the data, another for the label.
                # Treat first frame differently for init for file and header
                if numFramesParsed == 1:
                    csvfile = open(outFilename, 'a', newline='')
                    demoOutputWriter = csv.writer(csvfile, delimiter=',',
                                                  quotechar='', quoting=csv.QUOTE_NONE)
                    
                    if iLoop == 1:
                        headerList = []
                        headerList.append('t(s)')
                        binIndex = binStart
                        while binIndex <= binEnd:
                            headerList.append('bin%s' % binIndex)
                            binIndex+=1
                        demoOutputWriter.writerow(headerList)

                    csvLabel = open(outLabelname, 'w', newline='')
                    LabelOutputWriter = csv.writer(csvLabel, delimiter=',',
                                                  quotechar='', quoting=csv.QUOTE_NONE)
                    LabelOutputWriter.writerow(
                        ['Time(Seconds)', 'Length(Seconds)', 'Label(string)', 'Confidence(double)', 'Comment(string)'])

                # Extract bins and insert frame timing.
                csv_rangeProfile_array = rangeProfile_array[binStart - 1:binEnd]
                csv_rangeProfile_array.insert(0, numFramesParsed / 10)
                
                # Write one frame of data to the CSV file.
                demoOutputWriter.writerow(csv_rangeProfile_array)
            else:
                # error in parsing; exit the loop
                print("Parse error")


    # All processing done; Cleanup for this dataset
    if parser_result == TC_PASS or parser_result == TC_SHORTRUN:
        if csvfile is None:
            continue            # if we havent opened the CSVfile yet then go to next frame/loop iteration.
        else:
            csvfile.close()     # otherwise close and cleanup.

        # Complete the label file
        # if grass only then label as such. Unlabelled data stays as non-grass.
        if majorClass == 'grass':
            LabelOutputWriter.writerow([1 / 10, (numFramesParsed-1) / 10, majorClass, 1.0, captureClass])

        # for the not datasets - set the grass versus unlabelled threshold.
#        listnot = ['not_1', 'not_2', 'not_3', 'not_4']
#         if majorClass in listnot:
        if majorClass == 'not':
            LabelOutputWriter.writerow([0.12, 7.0, 'grass', 1.0, ''])
        csvLabel.close()

        print("totalBytesParsed: ", totalBytesParsed)
        print("numFramesParsed: ", numFramesParsed)
        
        # # create the new output folder for the data and label file.
        # if(os.path.isdir('dataset-csv\\' + outFoldername) == False):
        #     osString = 'mkdir dataset-csv\\' + outFoldername
        #     os.system(osString)
        # # copy output to CSV folder
        # osString = 'move ' + outFilename + ' dataset-csv\\' + outFoldername
        # os.system(osString)
        # osString = 'move ' + outLabelname + ' dataset-csv\\' + outFoldername
        # os.system(osString)
    else:
        # copy erred binary to err folder
        osString = 'move ' + capturedFile + ' dataset-binary\\err\\'
        os.system(osString)



