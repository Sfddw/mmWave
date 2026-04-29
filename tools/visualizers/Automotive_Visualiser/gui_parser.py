# ----- Imports -------------------------------------------------------

# Standard Imports
import struct
import serial
import time
import numpy as np
import math
import datetime
import pdb
import time

# Local Imports
from parseFrame import *
import global_settings

# Flag to check if cfg file was sent or if default cfg was used
cfg_flag = 0

# Default is (f). Once initialize, call connectComPorts(self, cliComPort, DataComPort) to connect to device com ports.
# Then call readAndParseUart() to read one frame of data from the device. The gui this is packaged with calls this every frame period.
# readAndParseUart() will return all radar detection and tracking information.
class uartParser():
    def __init__(self, type='SDK Out of Box Demo'):
        # Set this option to 1 to save UART output from the radar device
        self.saveBinary = 1
        self.replay = 0
        self.binData = bytearray(0)
        self.uartCounter = 0
        self.framesPerFile = 500
        self.first_file = True

        self.filepath = datetime.datetime.now().strftime("%m_%d_%Y_%H_%M_%S")
        if type in AWR2944_DEMO_TYPES:
            self.parserType = "DoubleCOMPort"
        elif type == "Replay":
            self.replay = 1
        else:
            print("ERROR, unsupported demo type selected!")

        # Data storage
        self.now_time = datetime.datetime.now().strftime('%Y%m%d-%H%M')

    def WriteFile(self, data):

        filepath = self.now_time + '.bin'
        objStruct = '6144B'
        objSize = struct.calcsize(objStruct)
        binfile = open(filepath, 'ab+')  # open binary file for append
        binfile.write(bytes(data))
        binfile.close()
        print(filepath)

    # This function is always called - first read the UART, then call a function to parse the specific demo output
    # This will return 1 frame of data. This must be called for each frame of data that is expected. It will return a dict containing all output info
    # Point Cloud and Target structure are liable to change based on the lab. Output is always cartesian.
    # DoubleCOMPort means this function refers to the xWRx843 family of devices.
    def readAndParseUartDoubleCOMPort(self, Capture_state, Playback_state):
        # print('Reading Data From UART')
        if Capture_state == True:
            self.saveBinary = 1
        else:
            self.saveBinary = 0
        self.fail = 0
        if (self.replay):
            return self.replayHist()
        self.playback_flag = Playback_state
        # Find magic word, and therefore the start of the frame
        index = 0
        magicByte = self.dataCom.read(1)
        frameData = bytearray(b'')
        while (1):
            # If the device doesnt transmit any data, the COMPort read function will eventually timeout
            # Which means magicByte will hold no data, and the call to magicByte[0] will produce an error
            # This check ensures we can give a meaningful error
            if (len(magicByte) < 1):
                print("ERROR: No data detected on COM Port, read timed out")
                print("\tBe sure that the device is in the proper mode, and that the cfg you are sending is valid")
                magicByte = self.dataCom.read(1)

            # Found matching byte
            elif (magicByte[0] == UART_MAGIC_WORD[index]):
                index += 1
                frameData.append(magicByte[0])
                if (index == 8):  # Found the full magic word
                    break
                magicByte = self.dataCom.read(1)

            else:
                # When you fail, you need to compare your byte against that byte (ie the 4th) AS WELL AS compare it to the first byte of sequence
                # Therefore, we should only read a new byte if we are sure the current byte does not match the 1st byte of the magic word sequence
                if (index == 0):
                    magicByte = self.dataCom.read(1)
                index = 0  # Reset index
                frameData = bytearray(b'')  # Reset current frame data

        # Read in version from the header
        versionBytes = self.dataCom.read(4)

        frameData += bytearray(versionBytes)

        # Read in length from header
        lengthBytes = self.dataCom.read(4)
        frameData += bytearray(lengthBytes)
        frameLength = int.from_bytes(lengthBytes, byteorder='little')

        # Subtract bytes that have already been read, IE magic word, version, and length
        # This ensures that we only read the part of the frame in that we are lacking
        frameLength -= 16

        # Read in rest of the frame
        frameData += bytearray(self.dataCom.read(frameLength))
        # If save binary is enabled
        if (self.saveBinary == 1):

            self.binData += frameData
            # Save data every framesPerFile frames
            self.uartCounter += 1
            # First file requires the path to be set up
            if (self.first_file is True):

                if (os.path.exists('Stored Data/') == False):
                    # Note that this will create the folder in the caller's path, not necessarily in the Industrial Viz Folder                        
                    os.mkdir('Stored Data/')
                self.first_file = False
            toSave = bytes(self.binData)
            fileName = 'Stored Data/' + '/ByteData_' + self.filepath + '.bin'
            bfile = open(fileName, 'ab')
            bfile.write(toSave)
            bfile.close()
            # Reset binData and missed frames
            self.binData = []

        # frameData now contains an entire frame, send it to parser
        if (self.parserType == "DoubleCOMPort"):
            # Write frame data
            if self.playback_flag == 1:
                pass
            outputDict, status = parseStandardFrame(frameData)
        else:
            print('FAILURE: Bad parserType')
        # print("\n\n")
        # print(outputDict)
        return outputDict

    # This function is identical to the readAndParseUartDoubleCOMPort function, but it's modified to work for SingleCOMPort devices in the xWRLx432 family
    def readAndParseUartSingleCOMPort(self, Capture_state, Playback_state):
        # Reopen CLI port
        if (self.cliCom.isOpen() == False):
            print("Reopening Port")
            self.cliCom.open()

        if Capture_state == True:
            self.saveBinary = 1
        else:
            self.saveBinary = 0
        self.fail = 0
        if (self.replay):
            return self.replayHist()

        # Find magic word, and therefore the start of the frame
        index = 0
        magicByte = self.cliCom.read(1)
        frameData = bytearray(b'')
        while (1):
            # If the device doesnt transmit any data, the COMPort read function will eventually timeout
            # Which means magicByte will hold no data, and the call to magicByte[0] will produce an error
            # This check ensures we can give a meaningful error
            if (len(magicByte) < 1):
                print("ERROR: No data detected on COM Port, read timed out")
                print("\tBe sure that the device is in the proper mode, and that the cfg you are sending is valid")
                magicByte = self.cliCom.read(1)

            # Found matching byte
            elif (magicByte[0] == UART_MAGIC_WORD[index]):
                index += 1
                frameData.append(magicByte[0])
                if (index == 8):  # Found the full magic word
                    break
                magicByte = self.cliCom.read(1)

            else:
                # When you fail, you need to compare your byte against that byte (ie the 4th) AS WELL AS compare it to the first byte of sequence
                # Therefore, we should only read a new byte if we are sure the current byte does not match the 1st byte of the magic word sequence
                if (index == 0):
                    magicByte = self.cliCom.read(1)
                index = 0  # Reset index
                frameData = bytearray(b'')  # Reset current frame data

        # Read in version from the header
        versionBytes = self.cliCom.read(4)

        frameData += bytearray(versionBytes)

        # Read in length from header
        lengthBytes = self.cliCom.read(4)
        frameData += bytearray(lengthBytes)
        frameLength = int.from_bytes(lengthBytes, byteorder='little')

        # Subtract bytes that have already been read, IE magic word, version, and length
        # This ensures that we only read the part of the frame in that we are lacking
        frameLength -= 16

        # Read in rest of the frame
        frameData += bytearray(self.cliCom.read(frameLength))

        # If save binary is enabled
        if (self.saveBinary == 1):
            self.binData += frameData
            # Save data every framesPerFile frames
            self.uartCounter += 1
            if (self.uartCounter % self.framesPerFile == 0):
                # First file requires the path to be set up
                if (self.first_file is True):
                    if (os.path.exists('binData/') == False):
                        # Note that this will create the folder in the caller's path, not necessarily in the Industrial Viz Folder                        
                        os.mkdir('binData/')
                    os.mkdir('binData/' + self.filepath)
                    self.first_file = False
                toSave = bytes(self.binData)
                fileName = 'binData/' + self.filepath + '/ByteData' + '.bin'
                bfile = open(fileName, 'wb')
                bfile.write(toSave)
                bfile.close()
                # Reset binData and missed frames
                self.binData = []

        # frameData now contains an entire frame, send it to parser
        if (self.parserType == "SingleCOMPort"):
            outputDict, status = parseStandardFrame(frameData)
        else:
            print('FAILURE: Bad parserType')

        return outputDict

    # Find various utility functions here for connecting to COM Ports, send data, etc...
    # Connect to com ports
    # Call this function to connect to the comport. This takes arguments self (intrinsic), cliCom, and dataCom. No return, but sets internal variables in the parser object.
    def connectComPorts(self, cliCom, dataCom, cliComBaudrate=115200, dataComBaudrate=3125000):
        self.cliCom = serial.Serial(cliCom, cliComBaudrate, parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE, timeout=1)
        self.dataCom = serial.Serial(dataCom, dataComBaudrate, parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                                     timeout=1)
        self.dataCom.reset_output_buffer()
        print('Connected')

    # Separate connectComPort (not PortS) for IWRL6432 because it only uses one port
    def connectComPort(self, cliCom, cliComBaudrate=115200):
        # Longer timeout time for IWRL6432 to support applications with low power / low update rate
        self.cliCom = serial.Serial(cliCom, cliComBaudrate, parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE, timeout=4)
        self.cliCom.reset_output_buffer()
        print('Connected (one port)')

    def disconnectComPorts(self):
        if self.cliCom.is_open == True:
            self.cliCom.close()
            print('CLI COM Port Disconnected')
        if self.dataCom.is_open == True:
            self.dataCom.close()
            print('DATA COM Port Disconnected')

    # send cfg over uart
    def sendCfg(self, cfg):
        global cfg_flag
        cfg_flag = 1
        # Ensure each line ends in \n for proper parsing
        for i, line in enumerate(cfg):
            # Remove empty lines from cfg
            if line == '\n':
                cfg.remove(line)
            # add a newline to the end of every line (protects against last line not having a newline at the end of it)
            elif line[-1] != '\n':
                cfg[i] = cfg[i] + '\n'
        print(f'Sending Configuration with baudrate {self.cliCom.baudrate}')
        for line in cfg:
            time.sleep(0.2)  # Line delay

            if (self.cliCom.baudrate == 1250000):
                for char in [*line]:
                    time.sleep(.001)  # Character delay. Required for demos which are 1250000 baud by default else characters are skipped
                    self.cliCom.write(char.encode())
            else:
                command = line.split()
                if command[0] == 'sensorStop' or command[0] == 'sensorStart':
                    pass
                else:
                    self.cliCom.write(line.encode('utf-8'))
            # ack = self.cliCom.readline()
            # print('ACK 1:',ack)
            # ack = self.cliCom.readline()
            # print('ACK 2:',ack)
            # splitLine = line.split()
            # if(splitLine[0] == "baudRate"): # The baudrate CLI line changes the CLI baud rate on the next cfg line to enable greater data streaming off the IWRL device.
            #     try:
            #         self.cliCom.baudrate = int(splitLine[1])
            #     except:
            #         print("Error - Invalid baud rate")
            #         sys.exit(1)
        print('Configuration Sent Successfully')
        # Give a short amount of time for the buffer to clear
        # time.sleep(0.03)
        self.cliCom.reset_input_buffer()
        # NOTE - Do NOT close the CLI port because 6432 will use it after configuration

    def retcfgstate():
        global cfg_flag
        return cfg_flag

    def retcfgfile():
        global cfg_dummy
        return cfg_dummy

    # send single command to device over UART Com.
    def sendLine(self, line):
        self.cliCom.write(line.encode('utf-8'))
        time.sleep(0.05)
        ack = self.cliCom.readline()
        print(ack)
        # ack = self.cliCom.readline()
        # print(ack)


def getBit(byte, bitNum):
    mask = 1 << bitNum
    if (byte & mask):
        return 1
    else:
        return 0
