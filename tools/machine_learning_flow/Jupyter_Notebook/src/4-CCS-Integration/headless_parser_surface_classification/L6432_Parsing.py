import serial
import time
import logging
import struct
from enum import Enum
import math
from parseFrame import *
import csv
import shutil

# Main user parameters
UARTUserComPort = 'COM7'                               # COMport for EVM connection.
ConfigFileName = ''     # Config file sent on startup.

DEBUG = 0                                             # Debug flags for extra console prints.
CSV = 0                                                 # Enable CSV recording of data
FRAME_COUNT = 1000                                       # How many frames to collect
HEADERLENGTH = 40                                       # TLV Header length in Bytes (fixed)
frameCount = 0                                          # counting frames for inserting into CSV
OldFrameNumber = 0                                      # checking for out of sequence frames.
ErrorCount = 0                                          # error count from out of sequence frames.
UARTUserComSpeed = 115200                               # startup serial baud rate

class PointC(Enum):
    x, y, z, v, SNR = [0, 1, 2, 3, 4]


# Converts data to bytes
class convert(bytes):
    def __str__(self):
        return 'b\'{}\''.format(''.join('\\x{:02x}'.format(b) for b in self))


def connect_ports():
    global UART
    # global DATA
    try:
        UART = serial.Serial(UARTUserComPort, UARTUserComSpeed)  # x432
        # UART = serial.Serial(UARTUserComPort, 1250000)           #x432
        # DATA = serial.Serial('COM4', 921600, timeout=0)
    except Exception as e:
        print(e)


def reconnect_ports(NewBaudRate):
    global UART
    try:
        UART.close()
        UART = serial.Serial(UARTUserComPort, NewBaudRate)
    except Exception as e:
        print(e)

# Send config file to target. 
def send_cfg():
    print(f"Config file: sending {ConfigFileName}")
    try:
        config = [line.rstrip('\r\n') for line in open(ConfigFileName)]
        for i in config:
            UART.write((i + '\n').encode())
            time.sleep(0.05)
            if "baudRate 115200" in i:
                reconnect_ports(115200)
                if DEBUG: print(i)
            if "baudRate 1250000" in i:
                reconnect_ports(115200)
                if DEBUG: print(i)
            t = UART.read_all().decode()
            if DEBUG: print(t)

        # mmWResponse = UART.read_all()
        mmWResponse = read_all()
        while mmWResponse != b'Done\r\n':
            mmWResponse += read(1)
        if DEBUG: print(mmWResponse.decode())

    except NameError:
        print(f"Config file: file not found")

    print(f"Config file: sent")


# read serial port: Read all bytes currently available in the buffer of the OS
def read_all():
    output = UART.read_all()
    return convert(output)


# read serial port: Read all bytes currently available in the buffer of the OS
def read(length):
    output = UART.read(length)
    return convert(output)


# Parse the UART stream.
def parse():
    global OldFrameNumber, ErrorCount
    global frameCount

    # Look for sync word and read in header, and then totalpacket for 1st iteration.
    outputPacket = read_all()
    offset = outputPacket.find(UART_MAGIC_WORD)
    while offset == -1:
        outputPacket += read(len(UART_MAGIC_WORD))
        offset = outputPacket.find(UART_MAGIC_WORD)
    outputPacket = outputPacket[offset:]

    outputPacket += read(HEADERLENGTH - len(UART_MAGIC_WORD))
    magic, version, totalPacketLen, platform, frameNum, timeCPUCycles, numDetectedObj, numTLVs, subFrameNum = \
        struct.unpack('Q8I', outputPacket[:HEADERLENGTH])
    outputPacket += read(totalPacketLen - HEADERLENGTH)

    if CSV:
        # define the time-stamped CSV file name
        t = time.localtime()
        current_time = time.strftime("%H%M%S", t)
        CSV_FILE = 'results_' + current_time + '.csv'

        # Open and initialise the CSV file
        csvfile = open(CSV_FILE, "w", newline='')
        fieldnames = ['Frame count', 'Track ID', 'X Pos', 'Y Pos', 'Z Pos', 'Radial Speed', 'Confidence']
        writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
        writer.writeheader()
        print(f"CSVfile: writing to {CSV_FILE}")
        osString = 'mv ' + CSV_FILE + ' ./results'

    ## Loop to maintain the serial buffer for reliable frame reads.
    while frameCount < FRAME_COUNT:
        frameCount += 1

        # read frame header and TLVs for dict storage
        frameDict = parseStandardFrame(outputPacket, DEBUG)

        # Check if targets have been detected for logging into CSV.
        if 'target_list' in frameDict:
            targets = []
            numDetectedTargets, targets = parseTrackTLV(frameDict['target_list'], frameDict['tlvLength'])

            # populate the CSV file.
            if CSV:
                for i in range(numDetectedTargets):
                    writer.writerow({'Frame count': frameDict['frameNum'], 'Track ID': targets[i, 0],
                                     'X Pos': round(targets[i, 1], 2), 'Y Pos': round(targets[i, 2], 2),
                                     'Z Pos': round(targets[i, 3], 2), 'Radial Speed': round(targets[i, 8], 2),
                                     'Confidence': round(targets[i, 11], 2)})
                    print('.', end='', flush=True)

        # check for jumps in the framenumber
        if frameNum - OldFrameNumber != 1:
            ErrorCount = ErrorCount + 1
            if DEBUG: print("ErrorCount:\t%i " % ErrorCount)
        OldFrameNumber = frameNum

        # resize data buffer
        outputPacket = outputPacket[totalPacketLen:]
        outputPacket += read(len(UART_MAGIC_WORD) - len(outputPacket))

        # start to look for the next packet
        offset = outputPacket.find(UART_MAGIC_WORD)
        while offset == -1:
            outputPacket += read(len(UART_MAGIC_WORD))
            offset = outputPacket.find(UART_MAGIC_WORD)
        outputPacket = outputPacket[offset:]
        outputPacket += read(HEADERLENGTH - len(UART_MAGIC_WORD))

        # Read in the next frame of data
        magic, version, totalPacketLen, platform, frameNum, timeCPUCycles, numDetectedObj, numTLVs, subFrameNum = struct.unpack(
            'Q8I', outputPacket[:HEADERLENGTH])
        outputPacket += read(totalPacketLen - HEADERLENGTH)

    if CSV:
        csvfile.close()
        os.system(osString)
        print(f"\nCSVFile: closed and moved")


## Main
connect_ports()
while 1:
    try:
        # send_cfg()
        parse()
        UART.close()
        exit()
    except serial.SerialTimeoutException:
        print('Data could not be read')
        time.sleep(1)
