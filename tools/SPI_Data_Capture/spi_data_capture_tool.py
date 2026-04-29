import sys, time, ftd2xx as ftd
import numpy as np
import os
import glob
import sys
import readchar
import serial
import serial.tools.list_ports
import tkinter as tk
from tkinter import filedialog

######################## Configuration bytestrings ######################################################
FTDI_CFG_60MHZ_SYSCLK = b'\x8A'         # AN108 6.1:   Disable Clk Divide by 5, resulting in 60MHz system clock
FTDI_CFG_NO_ADAPT_CLK = b'\x97'         # AN108 6.10:  Turn Off Adaptive clocking
FTDI_CFG_NO_3PHAS_CLK = b'\x8D'         # AN108 6.4:   Disable 3 Phase Data Clocking
FTDI_CFG_SET_CLK_DIV  = b'\x86'         # AN108 3.8.2: Set clk divisor, [0x86,0xValueL,0xValueH]
FTDI_CFG_NO_LOOPBACK  = b'\x85'         # AN108 3.7.2: Disconnect TDI to TDO for Loopback
FTDI_CFG_SPI_4PIN_CFG = b'\x80\x08\x0B' # AN108 3.6.1: Set Data bits LowByte [0x80,0xValue,0xDirection] (value and direction are bitmasks for FTDI pins)
FTDI_CFG_SPI_WITH_GPIO = b'\x80\x08\x09'# AN108 3.6.1: Set Data bits LowByte [0x80,0xValue,0xDirection] (value and direction are bitmasks for FTDI pins)

######################### Command bytestrings ############################################################
FTDI_CMD_CS_LOW       = b'\x80\x00\x0B' # AN108 3.6.1: Set Data bits LowByte [0x80,0xValue,0xDirection] (value and direction are bitmasks for FTDI pins)
FTDI_CMD_CS_HIGH      = b'\x80\x08\x0B' # AN108 3.6.1: Set Data bits LowByte [0x80,0xValue,0xDirection] (value and direction are bitmasks for FTDI pins)
FTDI_CMD_WRITE_BYTES  = b'\x11'         # AN108 3.3.2: Clock Data Bytes Out on -ve clock edge MSB first (no read) [0x11,LengthL,LengthH,byte0,...,byteN]
FTDI_CMD_READ_BYTES   = b'\x20'         # AN108 3.3.5: Clock Data Bytes In on +ve clock edge MSB first (no write) [0x20,LengthL,LengthH]
FTDI_CMD_RW_BYTES     = b'\x31'         # AN108 3.3.9: Clock Data Bytes In on +ve and Out on -ve MSB first [0x20,LengthL,LengthH,byte0,...,byteN]
FTDI_CMD_READ_BITS    = b'\x81'         # AN108 3.6.3: Read Data bits LowByte, read the current state of the first 8 pins and send back 1 byte

FTDI_MAX_SIZE = 65536

########################## GLOBALS ######################################################################
res1_temp=[] 
fin_list=[]
count_parts=0

######################### Write the FTDI command bytestring #############################################
#   buf     - can be a bytestring (ex. b'\x00\x01\x02') or a list of ints (ex [0,1,2])
#   len     - from [1,65536] 
#   returns - the FTDI command bytestring
def spi_write_byte(buf, len):
    if (len > 0x10000 or len < 1):
        raise ValueError('len cannot be greater than 65536 or less than 1')
    
    # According to AN108 3.3.2, length of 0x0000 = 1 byte, 0x0001 = 2 bytes, etc., hence 'len - 1'
    little_end_len = int(len - 1).to_bytes(2,'little') 
    b_str = bytes(buf[:len])
    return FTDI_CMD_CS_LOW + FTDI_CMD_WRITE_BYTES + little_end_len + b_str + FTDI_CMD_CS_HIGH
######################## Read the FTDI command bytestring ###############################################
#   len     - from [1,65536]
#   returns - the FTDI command bytestring
def spi_read_bytestring(len):
    if (len > 0x10000 or len < 1):
        raise ValueError('len cannot be greater than 65536 or less than 1')

    # According to AN108 3.3.2, length of 0x0000 = 1 byte, 0x0001 = 2 bytes, etc., hence 'len - 1'
    little_end_len = int(len - 1).to_bytes(2,'little') 
    return FTDI_CMD_CS_LOW + FTDI_CMD_READ_BYTES + little_end_len + FTDI_CMD_CS_HIGH

######################## FTDI WRITE #####################################################################
# Max - 0xFFFF bytes
# This function handles CS (active low) automatically.
def spi_write(handle, buf, len):
    cmd_str = spi_write_byte(buf,len)
    handle.write(cmd_str)

######################## FTDI READ #####################################################################
# Max - 0x8000 
# This function handles CS (active low) automatically.
def spi_read(handle, len):
    cmd_str = spi_read_bytestring(len)
    handle.write(cmd_str)
    res = list(handle.read(len))
    return res
######################## FTDI READ BINARY ###############################################################
# Max - 0x8000 
# This function handles CS (active low) automatically.
# returns binary
def spi_read_bin(handle, len):
    cmd_str = spi_read_bytestring(len)
    handle.write(cmd_str)
    return handle.read(len)

######################## SET CLOCK ######################################################################
# Write out an FTDI command to set clock speed from a 60MHz system clock
def set_clk(handle, hz):
    if (hz > 30000000):
        raise ValueError('max SCK rate is 30MHz')

    div = int((60000000 / (hz * 2)) - 1)        # Set SPI clock
    cmd_str = bytes((0x86, div%256, div//256))  # TCK period = 60MHz / (( 1 +[ (0xValueH * 256) OR 0xValueL] ) * 2) 
    handle.write(cmd_str)

######################## FTDI PARAM INIT ################################################################
# Initialize an FTDI device via the FTD2XX library wrapper around the D2XX driver
def set_device(handle, clk_speed=1000000, usb_tx_req_size=65535, rw_timeout=200000, latency_timer=2):
    handle.resetDevice()

    # Purge USB receive buffer by reading out all old data from FT4232 rx buffer
    (rx_bytes, tx_bytes, event_status) = handle.getStatus()
    if rx_bytes > 0:
        handle.read(rx_bytes)

    handle.setUSBParameters(usb_tx_req_size, usb_tx_req_size) # Set USB request transfer size, default is 4096 bytes; TODO experiment with this
    handle.setChars(False, 0, False, 0) # Disable event and error characters
    handle.setTimeouts(rw_timeout,rw_timeout) # Set read and write timeouts
    handle.setLatencyTimer(latency_timer) # TODO experiment with this
    handle.setBitMode(0,0) # Reset the MPSSE controller
    handle.setBitMode(0,2) # Enable MPSSE mode
    time.sleep(0.050)
    handle.write(FTDI_CFG_60MHZ_SYSCLK)
    handle.write(FTDI_CFG_NO_ADAPT_CLK)
    handle.write(FTDI_CFG_NO_3PHAS_CLK)
    handle.write(FTDI_CFG_SPI_4PIN_CFG)
    set_clk(handle, clk_speed) # Set clock frequency ; TODO experiment with this
    time.sleep(0.020)
    handle.write(FTDI_CFG_NO_LOOPBACK)
    time.sleep(0.030)

######################## Send CFG over UART ################################################################
def sendCfg(cliCom, cfg):
    for line in cfg:
        time.sleep(.03) # Line delay
        # for char in [*line]:
        #     time.sleep(.001) # Character delay. Required for demos which are 1250000 baud by default else characters are skipped
        #     cliCom.write(char.encode())
        cliCom.write(line.encode())
        ack = cliCom.readline()
        print(ack, flush=True)
        ack = cliCom.readline()
        ack = cliCom.readline()
        print(ack, flush=True)
        ack = cliCom.readline()
    # Give a short amount of time for the buffer to clear
    time.sleep(0.01)
    cliCom.reset_input_buffer()

######################## Driver code for FCCSP ################################################################
def spi_fccsp(cliCom, size_rd, frames, frame_periodicity, data_type):
    fileincrement = 0
    while os.path.exists("data_%s.txt" % fileincrement):
        fileincrement += 1
    f=open("data_%s.txt" % fileincrement, 'a+')
    try:
        dev = ftd.open(0)
    except:
        print("***ERROR***\nUnable to connect to FTDI ports. Ensure the FTDI cable or on-board chip is connected. Ensure the presence of the FTDI ports within Device Manager")
        sys.exit(1)
    print("FTDI device opened:")
    print(dev.getDeviceInfo())
    print('Starting write loop...')
    set_device(dev, 15000000, latency_timer=1)
    sensorStart = "sensorStart 0 0 0 0\n"
    cliCom.write(sensorStart.encode())
    ack = cliCom.readline()
    ack = cliCom.readline()
    ack = cliCom.readline()
    if "Done" in str(ack):
        print("\nSensor started successfully. Beginning capture")
    else:
        print("***WARNING*** Sensor did not respond with done")
        print("Response: ", str(ack))
    cliCom.reset_output_buffer()
    cliCom.close()   
    count=0
    totalTime = frames * frame_periodicity / 1000
    while(count<frames):
        count+=1
        value= read_gpio(dev)
        size_back=size_rd
        size_temp=size_rd
        while(size_back >0):
            if(size_back>FTDI_MAX_SIZE):
                size_temp = FTDI_MAX_SIZE
            else:
                size_temp = size_back
            size_back=size_back-size_temp
            while((value & 0x10) != 0 ):
                value= read_gpio(dev)
                # print(value)
            res1 = spi_read(dev,size_temp)
            res1_temp.extend(res1)
        timeRemaining = totalTime - (count * (frame_periodicity / 1000))
        print(" ", lineAnimation(count%4), "Time Remaining: ", int(timeRemaining), " seconds ", end='\r', flush=True)
    parser(res1_temp)
    if(format==1):
        printfile()
    else:
        printfile_format(f, data_type)
    f.close()
    print("\n\nPress Any Key To Exit")
    k = readchar.readchar()
    
######################## Driver code for AOP ################################################################
def spi_aop(cliCom, size_rd, frames, frame_periodicity, data_type):
    fileincrement = 0
    while os.path.exists("data_%s.txt" % fileincrement):
        fileincrement += 1
    f=open("data_%s.txt" % fileincrement, 'a+')
    try:
        dev = ftd.open(0)
        dev1 = ftd.open(1)
    except:
        print("***ERROR***\nUnable to connect to FTDI ports. Ensure the FTDI cable or on-board chip is connected. Ensure the presence of the FTDI ports within Device Manager")
        sys.exit(1)
    print("FTDI device opened:")
    print(dev.getDeviceInfo())
    print('Starting write loop...')
    set_device(dev, 15000000, latency_timer=1)
    set_device(dev1, 15000000, latency_timer=1)
    sensorStart = "sensorStart 0 0 0 0\n"
    cliCom.write(sensorStart.encode())
    ack = cliCom.readline()
    ack = cliCom.readline()
    ack = cliCom.readline()
    if "Done" in str(ack):
        print("\nSensor started successfully. Beginning capture")
    else:
        print("***WARNING*** Sensor did not respond with done when doing sensorStart")
        print("Response: ", str(ack))
    cliCom.reset_output_buffer()
    cliCom.close()
    count=0
    totalTime = frames * frame_periodicity / 1000
    while(count<frames):
        count+=1
        value= read_gpio(dev)
        size_back=size_rd
        size_temp=size_rd
        while(size_back >0):
            if(size_back>FTDI_MAX_SIZE):
                size_temp = FTDI_MAX_SIZE
            else:
                size_temp = size_back
            size_back=size_back-size_temp
            while((value & 0xA0) != 0 ):
                value= read_gpio(dev1)
                # print(value)
            res1 = spi_read(dev,size_temp)
            res1_temp.extend(res1)
        #if count % 10 == 0:
        timeRemaining = totalTime - (count * (frame_periodicity / 1000))
        print(" ", lineAnimation(count%4), "Time Remaining: ", int(timeRemaining), " seconds ", end='\r', flush=True)
    
    parser(res1_temp)
    if(format==1):
        printfile()
    else:
        printfile_format(f, data_type)
    f.close()
    print("\n\nPress Any Key To Exit")
    k = readchar.readchar()

######################### CONVERTS TO HEX NUMBERS ########################################################
def parser(lis):
    global count_parts
    stri=0
    temp=0
    count_check=0
    for i in range(len(lis)):
        temp= lis[i]*pow(256,(63-count_check)%4)
        count_check+=1
        stri= stri+temp
        if((i !=0 ) and ((i+1)%4==0)):
            fin_list.append(hex(stri))
            hexstri= "0x{:08X}".format(stri)
            temp=0
            stri=0
            count_check=0

######################## SPLITS NUMBER FOR INT 16 ##########################################################
def padhexa_form(s):
    return s[2:].zfill(8)

######################## PADS HEX NUMBERS ##################################################################
def padhexa(s):
    return '0x' + s[2:].zfill(8)

# def splitfile():
#     count_parts=0
#     N=5
#     sizeoflist=len(fin_list)/N
#     for i in range(len(fin_list)):
#         hexstri= padhexa(fin_list[i])
#         count_parts=math.ceil(i/sizeoflist)
#         if(i==0):
#             count_parts=1
#         filname="part"+str(count_parts)+".txt"
#         f=open(filname, 'a')
#         f.write(hexstri+"\n")

######################## TWOS COMPLEMENT CALC ############################################################### 
def twos_complement(hexstr, bits):
    value = int(hexstr, 16)
    if value & (1 << (bits - 1)):
        value -= 1 << bits
    return value

######################## WRITE HEX TO FILE ##################################################################
def printfile():
    filname="data"+".txt"
    f=open(filname, 'a+')
    for i in range(len(fin_list)):
        fin_list[i]= padhexa(fin_list[i])
        f.write(fin_list[i]+'\n')

######################## WRITE INT16 TO FILE #################################################################    
def printfile_format(f, data_type):
    for i in range(len(fin_list)):
        fin_list[i]= padhexa_form(fin_list[i])
        hexstrx=fin_list[i]
        hexstry=fin_list[i]
        hexstrx=hexstrx[0:4]
        hexstry=hexstry[4:]
        hexstrx= twos_complement(hexstrx,16)
        hexstry= twos_complement(hexstry,16)
        ################### ADC and RadarCube data - INT16 ###############
        if(data_type == 1 or data_type == 2):
            f.write(str(hexstry)+'\n')
            f.write(str(hexstrx)+'\n')
        ################### Detection Matrix data - UINT32 ###############
        if(data_type == 3):
            hexstrx &= 0xFFFF
            hexstry &= 0xFFFF
            result = (hexstrx << 16) | hexstry
            f.write(str(result) + '\n')



######################## READ GPIO VAL #######################################################################
# input - FTDI Handle    
# return - 8 bit uint value
def read_gpio(handle):
    handle.write(b'\x81')
    res= handle.read(1)
    value = int.from_bytes(res, 'big')
    return value

def lineAnimation(val):
    line = ['-','\\','|','/']
    return line[val]

def main():
    root = tk.Tk()
    root.withdraw()
    print("Choose CFG file in the pop-up window")
    file_path = filedialog.askopenfilename(
        title="Select a CFG File", filetypes=[("CFG files", "*.cfg")])
    port = None
    if file_path:
        with open(file_path, 'r') as file:
            cfg = file.readlines()
            # Remove sensorStart until later
            cfg = [line for line in cfg if "sensorStart" not in line]
            # Remove empty lines from the cfg
            cfg = [line for line in cfg if line != '\n']
            # Ensure \n at end of each line
            cfg = [line + '\n' if not line.endswith('\n') else line for line in cfg]
            # Remove commented lines
            cfg = [line for line in cfg if line[0] != '%']
        for line in cfg:
            args = line.split()
            if len(args) > 0:
                    # Get Number of ADC Samples
                    if args[0] == "chirpComnCfg":
                        adc_samp = int(args[4])
                    # Get Number of Chirps Per Burst
                    # Get Number of Bursts Per Frame
                    # Get Number of Frames
                    if args[0] == "frameCfg":
                        chirps_per_burst = int(args[1])
                        bursts_per_frame = int(args[4])
                        frame_periodicity = int(args[5])
                        frames = int(args[6])
                    # Get Number of RX antennas
                    if args[0] == "channelCfg":
                        rx_antenna = int(args[1]).bit_count()
                        tx_antenna = int(args[2]).bit_count()
                    # Get Azimuth FFT Size for cases where Detection Matrix is data type
                    if args[0] == "sigProcChainCfg":
                        azimuthFFT = int(args[1]) 

    ports_desc = list(serial.tools.list_ports.comports())           
    if os.name == "nt":
        for port_check, desc, hwid in sorted(ports_desc):
            if "Application/User" in str(desc):
                port = port_check
        
    if port is None:
        print("Available Ports\n")
        for port_check, desc, hwid in sorted(ports_desc):
            print("{}: {} [{}]".format(port_check, desc, hwid))
        port = input("Enter device's CFG port (/dev/ttyACM0): \n")
        
    try:
        cliCom = serial.Serial(port, 115200, parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE, timeout=.6)
    except:
        print("***ERROR***\nSensor's CLI port not detected, ensure the sensor is connected with a known working USB cable")
        sys.exit(1)
    cliCom.reset_output_buffer()
    sendCfg(cliCom, cfg)
    print("\n********** Config Sent Successfully **********")
    print("Number of ADC samples: ", adc_samp)
    print("Number of chirps per burst: ", chirps_per_burst)
    print("Number of bursts per frame: ", bursts_per_frame)
    print("Number of frames being captured: ", frames)
    print("Number of RX antennas: ", rx_antenna)
    print("Number of TX antennas: ", tx_antenna)
    print("**********************************************\n")

    device = input("\"1\" for AOP\n\"2\" for FCCSP \nEnter Device: \n")
    data_type = int(input("Enter Data Type (1 - ADC Data, 2 - RadarCube, 3 - Detection Matrix):\n"))

    # format= input("\n\"1\" for 32 bit Hex\n\"2\" for 16 bit Signed Int \nEnter Format to print: \n")
    # format= int(format)
    format=2
    device = int(device)

    size_rd = 0
    if(data_type == 1):
        size_rd = int(adc_samp * chirps_per_burst * bursts_per_frame * rx_antenna * 2)

    elif(data_type == 2):
        size_rd = int(adc_samp/2 * bursts_per_frame * tx_antenna * rx_antenna * 4)

    elif(data_type == 3):
        size_rd = int(adc_samp/2 * azimuthFFT * 4)
    print("Total Size of Data : " + str(size_rd))
    
    if (device==1):
        spi_aop(cliCom, size_rd, frames, frame_periodicity, data_type)
    if (device==2):
        spi_fccsp(cliCom, size_rd, frames, frame_periodicity, data_type)

main()