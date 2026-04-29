import struct
import sys
import serial
import time
import os
import evdev    #button commands.
import io   
from sys import platform
from beagle_util import ledSetup, ledOff, ledOn

timePeriod = 8          # sec - time for a single dataset capture
runsperCollection = 11   # how many runs are we doing - normally 10, do 11 in case there are some errors
deviceButton = evdev.InputDevice('/dev/input/event1')

# ledSetup()

# setup serial ports
if sys.platform == 'win32':
    IWRPort = "COM5"
else:
    IWRPort = "/dev/ttyACM1"  # XDS110 Data port - 6843
    IWRPort = "/dev/ttyACM0"  # XDS110 Data port - 6432 

# Open serial ports
# serIWR = serial.Serial(IWRPort, 921600, timeout=10)   # 6843 
serIWR = serial.Serial(IWRPort, 115200, timeout=10)     # 6432
# serIWR = serial.Serial(IWRPort, 1250000, timeout=10)     # 6432

## TODO reset the radar here.

while True:
    # Wait for USR switch
    ledOff()

    # define class name based on current time. 
    t = time.localtime()
    current_time = time.strftime("%H%M%S", t)
    captureClass = 'grass_'+current_time
    
    # open and name the log file. 
    logFile = 'log_' + captureClass + '.txt'
    flog = open(logFile, "w+")
    
    ledOn()

    # Start collections 
    i = 1

    while i < runsperCollection + 1:
        serIWR.flushInput()
        arrIWR = io.BytesIO()
        flog.write("Run:" + str(i) + "\n")

        # set timer start, go into loop, read serial port data into memory. 
        t_end = time.time() + timePeriod
        while time.time() < t_end:
            arrIWR.write(serIWR.read(512))
        

        # create and write the output file
        outputFile = 'mmwave_' + captureClass + '_' + str(i) + '.bin'
        with open(outputFile, "w+b") as fp:
            fp.write(arrIWR.getvalue())
    
        fp.close()
        time.sleep(1)
        
        # copy to SD card or another folder
        if sys.platform == 'win32':
            osString = 'move ' + outputFile + ' ..\dataset-binary\\'
        else:
            osString = 'mv ' + outputFile + ' /media/SD'
        os.system(osString)

        # iterate for the next run
        i += 1

    # Close and move the log file. 
    flog.close()
    osString = 'mv ' + logFile + ' /media/SD'
    os.system(osString)


## stop robot and shut-up shop.
serIWR.close()

exit(0)

