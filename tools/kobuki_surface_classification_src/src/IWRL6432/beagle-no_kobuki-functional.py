import struct
import sys
import serial
import time
import os
import evdev    #button commands.
import io   
from sys import platform
from beagle_util import ledSetup, ledOff, ledOn

timePeriod = 20         # sec - time for a single dataset capture
rotAngle = 90           # adjust the angle of rotation
rotateEnable = 1        # are we rotating(1) or not (0) at the end of a run
confidenceLevel = 80    # percentage confidence threshold for not-grass. 
confidenceCount = 2     # amount of sequential values above the confidenceLevel

fifoThresh = 180       # accumulated % threshold
fifoSize = 3

delayedStart = 2        # time until Kobuki starts
buttonEnable = 1 		# use or ignore the button press 
deviceButton = evdev.InputDevice('/dev/input/event1')

# setup serial ports
if sys.platform == 'win32':
    IWRPort = "COM5"
else:
    # IWRPort = "/dev/ttyACM1"  # XDS110 Data port - 6843
    IWRPort = "/dev/ttyACM0"  # XDS110 Data port - 6432 

# Open serial ports
# serIWR = serial.Serial(IWRPort, 921600, timeout=10)   # 6843 
serIWR = serial.Serial(IWRPort, 115200, timeout=10)     # 6432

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
    
    # Start Kobuki
    ledOn()


    # Start monitoring and motion.
    serIWR.flushInput()

    # set timer start, go into loop, read serial port data into memory.
    count = 0
    fifo = [0,0,0]      # init the accumulation fifo.

    t_end = time.time() + timePeriod
    while time.time() < t_end:
        classifierOutput = serIWR.readline()
        sOutput = int(classifierOutput[1:3])
        flog.write("sOut:" + str(sOutput) + "\n")

        # print (sOutput)

        fifo = fifo[1:] + [sOutput]
        accum = sum(fifo)
        if accum > fifoThresh:
            flog.write("stop and turn-1\n")
            break

        # if sOutput > confidenceLevel:
        #     count = count + 1
        #     flog.write("count:" + str(count) + "\n")

        #     if count > confidenceCount: 
        #         # print(count)
        #         flog.write("stop and turn-2\n")
        #         break
        # else: 
        #     count = 0


    # Close and move the log file. 
    flog.close()
    osString = 'mv ' + logFile + ' /media/SD'
    os.system(osString)


## stop robot and shut-up shop. Never gets here.
serIWR.close()

exit(0)

