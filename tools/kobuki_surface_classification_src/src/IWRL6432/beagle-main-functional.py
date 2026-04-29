import struct
import sys
import serial
import time
import os
import evdev    #button commands.
import io   
from sys import platform
from kobuki_helper import forwardKobukiTime, stopKobukiHard, turnKobuki_2, tickForwardKobuki, forwardKobukiSoft, readInertialsensors, angleCalc
from beagle_util import ledSetup, ledOff, ledOn

timePeriod = 20         # sec - time for a single dataset capture
rotAngle = 90           # adjust the angle of rotation
rotateEnable = 1        # are we rotating(1) or not (0) at the end of a run
confidenceLevel = 80    # percentage confidence threshold for not-grass. 
confidenceCount = 4     # amount of sequential values above the confidenceLevel //wet = 4, dry = 2.

fifoThresh = 280       # accumulated % threshold
fifoSize = 4

delayedStart = 2        # time until Kobuki starts
buttonEnable = 1 		# use or ignore the button press 
deviceButton = evdev.InputDevice('/dev/input/event1')

# setup serial ports
if sys.platform == 'win32':
    IWRPort = "COM5"
else:
    IWRPort = "/dev/ttyACM1"  # XDS110 Data port - 6843
    IWRPort = "/dev/ttyACM0"  # XDS110 Data port - 6432 

if sys.platform == 'win32':
    KOBPort = "COM20"
else:
    KOBPort = "/dev/ttyUSB0"

# Open serial ports
serKOB = serial.Serial(KOBPort, 115200, timeout=5)
# serIWR = serial.Serial(IWRPort, 921600, timeout=10)   # 6843 
serIWR = serial.Serial(IWRPort, 115200, timeout=10)     # 6432

## TODO reset the radar here.

while True:
    # Wait for USR switch
    ledOff()
    if buttonEnable == 1:
        for event in deviceButton.read_loop():
            if event.type == evdev.ecodes.EV_KEY:
                if event.value == 1:
                    time.sleep(delayedStart)   # sleep for x sec before starting.
                    break

    # define class name based on current time. 
    t = time.localtime()
    current_time = time.strftime("%H%M%S", t)
    captureClass = 'grass_'+current_time
    
    # open and name the log file. 
    logFile = 'log_' + captureClass + '.txt'
    flog = open(logFile, "w+")
    
    # Start Kobuki
    ledOn()

    # measure the start angle 
    tickForwardKobuki(serKOB)
    startAngle = angleCalc(serKOB)
    flog.write("new Start:" + str(startAngle) + "\n")

    # Start monitoring and motion.
    serIWR.flushInput()
    serKOB.flushInput()
    arrIWR = io.BytesIO()

    # start forward motion and monitor
    forwardKobukiSoft(serKOB)

    # set timer start, go into loop, read serial port data into memory.
    count = 0
    fifo = [0,0,0,0]      # init the accumulation fifo.
    t_end = time.time() + timePeriod
    while time.time() < t_end:
        tickForwardKobuki(serKOB)
        classifierOutput = serIWR.readline()
        sOutput = int(classifierOutput[1:3])
        flog.write("sOut:" + str(sOutput) + "\n")

## Approach 1: Rolling sum of the last 4 confidence values, test for threshold. 
        fifo = fifo[1:] + [sOutput]
        accum = sum(fifo)
        if accum > fifoThresh:
            flog.write("stop and turn-1\n")
            break
        
## Approach 2: confidence threshold and number of times exceeded. 
        # if sOutput > confidenceLevel:
        #     count = count + 1
        #     # print(count)
        #     flog.write("count:" + str(count) + "\n")
        #     if count > confidenceCount-1: 
        #         flog.write("stop and turn\n")
        #         stopKobukiHard(serKOB)              # stop forward motion
        #         break
        # else: 
        #     count = 0

    # calculate the next angle for turning.
    stoppedAngle = angleCalc(serKOB)

    # There is a skew in the straight path trajectory of robot.
    # correct by measuring the start and finish angles and subtracting from the turn.
    desiredAngle = (stoppedAngle + rotAngle) % 360
    flog.write("Start:" + str(startAngle) + "\n")
    flog.write("Stop:" + str(stoppedAngle) + "\n")
    flog.write("Desired:" + str(desiredAngle) + "\n")

    # rotate or manual placement (ie 2sec delay)
    if rotateEnable == 1:
        turnKobuki_2(serKOB, desiredAngle, flog)        # turn to the left
    else:
        time.sleep(2)

    # Move forward for a few seconds for demo effect 
    forwardKobukiTime(serKOB, 10.0)                 
        
    # Close and move the log file. 
    flog.close()
    osString = 'mv ' + logFile + ' /media/SD'
    os.system(osString)


## stop robot and shut-up shop. Never gets here.
serIWR.close()
serKOB.close()

exit(0)

