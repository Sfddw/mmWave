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
confidenceCount = 15    # amount of sequential values above the confidenceLevel
delayedStart = 2        # time until Kobuki starts
deviceButton = evdev.InputDevice('/dev/input/event1')

# setup serial ports
if sys.platform == 'win32':
    IWRPort = "COM5"
else:
    IWRPort = "/dev/ttyACM0"  # XDS110 USER port

if sys.platform == 'win32':
    KOBPort = "COM20"
else:
    KOBPort = "/dev/ttyUSB0"

# Open serial ports
serKOB = serial.Serial(KOBPort, 115200, timeout=5)
serIWR = serial.Serial(IWRPort, 115200, timeout=10)

## TODO reset the radar here.

while True:
    # Wait for USR switch
    ledOff()
    for event in deviceButton.read_loop():
        if event.type == evdev.ecodes.EV_KEY:
            if event.value == 1:
                break

    # define class name based on current time. 
    t = time.localtime()
    current_time = time.strftime("%H%M%S", t)
    captureClass = 'grass_'+current_time
    
    # open and name the log file. 
    logFile = 'log_' + captureClass + '.txt'
    flog = open(logFile, "w+")
    
    # Start Kobuki
    time.sleep(delayedStart)   # sleep for x sec before starting.
    ledOn()

    # measure the start angle 
    startAngle = angleCalc(serKOB)

    # Start monitoring and motion.
    serIWR.flushInput()
    serKOB.flushInput()
    arrIWR = io.BytesIO()

    # start forward motion and monitor
    forwardKobukiSoft(serKOB)

    # set timer start, go into loop, read serial port data into memory.
    t_end = time.time() + timePeriod
    while time.time() < t_end:
        tickForwardKobuki(serKOB)
        classifierOutput = serIWR.readline()
        sOutput = int(classifierOutput[1:3])

        if sOutput > confidenceLevel:
            count = count + 1
            flog.write("count:" + str(count) + "\n")

            if count > confidenceCount: 
                print(count)
                flog.write("stop and turn\n")
                forwardKobukiTime(serKOB, 3.0)      # delay stop by 3 sec (or do slow stop)                     
                stopKobukiHard(serKOB)              # stop forward motion
                break
        else: 
            count = 0

    # turn to the left
    # calculate the next angle for turning.
    stoppedAngle = angleCalc(serKOB)

    # There is a skew in the straight path trajectory of robot.
    # correct by measuring the start and finish angles and subtracting from the turn.
    delta = stoppedAngle - startAngle
    desiredAngle = (stoppedAngle + rotAngle - delta) % 360
    flog.write("Start:" + str(startAngle) + "\n")
    flog.write("Stop:" + str(stoppedAngle) + "\n")

    # rotate or manual placement (ie 2sec delay)
    if rotateEnable == 1:
        turnKobuki_2(serKOB, desiredAngle, flog)
    else:
        time.sleep(2)

    # Move forward for a few seconds for demo effect 
    forwardKobukiTime(serKOB, 5.0)                 
        
    # take new start angle
    startAngle = angleCalc(serKOB)
    flog.write("new Start:" + str(startAngle) + "\n")

    # Close and move the log file. 
    flog.close()
    osString = 'mv ' + logFile + ' /media/SD'
    os.system(osString)


## stop robot and shut-up shop. Never gets here.
serIWR.close()
serKOB.close()

exit(0)

