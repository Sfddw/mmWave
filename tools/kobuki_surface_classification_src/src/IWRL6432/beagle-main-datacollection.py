import struct
import sys
import serial
import time
import os
import evdev    #button commands.
import io   
from sys import platform
from kobuki_helper import stopKobukiSoft, stopKobukiHard, redledsKobuki, noledsKobuki, greenledsKobuki, turnKobuki_2, tickForwardKobuki, forwardKobukiSoft, readInertialsensors, angleCalc
from beagle_util import ledSetup, ledOff, ledOn

timePeriod = 10          # sec - time for a single dataset capture
runsperCollection = 11   # how many runs are we doing - normally 10, do 11 in case there are some errors
rotAngle = 180          # adjust the angle of rotation 
rotateEnable = 0        # are we rotating(1) or not (0) at the end of a run
buttonEnable = 1 		# use or ignore the button press 
deviceButton = evdev.InputDevice('/dev/input/event1')

# ledSetup()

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
                    time.sleep(5)   # sleep for 5sec before starting.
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

    # Start collections 
    i = 1

    while i < runsperCollection + 1:
        serIWR.flushInput()
        serKOB.flushInput()
        arrIWR = io.BytesIO()
        flog.write("Run:" + str(i) + "\n")
        
        ## start forward motion and collect data
        forwardKobukiSoft(serKOB)

        # set timer start, go into loop, read serial port data into memory. 
        t_end = time.time() + timePeriod
        while time.time() < t_end:
            arrIWR.write(serIWR.read(512))
            tickForwardKobuki(serKOB)
        
        ## stop forward motion
#        stopKobukiSoft(serKOB)
        stopKobukiHard(serKOB)

        # create and write the output file
        outputFile = 'mmwave_' + captureClass + '_' + str(i) + '.bin'
        with open(outputFile, "w+b") as fp:
            fp.write(arrIWR.getvalue())
    
        fp.close()
#        time.sleep(1)
        time.sleep(3)       # for no rotate runs, give some extra time. 
        
        # copy to SD card or another folder
        if sys.platform == 'win32':
            osString = 'move ' + outputFile + ' ..\dataset-binary\\'
        else:
            osString = 'mv ' + outputFile + ' /media/SD'
        os.system(osString)

        ## 180deg turn to the left
        # calculate the next angle for turning.
        stoppedAngle = angleCalc(serKOB)

        # There is a skew in the straight path trajectory of robot.
        # correct by measuring the start and finish angles and subtracting from the turn.
        delta = stoppedAngle - startAngle
        desiredAngle = (stoppedAngle + 180 - delta) % 360
        flog.write("Start:" + str(startAngle) + "\n")
        flog.write("Stop:" + str(stoppedAngle) + "\n")

        # rotate or manual placement (ie 2sec delay)
        if rotateEnable == 1:
            turnKobuki_2(serKOB, desiredAngle, flog)
        else:
            time.sleep(2)   

        # take new start angle
        startAngle = angleCalc(serKOB)
        flog.write("new Start:" + str(startAngle) + "\n")

        # iterate for the next run
        i += 1

    # Close and move the log file. 
    flog.close()
    osString = 'mv ' + logFile + ' /media/SD'
    os.system(osString)


## stop robot and shut-up shop.
serIWR.close()
serKOB.close()

exit(0)

