import sys
import time

import serial

from kobuki_helper import readBasesensors, stopKobukiSoft, redledsKobuki, noledsKobuki, greenledsKobuki, turnKobuki_2, forwardKobukiSoft, readInertialsensors

if sys.platform == 'win32':
    KOBPort = "COM20"
else:
    KOBPort = "/dev/ttyUSB0"

runs = 2
i = 0

serKOB = serial.Serial(KOBPort, 115200, timeout=0)

# read the UART return buffer as well as the value list.
feedback, s = readBasesensors(serKOB)  # Read base sensors
print('batteryVoltage = ' + str(round(feedback[s.get("battery")-1]*0.1, 2)) + ' volts')

# Measure reference angle 
feedback, s = readInertialsensors(serKOB)  # Read base sensors
stoppedAngle = feedback[s.get("angle1")]
desiredAngle = (stoppedAngle + 180) % 360


while i < runs:
#     # start forward motion
# #    greenledsKobuki(serKOB)
#     forwardKobuki(serKOB)
#
#     # stop motion
#     stopKobuki(serKOB)
    time.sleep(1)
#
#     # turn robot
# #    redledsKobuki(serKOB)
    turnKobuki_2(serKOB, desiredAngle)
    desiredAngle = (desiredAngle + 180) % 360
# #    greenledsKobuki(serKOB)
#
#     # stop motion
#     stopKobuki(serKOB)
#     time.sleep(1)
#
#     i += 1
#
# # stop robot finally after x iterations
# stopKobuki(serKOB)
# #noledsKobuki(serKOB)
