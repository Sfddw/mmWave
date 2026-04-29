import sys
import time

forwardSpeed = b'\x68'      # should be multiple of forwardSpeedIncrement
forwardSpeedIncrement = 8   # for soft start


# EXOR 2 bytes
def byte_xor(ba1, ba2):
    """ XOR two byte strings """
    return bytes([_a ^ _b for _a, _b in zip(ba1, ba2)])


# Control writes for controlling Kobuki functions
def writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload):
    byteStreamHeader1 = b'\xAA'
    byteStreamHeader2 = b'\x55'
    byteStreamCRC = byte_xor(byteStreamLength, packetIdentifier)
    byteStreamCRC = byte_xor(byteStreamCRC, packetLength)
    byteStreamCRC = byte_xor(byteStreamCRC, packetPayload[0])
    byteStreamCRC = byte_xor(byteStreamCRC, packetPayload[1])
    byteStreamCRC = byte_xor(byteStreamCRC, packetPayload[2])
    byteStreamCRC = byte_xor(byteStreamCRC, packetPayload[3])

    ser.write(byteStreamHeader1)
    ser.write(byteStreamHeader2)
    ser.write(byteStreamLength)

    ser.write(packetIdentifier)
    ser.write(packetLength)
    for i in range(int.from_bytes(packetLength, 'little')):
        ser.write(packetPayload[i])

    ser.write(byteStreamCRC)
    return 0


KOBUKI_BYTE_STREAM_HEADER_0 = b'\xAA'
KOBUKI_BYTE_STREAM_HEADER_1 = b'\x55'

# Basic Sensor Data
baseSensorHeader = 1
baseSensorLength = 15
kobuki_basic_sensor_data_payload = [
    "header",
    "length",
    "timestamp1",
    "timestamp2",
    "bumper_flag",
    "wheel_drop_flag",
    "cliff_flag",
    "left_encoder1",
    "left_encoder2",
    "right_encoder1",
    "right_encoder2",
    "left_pwm",
    "right_pwm",
    "button_flag",
    "charger_flag",
    "battery",
    "overcurrent_flag"
]


# Reading feedback from ongoing/default enabled Kobuki sensor streams.
# def readFeedback(portHandle, packetHeader1, packetHeader2, packetIndex, indexLowerLimit):
def readBasesensors(portHandle):
    startSearch = 0
    # enumerate the list
    s = {val: idx + 1 for idx, val in enumerate(kobuki_basic_sensor_data_payload)}

    # read the Header and Length, and payload bytes.
    while 1:
        y = portHandle.read(1)
        if y == KOBUKI_BYTE_STREAM_HEADER_0:
            startSearch = 1
        if y == KOBUKI_BYTE_STREAM_HEADER_1 and startSearch == 1:
            startSearch = 0
            payloadSize = portHandle.read(1)
            # print(bytes.hex(payloadSize))

            # read the base sensor payload which comes straight after the header.
            y = portHandle.read(len(s))  # read payload header + payload data.
            if len(y) == len(s):
                break

    if y[s.get("header") - 1] == baseSensorHeader:
        return y, s
    else:
        return -1


# Inertial Sensor Data
inertialSensorHeader = 4
inertialSensorLength = 7
kobuki_inertial_sensor_data_payload = [
    "header",
    "length",
    "angle1",
    "angle2",
    "angle_rate1",
    "angle_rate2",
    "unused_0",
    "unused_1",
    "unused_2"
]
kobuki_docking_ir_payload = [
    "header",
    "length",
    "right_signal",
    "central_signal",
    "left_signal",
]


# Reading feedback from ongoing/default enabled Kobuki sensor streams.
# def readFeedback(portHandle, packetHeader1, packetHeader2, packetIndex, indexLowerLimit):
def readInertialsensors(portHandle):
    startSearch = 0
    # enumerate the list
    s = {val: idx + 1 for idx, val in enumerate(kobuki_inertial_sensor_data_payload)}

    # read the Header and Length, and payload bytes.
    while 1:
        y = portHandle.read(1)
        if y == KOBUKI_BYTE_STREAM_HEADER_0:
            startSearch = 1
        if y == KOBUKI_BYTE_STREAM_HEADER_1 and startSearch == 1:
            startSearch = 0
            payloadSize = portHandle.read(1)
            temp = portHandle.read(len(kobuki_basic_sensor_data_payload))   # dummy read to get offset
            temp = portHandle.read(len(kobuki_docking_ir_payload))          # dummy read to get offset

            # read the intertial sensor payload
            y = portHandle.read(len(s))  # read payload header + payload data.
            if len(y) == len(s):
                if y[s.get("header") - 1] == inertialSensorHeader:
                    return y, s

# Take a measurement of the current angle from digital gyro. Measurement is rounded version of xxx.xx degrees.
def angleCalc(ser):
    feedback, s = readInertialsensors(ser)                  # Read inertial sensor for Z-axis rotation. 
    angle2 = feedback[s.get("angle2")-1]
    angle1 = feedback[s.get("angle1")-1]
    measuredAngle = angle2 * 255 + angle1                   # 16bit angle value in signed format with accuracy of 100th/degree.
    if (angle2 & (1 << (8 - 1))) != 0:                      # test for sign in order find 360 wrap.
        measuredAngle = (measuredAngle - (1 << 16))         # perform complement.      
        measuredAngle = round(measuredAngle/100)+2 + 360    # round and wrap. 
    else:
        measuredAngle = round(measuredAngle/100)            # round only. 

    return measuredAngle


# turns robot 180deg based on accel.
def turnKobuki_2(ser, desiredAngle, log):
    print("Turn")
    packetPayload = [b'\x00', b'\x00', b'\x00', b'\x00']

    byteStreamLength = b'\x06'  # length of packet bytes
    packetIdentifier = b'\x01'  #
    packetLength = b'\x04'
    packetPayload[0] = b'\x50'
    packetPayload[1] = b'\x00'  # Speed
    packetPayload[2] = b'\x01'
    packetPayload[3] = b'\x00'  # Radius

    i = 0
    while True:
        measuredAngle = angleCalc(ser)
        # if i == 0:
        #     prevmeasuredAngle = measuredAngle

        # if measuredAngle > prevmeasuredAngle + 10:   # Avoid jumps in the measured angle due to read errors.
        #     measuredAngle = prevmeasuredAngle
        # else:
        #     prevmeasuredAngle = measuredAngle

        log.write(str(measuredAngle) + ", " + str(desiredAngle) + "\n")
        if measuredAngle == desiredAngle:
            stopKobukiHard(ser)
            break

        # turn robot
        writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)
        i += 1

    


# turns robot 180deg based on time period
def turnKobuki(ser):
    print("Turn")
    packetPayload = [b'\x00', b'\x00', b'\x00', b'\x00']
    timerPeriod = 1  # seconds
    t_end = 0
    i = 0

    t_end = time.time() + timerPeriod  # 1sec timeout
    byteStreamLength = b'\x06'  # length of packet bytes
    packetIdentifier = b'\x01'  #
    packetLength = b'\x04'
    packetPayload[0] = b'\x66'
    packetPayload[1] = b'\x00'  # Speed
    packetPayload[2] = b'\x01'
    packetPayload[3] = b'\x00'  # Radius

    while i < 6:
        if time.time() > t_end:
            # turn robot
            writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)
            i += 1
            # print(i)
            t_end = time.time() + timerPeriod
    stopKobukiHard(ser)

# forward robot x meters
def forwardKobukiSoft(ser):
    print("Forward")
    packetPayload = [b'\x00', b'\x00', b'\x00', b'\x00']
    i = 0

    byteStreamLength = b'\x06'  # length of packet bytes
    packetIdentifier = b'\x01'  #
    packetLength = b'\x04'
    packetPayload[0] = 0
    packetPayload[1] = b'\x00'  # Speed
    packetPayload[2] = b'\x00'
    packetPayload[3] = b'\x00'  # Radius

    for i in range(forwardSpeed[0]):
        packetPayload[0] = (i).to_bytes(1, 'big')
        time.sleep(.1)
        # print (packetPayload[0])
        writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)
        i = +forwardSpeedIncrement

    writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)


# stops all robot movement - softly.
def stopKobukiSoft(ser):
    print("StopSoft")
    packetPayload = [b'\x00', b'\x00', b'\x00', b'\x00']

    byteStreamLength = b'\x06'  # length of packet bytes
    packetIdentifier = b'\x01'  #
    packetLength = b'\x04'
    packetPayload[0] = forwardSpeed
    packetPayload[1] = b'\x00'  # Speed
    packetPayload[2] = b'\x00'
    packetPayload[3] = b'\x00'  # Radius

    for i in range(forwardSpeed[0]):
        packetPayload[0] = (forwardSpeed[0] - i).to_bytes(1, 'big')
        time.sleep(.1)
        writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)
        i = -2
    time.sleep(1)


# stops all robot movement - hard
def stopKobukiHard(ser):
    print("StopHard")
    packetPayload = [b'\x00', b'\x00', b'\x00', b'\x00']

    byteStreamLength = b'\x06'  # length of packet bytes
    packetIdentifier = b'\x01'  #
    packetLength = b'\x04'
    packetPayload[0] = b'\x00'
    packetPayload[1] = b'\x00'  # Speed
    packetPayload[2] = b'\x00'
    packetPayload[3] = b'\x00'  # Radius

    writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)
    time.sleep(1)


# forward robot by one tick
def tickForwardKobuki(ser):
    # print("tickForward")
    packetPayload = [b'\x00', b'\x00', b'\x00', b'\x00']

    byteStreamLength = b'\x06'  # length of packet bytes
    packetIdentifier = b'\x01'  #
    packetLength = b'\x04'
    packetPayload[0] = forwardSpeed
    packetPayload[1] = b'\x00'  # Speed
    packetPayload[2] = b'\x00'
    packetPayload[3] = b'\x00'  # Radius

    # forward robot
    writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)

# forward robot x seconds
def forwardKobukiTime(ser, forwardTime):
    t_end = time.time() + forwardTime
    while time.time() < t_end:
        tickForwardKobuki(ser)
        time.sleep(1)

def redledsKobuki(ser):
    packetPayload = [b'\x00', b'\x00', b'\x00', b'\x00']

    byteStreamLength = b'\x04'  # length of packet bytes
    packetIdentifier = b'\x0C'  #
    packetLength = b'\x02'
    packetPayload[0] = b'\x00'
    packetPayload[1] = b'\x05'  # 01 LED1=RED, 02 LED1=GREEN, 04 LED2=RED, 08 LED2=GREEN,

    writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)


def greenledsKobuki(ser):
    packetPayload = [b'\x00', b'\x00', b'\x00', b'\x00']

    byteStreamLength = b'\x04'  # length of packet bytes
    packetIdentifier = b'\x0C'  #
    packetLength = b'\x02'
    packetPayload[0] = b'\x00'
    packetPayload[1] = b'\x0A'  # 01 LED1=RED, 02 LED1=GREEN, 04 LED2=RED, 08 LED2=GREEN,

    writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)


def noledsKobuki(ser):
    packetPayload = [b'\x00', b'\x00', b'\x00', b'\x00']

    byteStreamLength = b'\x04'  # length of packet bytes
    packetIdentifier = b'\x0C'  #
    packetLength = b'\x02'
    packetPayload[0] = b'\x00'
    packetPayload[1] = b'\x00'  # 01 LED1=RED, 02 LED1=GREEN, 04 LED2=RED, 08 LED2=GREEN,

    writeControl(ser, byteStreamLength, packetIdentifier, packetLength, packetPayload)
