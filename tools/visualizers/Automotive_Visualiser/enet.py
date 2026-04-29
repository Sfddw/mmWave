import struct
import socket
from time import *
from ctypes import *
from parseFrame import *
from datetime import *
import dpkt
from PyQt5.QtCore import pyqtSignal, QObject

# AWR2544 Test
UDP_IP = '192.168.0.136'
UDP_PORT = 8080

# AWR2944 Test 
HOST = '192.168.0.100'  # Local IP Address
PORT = 7  # Port to listen on


FRAMES = 20
CHIRPS = 768
PAYLOAD_PER_CHIRP = 3
RX_CHANNELS = 4
DUMMY = 6  # bytes
PAYLAOD_SIZE = 1052 + DUMMY  # bytes

class EnetStream_AWR2544:
    def __init__(self):
        self.status = 0
        self.idx = 0
        self.totalPayloads = PAYLOAD_PER_CHIRP * CHIRPS * FRAMES
        self.dataDump = [None] * (PAYLAOD_SIZE * self.totalPayloads)
        self.socket = None

    def connectInterface(self):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        # Establish the connection
        self.socket.bind((UDP_IP, UDP_PORT))
        self.socket.settimeout(10)
        print('Connected by', UDP_IP)

    def captureData(self):
        print('Receiving data from awr2544')
        while self.status == 0:
            try:
                self.dataDump[self.idx], _ = self.socket.recvfrom(PAYLAOD_SIZE)
                self.idx = self.idx + 1
                if self.idx == self.totalPayloads:
                    self.status = 1  # all packets received, exit with success
                    print('All packets received')
                    self.socket.close()  # Close the connection
            except:
                print('timeout...\nFull data not received yet')
                self.status = -1  # all packets not received, exit with error
                self.socket.close()
        print('Packets captured:', self.idx)
        print(len(self.dataDump))
        # Convert the data to byte format
        newData = b''
        for j in range(0, self.idx):
            newData += self.dataDump[j]

        # with open('enetDataDump.bin', 'wb') as f:
        #     f.write(newData)
        print(f'Capture done. Captured {len(newData)} bytes')
        print(f'Exiting with status {self.status}')


class EnetStream_AWR2944(QObject):
    fin = pyqtSignal('PyQt_PyObject')
    def __init__(self):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.conn = None
        self.addr = None

    def hex2(self, x):
        return ('0' * (len(x) % 2)) + x

    def convert(self, s):
        i = int(s, 16)  # convert from hex to a Python int
        cp = pointer(c_int(i))  # make this into a c integer
        fp = cast(cp, POINTER(c_float))  # cast the int pointer to a float pointer
        return fp.contents.value  # dereference the pointer, get the float

    def connect_interface(self):
        self.socket.bind((HOST, PORT))
        self.socket.listen()
        self.socket.setblocking(False)
        print(f'Connection Initialized...')
        return self.socket

    def captureData(self, conn=None):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.bind((HOST, PORT))
            s.listen()
            conn, addr = s.accept()
            while conn:
                frame_data = bytearray(b'')
                outputDict = {}
                # Read Full Magic Word
                magic_word = conn.recv(8)
                frame_data += bytearray(magic_word)
                if magic_word != UART_MAGIC_WORD:
                    # print('Frame data mismatch!')
                    pass
                else:
                    version_bytes = conn.recv(4)
                    frame_data += bytearray(version_bytes)

                    length_bytes = conn.recv(4)
                    frame_data += bytearray(length_bytes)
                    frame_length = int.from_bytes(length_bytes, byteorder='little')

                    platform_bytes = conn.recv(4)
                    frame_data += bytearray(platform_bytes)

                    frame_num_bytes = conn.recv(4)
                    frame_data += bytearray(frame_num_bytes)
                    print('Frame Num -->', int.from_bytes(frame_num_bytes, byteorder='little'))

                    frame_length -= 24
                    remaining_data = conn.recv(frame_length)
                    frame_data += bytearray(remaining_data)

                    outputDict = parseStandardFrame(frame_data)
                    print('Num Obj =', outputDict['numDetectedObj'])
                    self.fin.emit(outputDict)
                # return outputDict
