from PCANBasic import *
from parseFrame import *
from gui_common import *

class CANFD_Interface:
    def __init__(self):
        self.pcanObj = PCANBasic()
        self.pcanHandle = PCAN_NONEBUS
        self.isFD = True
        self.canRead = False
        # self.bitrate = "f_clock_mhz=80, nom_brp=10, nom_tseg1=5, nom_tseg2=2, nom_sjw=2, data_brp=1, data_tseg1=11, data_tseg2=4, data_sjw=4"
        self.bitrate = "f_clock_mhz=80, nom_brp=1, nom_tseg1=67, nom_tseg2=12, nom_sjw=12, data_brp=1, data_tseg1=13, data_tseg2=2, data_sjw=1"
        self.connected = False
        self.terminated = False
        self.bin_data = bytearray(b'')
        self.outputDict = {}

    def init_connection(self):
        pcanChannels = self.pcanObj.GetValue(PCAN_NONEBUS, PCAN_ATTACHED_CHANNELS)
        channel = None
        for chan in pcanChannels[1]:
            channel = chan
            PCAN_DEVICE_LIST.append(chan.device_name)
        self.pcanHandle = int(str(hex(channel.channel_handle)), 16)
        result = self.pcanObj.InitializeFD(self.pcanHandle, bytes(self.bitrate, 'utf-8'))
        if result is not PCAN_ERROR_OK:
            print('Error! CANFD connection could not be established')
        else:
            print('CANFD Connection Successful')
            self.configure_tracefile()

        self.set_connection_status(result == PCAN_ERROR_OK)

    def read_CANFD(self):
        f = 0
        result = self.pcanObj.ReadFD(self.pcanHandle)
        if result[0] == PCAN_ERROR_OK:
            f = self.process_messageFD(result[1:])
        return f, self.outputDict

    def process_messageFD(self, *args):
        the_msg = args[0][0]
        # time_stamp = args[0][1]

        new_msg = TPCANMsgFD()
        new_msg.ID = the_msg.ID
        new_msg.DLC = the_msg.DLC
        new_msg.MSGTYPE = the_msg.MSGTYPE
        new_msg.DATA = the_msg.DATA

        if new_msg.ID != 1:  # if not connection status
            if new_msg.ID == int('0xC1', 16):
                self.bin_data = bytearray(b'')
                self.bin_data += bytearray(new_msg.DATA[:40])
            elif new_msg.ID == int('0xB1', 16):
                self.outputDict, status = parseStandardFrame(self.bin_data)
                return 1
            else:
                self.bin_data += bytearray(new_msg.DATA[:self.get_length_from_dlc(new_msg.DLC)])

        return 0
        # print(new_msg)
        # new_time_stamp = TPCANTimestampFD()
        # new_time_stamp.value = time_stamp.micros + (1000 * time_stamp.millis) + (0x100000000 * 1000 * time_stamp.millis_overflow)

    def set_connection_status(self, bconn=True):
        self.connected = bconn

    def configure_tracefile(self):
        # Configure the maximum size of a trace file to 5 megabytes
        #
        iBuffer = 5
        stsResult = self.pcanObj.SetValue(self.pcanHandle, PCAN_TRACE_SIZE, iBuffer)
        if stsResult != PCAN_ERROR_OK:
            print(stsResult)

        iBuffer = TRACE_FILE_SINGLE | TRACE_FILE_OVERWRITE
        stsResult = self.pcanObj.SetValue(self.pcanHandle, PCAN_TRACE_CONFIGURE, iBuffer)
        if stsResult != PCAN_ERROR_OK:
            print(stsResult)

    def get_length_from_dlc(self, dlc):
        if dlc <= 8:
            return dlc
        if dlc == 9:
            return 12
        elif dlc == 10:
            return 16
        elif dlc == 11:
            return 20
        elif dlc == 12:
            return 24
        elif dlc == 13:
            return 32
        elif dlc == 14:
            return 48
        elif dlc == 15:
            return 64

        return dlc

    def get32bit_data(self, l):
        return (l[3] * 256) + (l[2] * 256) + (l[1] * 256) + l[0]
