# ----- Imports -------------------------------------------------------
# Standard imports
import random
import typing
import numpy as np
import time
import pdb
import os
import cv2
import copy
# PyQT imports
from PyQt5.QtCore import QDateTime, QObject, Qt, QTimer, QThread, pyqtSignal
from PyQt5.QtWidgets import (QApplication, QCheckBox, QComboBox, QDateTimeEdit,
                             QDial, QDialog, QGridLayout, QGroupBox, QHBoxLayout, QLabel, QLineEdit,
                             QProgressBar, QPushButton, QRadioButton, QScrollBar, QSizePolicy,
                             QSlider, QSpinBox, QStyleFactory, QTableWidget, QTabWidget, QTextEdit,
                             QVBoxLayout, QWidget, QFileDialog)
from PyQt5.QtGui import QPainter, QColor, QFont, QPen
from PyQt5 import *
import pyqtgraph as pg
import pyqtgraph.opengl as gl

# Local Imports
from gui_parser import uartParser
from gui_common import *
from graphUtilities import *
from parseFrame import *
from gui_main import Window
from parseTLVs import *
from datetime import datetime
import socket

# DEFINES
stationary_symbol = '+'
moving_symbol = 'o'
tracked_symbol = 'x'
start_count = 0
stationary_size = 7
moving_size = 10
tracked_size = 15
file_cnt_flag = 0
stationary_color = pg.mkBrush(0, 255, 0, 255)
moving_color = pg.mkBrush(0, 0, 255, 255)
tracked_color = pg.mkBrush(255, 0, 0, 255)

configuration = "\n{\"Device Configuration\":\n\t[\n{\"dfeDataOutputMode\": \"1\"},\n \
{\"channelCfg\" : \"15 15 0\"},\n \
{\"adcCfg\": \"2 0\"},\n  \
{\"adcbufCfg\": \"-1 1 0 0 1\"},\n  \
{\"lowPower\" :\"0 0\"},\n  \
{\"profileCfg\": \"0 77 3.5 3.5 17.33 0 0 8.883 0 384 30000 0 0 42\"},\n  \
{\"chirpCfg\" :\"0 5 0 0 0 0 0 15\"},\n  \
{\"frameCfg\": \"0 5 128 0 384 50 1 0\"},\n  \
{\"guiMonitor\": \"-1 3 0 0 0 0 0 1 1\"},\n  \
{\"cfarCfg\" :\"-1 1 1 3 16 0 0 1 12.0 0 24 0\"},\n  \
{\"cfarCfg\" :\"-1 0 0 3 16 0 0 1 15.0 0 7 0\"},\n  \
{\"compressionCfg\" :\"-1 1 0 0.5 8\"},\n  \
{\"intfMitigCfg\" :\"-1 15 18\"},\n  \
{\"localMaxCfg\" :\"-1 4 40\"},\n  \
{\"antennaCalibParams\" :\"0.78 -0.16 0.78 -0.29 0.77 -0.51 0.52 -0.64 0.76 -0.24 0.76 -0.38 0.72 -0.61 0.46 -0.71 0.83 -0.09 0.86 -0.28 0.82 -0.52 0.59 -0.68 0.84 -0.10 0.87 -0.26 0.86 -0.51 0.61 -0.66\"},\n  \
{\"analogMonitor\": \"0 0\"},\n  \
{\"calibData\" :\"0 0 0\"},\n  \
{\"aoaFovCfg\" :\"-1 -85 85 -30 30\"},\n  \
{\"appSceneryParams\" :\"0.0 0.0 1.0 0.0 0.0 -14.0 14.0 1.0 231.0 -5.0 5.0\"},\n  \
{\"appGatingParams\" : \"8.0 10.0 8.0 4.0 40.0\"},\n  \
{\"appStateParams\" :\"3 2 10 100 10 0\"},\n  \
{\"appAllocParams\" :\"20.0 20.0 1.0 6 4.0 20.0\"},\n  \
{\"gtrack\" :\"1 800 30 0.0 40.8781 0.1065 1.0 10.0 0.0 0.050 0\"},\n  \
{\"ransac\" : \"1 200 1.0\"}\n \t],\n\"Frame\":[{"



class CameraSearchThread(QThread):
    camerasFound = pyqtSignal(list)  # Signal to emit the list of cameras

    def run(self):
        self.numCameras = 3 #change this to change the maximum number of cameras you search for
        available_cameras = []
        for index in range(self.numCameras):
            cap = cv2.VideoCapture(index)
            if cap.isOpened():
                available_cameras.append(index)
                cap.release()
        self.camerasFound.emit(available_cameras)


class replayThread(QThread):
    fin = pyqtSignal('PyQt_PyObject')

    def __init__(self, file):
        QThread.__init__(self)
        self.file = file
        self.pause = False
        self.status = 0
        self.totalBytesParsed = 0
        self.isSeekClicked = 0 #check if seek is clicked, it is =1 if it is clicked, so we will process the click and make it 0 again
        self.seekFrame = 0 #the frame number to seek to
        self.playback_speed = 2
        self.frame_positions = {}  # Dictionary to store frame number and its byte position
        self.frame_number = 1 #starting from first frame
        capturedFileName = file
        if capturedFileName:
            print(f"Replaying the file {capturedFileName}")
            self.fp = open(capturedFileName, 'rb')  # Keep file open for seeking
            self.readNumBytes = os.path.getsize(capturedFileName)
            print(f"File Size: {self.readNumBytes} bytes")
            self.allBinData = self.fp.read()  # Read the entire binary data for processing
            self.fp.close()

        self._index_frames()  # Index all frames and their positions
        self.currFrameIdx = 0

    def _index_frames(self):
        """Index the starting position of each frame in the file."""
        index = 0
        frame_number = 0

        while index < self.readNumBytes:
            magic_word = self.allBinData[index:index+8]
            if magic_word == UART_MAGIC_WORD:
                # Found a frame, store the start position
                self.frame_positions[frame_number] = index
                frame_number += 1

                # Move to the next frame by calculating the frame length
                length_bytes = self.allBinData[index+12:index+16]
                frame_length = int.from_bytes(length_bytes, byteorder='little')
                index += frame_length
            else:
                index += 1  # Keep searching for the next magic word

        print(f"Total Frames Indexed: {len(self.frame_positions)}")
        self.total_frames = len(self.frame_positions)

    def _process_frame(self, frame_number):
        """Process a single frame using the indexed frame positions."""
        
        # Get the start index of the frame from the precomputed positions
        index = self.frame_positions[frame_number]
        frame_data = bytearray(b'')
        magic_word = self.allBinData[index:index+8]
        frame_data += bytearray(magic_word)

        if magic_word == UART_MAGIC_WORD:
            version_bytes = self.allBinData[index+8:index+12]
            frame_data += bytearray(version_bytes)

            length_bytes = self.allBinData[index+12:index+16]
            frame_data += bytearray(length_bytes)
            frame_length = int.from_bytes(length_bytes, byteorder='little')

            platform_bytes = self.allBinData[index+16:index+20]
            frame_data += bytearray(platform_bytes)

            frame_num_bytes = self.allBinData[index+20:index+24]
            frame_data += bytearray(frame_num_bytes)
            frame_number = int.from_bytes(frame_num_bytes, byteorder='little')
            print(f"Processing Frame Num: {frame_number}")

            remaining_data = self.allBinData[index+24:index+frame_length]
            frame_data += bytearray(remaining_data)

            outputDict, status = parseStandardFrame(frame_data)
            if status == -1:
                print(f"frame partially corrupt {frame_number}")
                
                self.totalBytesParsed += frame_length
                if index + frame_length > self.readNumBytes:
                    print(f"Frame data exceeded file size. Frame number: {frame_number}")
                # time.sleep(0.05/self.playback_speed) #control speed
                self.fin.emit(outputDict)
                
                
            else:
                print(f"Frame {frame_number} processed. Num Obj = {outputDict['numDetectedObj']}")

                self.totalBytesParsed += frame_length
                if index + frame_length > self.readNumBytes:
                    print(f"Frame data exceeded file size. Frame number: {frame_number}")

                # time.sleep(0.05/self.playback_speed) #control speed
                self.fin.emit(outputDict)               

    def run(self):
        if self.frame_number <= len(self.frame_positions):
            while self.pause:
                time.sleep(0.1)
                if self.isSeekClicked == 1:     #if paused but seek is clicked, then we will display only that one frame
                    self.frame_number = self.seekFrame
                    self.isSeekClicked = 0 #reset the seek click
                    self._process_frame(self.frame_number)

                if not self.pause:
                    break

            if not self.pause:
                if self.isSeekClicked == 1: #if it is playing, and I click seek, then change the frame number for processing and let it process from there
                    self.frame_number = self.seekFrame
                    self.isSeekClicked = 0 #resetting the button for the next seek
                self._process_frame(self.frame_number)
                self.frame_number+=1
                if self.frame_number == (len(self.frame_positions)):
                    print("file replayed")
                    self.pause = True
                    self.frame_number = 1 #paused the file and reset the frame to 1, so if I hit play again, it replays.

        # else:
        #     print("file replayed")
        #     self.pause = 1
        #     self.frame_number = 1 #paused the file and reset to frame 1



class parseUartThread(QThread):
    fin = pyqtSignal('PyQt_PyObject')

    def __init__(self, uParser, CaptureState, PlaybackState, ParseState, enetStream=None, server_socket=None,
                 canStream=None):   #, replayStream = None
        QThread.__init__(self)
        self.parser = uParser
        self.capture_state = CaptureState
        self.Playback_state = PlaybackState
        if ParseState == True:
            self.parse_state = 1
        else:
            self.parse_state = 0
        self.binData = bytearray(0)
        self.first_file = True
        self.filepath = datetime.now().strftime("%m_%d_%Y_%H_%M_%S")
        self.now_time = datetime.now().strftime("%H:%M:%S %p")
        self.enetStream = enetStream
        self.serverSocket = server_socket
        self.canStream = canStream
        # self.replayStream = replayStream
        self.pause = False
        self.buffers = [{}, {}]
        self.active_buffer_index = 0


    def run(self):
        global start_count
        start_count = start_count + 1

        if self.canStream is not None:
            while 1:
                flag, outputDict = self.canStream.read_CANFD()
                if flag:
                    break
            self.fin.emit(outputDict)

        elif self.enetStream is not None:
            print('Data capturing via Ethernet')

            HOST = '192.168.0.100'  # Local IP Address
            PORT = 7  # Port to listen on

            UDP_IP = '192.168.0.136'
            UDP_PORT = 8080

            device = 2544
            if device == 2544:
                self.enetStream.captureData()

            else:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                    s.bind((HOST, PORT))
                    s.listen()
                    conn, addr = s.accept()
                    with conn:
                        while 1:
                            frame_data = b''
                            # time.sleep(0.007)
                            header = conn.recv(4000)
                            print(header)
                            if header.__contains__(UART_MAGIC_WORD):
                                time.sleep(0.004)
                                body = conn.recv(4000)
                                frame_data += bytearray(header) + bytearray(body)
                                output_dict = parseStandardFrame(frame_data)
                                print(f"Header Length = {len(header)}, Body Length = {len(body)}, Detected Objects = {output_dict['numDetectedObj']}")
                                self.fin.emit(output_dict)

        else:
            if self.parser.parserType == "SingleCOMPort":
                new_data = self.parser.readAndParseUartSingleCOMPort(self.capture_state, self.Playback_state)

                # Update the inactive buffer
                inactive_index = 1 - self.active_buffer_index
                self.buffers[inactive_index].update(new_data)

                # Toggle the active buffer
                self.active_buffer_index = 1 - self.active_buffer_index

                # Assign the newly active buffer to outputDict
                outputDict = self.buffers[self.active_buffer_index]

            else:
                try:
                    new_data = self.parser.readAndParseUartDoubleCOMPort(self.capture_state, self.Playback_state)
                    # Update the inactive buffer
                    inactive_index = 1 - self.active_buffer_index
                    self.buffers[inactive_index].update(new_data)

                    # Toggle the active buffer
                    self.active_buffer_index = 1 - self.active_buffer_index

                    # Assign the newly active buffer to outputDict
                    outputDict = self.buffers[self.active_buffer_index]

                    if global_settings.demo_type == DEMO_NAME_HECR:
                        detObj_compact = outputDict['detObj_compact']
                        trackObj = outputDict['trackedObj']
                        Ransac_Filter_obj = outputDict['detObj_RansacFilter']

                        if (self.parse_state == 1):
                            # First file requires the path to be set up
                            if (self.first_file is True):
                                if (os.path.exists('Stored Data/') == False):
                                    # Note that this will create the folder in the caller's path, not necessarily in the Industrial Viz Folder
                                    os.mkdir('Stored Data/')
                                self.first_file = False
                            num_stationary = len(Ransac_Filter_obj.RansacFilter) - np.count_nonzero(
                                Ransac_Filter_obj.RansacFilter)
                            num_moving = len(Ransac_Filter_obj.RansacFilter) - num_stationary
                            num_tracked = trackObj.numTLV
                            if start_count == 1:
                                str_Header = "*************************************************************\n\t\tParsed Data\n*************************************************************\n"
                            else:
                                str_Header = ""

                            cfg_state = uartParser.retcfgstate()

                            if ((cfg_state == 1) & (start_count == 1)):
                                str_cfg = str(Window.retcfg())
                                # TODO cfg info in parsed file for selected config
                            elif ((cfg_state == 0) & (start_count == 1)):
                                str_cfg = str(configuration)
                            else:
                                str_cfg = ""
                            if start_count == 1:
                                str_framenum = "\n\"Frame number: " + str(outputDict['frameNum']) + "\"" + ":" + "[{"
                            else:
                                str_framenum = ",\"Frame number: " + str(outputDict['frameNum']) + "\"" + ":" + "[{"
                            str_time = "\n\"Time Stamp\": " + "\"" + str(self.now_time) + "\"," + "\n\n"
                            str_numObj = "\"Number of detected objects\": " + "\"" + str(
                                outputDict['numDetectedObj']) + "\"," + "\n"
                            str_obj = "\"Number of stationary Objects\": " + "\"" + str(
                                num_stationary) + "\"," + "\n\"Number of moving objects\": " + "\"" + str(
                                num_moving) + "\"," + "\n" + "\"Number of tracked objects\": " + "\"" + str(
                                num_tracked) + "\"," + "\n\n"
                            str_detHead = "\"Detected Object Information\":\n\t["
                            str_detinfo = ""
                            for i in range(len(detObj.x)):
                                str_detinfo += "\n{\"Object number\": " + "\"" + str(
                                    i + 1) + "\"," + "\n\t\"x\": " + "\"" + str(
                                    ('%.2f' % detObj.x[i])) + " m" + "\"," + "\n\t\"y\": " + "\"" + str(
                                    '%.2f' % detObj.y[i]) + " m" + "\"," + "\n\t\"z\": " + "\"" + str(
                                    '%.2f' % detObj.z[i]) + " m" + "\"," + "\n\t\"range\": " + "\"" + str(
                                    '%.2f' % detObj.range[i]) + " m" + "\"," + "\n\t\"velocity\": " + "\"" + str(
                                    '%.2f' % detObj.doppler[i]) + " m/s" "\"},"
                            str_detinfo = str_detinfo[:-1]
                            str_detinfo += "\t]\n}]"
                            str_trackinfo = ""
                            str_trackHead = ""
                            if trackObj.posX is not None:
                                str_trackHead = ",\n\"Tracked Object Information\":\n\t["
                                for i in range(len(trackObj.posX)):
                                    str_trackinfo += "{\"Object number\": " + "\"" + str(
                                        i + 1) + "\"," + "\n\t\"x\": " + "\"" + str(
                                        ('%.2f' % trackObj.posX[i])) + " m" + "\"," + "\n\t\"y\": " + "\"" + str(
                                        '%.2f' % trackObj.posY[i]) + " m" + "\"," + "\n\t\"z\": " + "\"" + str(
                                        '%.2f' % trackObj.posZ[i]) + " m" + "\"," + "\n\t\"range\": " + "\"" + str(
                                        '%.2f' % trackObj.range[i]) + " m" + "\"," + "\n\t\"velocity\": " + "\"" + str(
                                        '%.2f' % trackObj.doppler[i]) + " m/s" + "\"},"
                                str_trackinfo = str_trackinfo[:-1]
                                str_trackinfo += "\t]\n}]"
                            else:
                                str_trackinfo += ""
                            fileName = 'Stored Data/' + 'OutputParsedData' + self.filepath + '.json'
                            toSave = str_cfg + str_framenum + str_time + str_numObj + str_obj + str_detHead + str_detinfo + str_trackHead + str_trackinfo
                            bfile = open(fileName, 'a')
                            bfile.write(toSave)
                            bfile.close()
                        self.fin.emit(outputDict)
                    else:
                        self.fin.emit(outputDict)
                except KeyError as e:
                    print(f"error is {e}")


class sendCommandThread(QThread):
    done = pyqtSignal()

    def __init__(self, uParser, command):
        QThread.__init__(self)
        self.parser = uParser
        self.command = command

    def run(self):
        self.parser.sendLine(self.command)
        self.done.emit()


class updateQTTargetThread3D(QThread):
    done = pyqtSignal()

    def __init__(self, outputDict, pointCloud, targets, scatter, pcplot, XYscatterplot, XYplot, subplot, YZscatterplot,
                 RangeDoppler_ScatterPlot,
                 numTargets, ellipsoids, detObj_compact, detObj_RansacFilter, stat_state, mov_state, track_state,
                 coords, tracked_Obj=None,
                 classifierOut=[], zRange=[-3, 3], colorGradient=[], pointColorMode="", drawTracks=True,
                 trackColorMap=None, pointBounds=False):
        QThread.__init__(self)
        self.pointCloud = pointCloud
        self.detObj_compact = detObj_compact
        self.detObj_RansacFilter = detObj_RansacFilter
        self.targets = targets
        self.scatter = scatter
        self.pcplot = pcplot
        self.XYplot = XYplot
        self.subplot = subplot
        self.YZscatterplot = YZscatterplot
        self.RangeDoppler_ScatterPlot = RangeDoppler_ScatterPlot
        self.XYscatterplot = XYscatterplot
        self.colorArray = ('r', 'g', 'b', 'w')
        self.numTargets = numTargets
        self.ellipsoids = ellipsoids
        self.coordStr = coords
        self.classifierOut = classifierOut
        self.zRange = zRange
        self.colorGradient = colorGradient
        self.pointColorMode = pointColorMode
        self.drawTracks = drawTracks
        self.trackColorMap = trackColorMap
        self.pointBounds = pointBounds
        self.trackObj = tracked_Obj
        self.show_moving_Objs = mov_state
        self.show_stationary_Objs = stat_state
        self.show_tracked_Objs = track_state
        self.outputDict = outputDict
        # This ignores divide by 0 errors when calculating the log2
        np.seterr(divide='ignore')
        self.stat_pos = None
        self.mov_pos = None
        self.track_pos =None
        self.stat_color = None
        self.mov_color = None
        self.track_color = None
        self.stat_range = None
        self.mov_range = None
        self.track_range = None
        self.stat_dop = None
        self.mov_dop = None
        self.track_dop = None
        self.symbol = None
        self.colors = None
        self.sizes = None
        # self.counter = 0
        # print(self.counter)

    def drawTrack(self, track, trackColor):
        # Get necessary track data
        tid = int(track[0])
        x = track[1]
        y = track[2]
        z = track[3]

        track = self.ellipsoids[tid]
        mesh = getBoxLinesCoords(x, y, z)
        track.setData(pos=mesh, color=trackColor, width=2, antialias=True, mode='lines')
        track.setVisible(True)

    # Return transparent color if pointBounds is enabled and point is outside pointBounds
    # Otherwise, color the point depending on which color mode we are in    
    def getPointColors(self, i):
        if (self.pointBounds['enabled']):
            xyz_coords = self.pointCloud[i, 0:3]
            if (xyz_coords[0] < self.pointBounds['minX']
                    or xyz_coords[0] > self.pointBounds['maxX']
                    or xyz_coords[1] < self.pointBounds['minY']
                    or xyz_coords[1] > self.pointBounds['maxY']
                    or xyz_coords[2] < self.pointBounds['minZ']
                    or xyz_coords[2] > self.pointBounds['maxZ']
            ):
                return pg.glColor((0, 0, 0, 0))

        # Color the points by their SNR
        if (self.pointColorMode == COLOR_MODE_SNR):
            snr = self.pointCloud[i, 4]
            # SNR value is out of expected bounds, make it white
            if (snr < SNR_EXPECTED_MIN) or (snr > SNR_EXPECTED_MAX):
                return pg.glColor('w')
            else:
                return pg.glColor(self.colorGradient.getColor((snr - SNR_EXPECTED_MIN) / SNR_EXPECTED_RANGE))

        # Color the points by their Height
        elif (self.pointColorMode == COLOR_MODE_HEIGHT):
            zs = self.pointCloud[i, 2]

            # Points outside expected z range, make it white
            if (zs < self.zRange[0]) or (zs > self.zRange[1]):
                return pg.glColor('w')
            else:
                colorRange = self.zRange[1] + abs(self.zRange[0])
                zs = self.zRange[1] - zs
                return pg.glColor(self.colorGradient.getColor(abs(zs / colorRange)))

        # Color Points by their doppler
        elif (self.pointColorMode == COLOR_MODE_DOPPLER):
            doppler = self.pointCloud[i, 3]
            # Doppler value is out of expected bounds, make it white
            if (doppler < DOPPLER_EXPECTED_MIN) or (doppler > DOPPLER_EXPECTED_MAX):
                return pg.glColor('w')
            else:
                return pg.glColor(
                    self.colorGradient.getColor((doppler - DOPPLER_EXPECTED_MIN) / DOPPLER_EXPECTED_RANGE))


        # Unknown Color Option, make all points green
        else:
            return pg.glColor('g')

    def run(self):
        # Ransac_Filter_object = None

        # Clear all previous targets
        for e in self.ellipsoids:
            if (e.visible()):
                e.hide()
        # Creating a copy of the object data to prevent it from changing value from updated framedata

        tracked_obj = None

        # Determine the size of each point based on its SNR
        with np.errstate(divide='ignore'):
            size = np.log2(self.pointCloud[:, 4])

        # Each color is an array of 4 values, so we need an numPoints*4 size 2d array to hold these values
        pointColors = np.zeros((self.pointCloud.shape[0], 4))

        # Set the color of each point
        for i in range(self.pointCloud.shape[0]):
            pointColors[i] = self.getPointColors(i)

        # HECR Plotting
        self.symbol = []
        self.colors = []
        self.sizes = []

        # Storing of position (x,y,z) has been done keeping track of indices used to store position coordinates for
        # moving, stationary and tracked objects so as to map them to a particular size and color. 

        # Stationary, moving and tracked objects are stored in 3 different indices of a particular dimension in the pos matrix
        # While extracting each of them, make sure to remove zero entries
        try:
            if self.detObj_RansacFilter != None:
                Ransac_Filter_object = copy.deepcopy(self.detObj_RansacFilter)
                det_obj = copy.deepcopy(self.detObj_compact)
                tracked_obj = copy.deepcopy(self.trackObj)
                if Ransac_Filter_object.RansacFilter is not None:
                    try:
                        pos = np.zeros((int(tracked_obj.numTLV) + det_obj.numObj, 3, 3))
                        color = np.zeros((det_obj.numObj + int(tracked_obj.numTLV), 3, 4))
                        doppler = np.zeros(((int(tracked_obj.numTLV) + det_obj.numObj), 3))
                        range_pos = np.zeros((int(tracked_obj.numTLV) + det_obj.numObj, 3))
                        if len(Ransac_Filter_object.RansacFilter) > len(det_obj.range):
                            Ransac_Filter_object.RansacFilter = Ransac_Filter_object.RansacFilter[0:len(det_obj.range)]
                        k = 0
                        i = 0
                        j = 0
                        if (det_obj.numObj > 0) & (self.show_moving_Objs & self.show_stationary_Objs & self.show_tracked_Objs):
                            for i, k in zip(range(det_obj.numObj), range(int(det_obj.numObj + tracked_obj.numTLV))):
                                
                                # i is the detected object, ransac filter's array is as big as the detected object's array, if by chance detected object is higher than ransac filter array, then we skip those points for the frame as they are wrong (corrupt data)
                                if i<len(Ransac_Filter_object.RansacFilter) and (Ransac_Filter_object.RansacFilter[i] == 1):
                                    pos[k, 0, 1] = det_obj.x[i]
                                    pos[k, 1, 1] = det_obj.y[i]
                                    pos[k, 2, 1] = det_obj.z[i]
                                    range_pos[k, 1] = det_obj.range[i]
                                    doppler[k, 1] = det_obj.doppler[i]
                                    color[k, 1] = [0, 0, 1, 1]
                                elif i>len(Ransac_Filter_object.RansacFilter):      #  the detected object's index is out of bounds for ransac filter's array, just skip it as data is wrong/corrupt
                                    # print(f"detected object is out of bounds for ransac filter. Obj Num: {i}")
                                    continue
                                else:
                                    pos[k, 0, 0] = det_obj.x[i]
                                    pos[k, 1, 0] = det_obj.y[i]
                                    pos[k, 2, 0] = det_obj.z[i]
                                    range_pos[k, 0] = det_obj.range[i]
                                    doppler[k, 0] = det_obj.doppler[i]
                                    color[k, 0] = [0, 1, 0, 1]


                            if (tracked_obj is not None) & (tracked_obj.numTLV > 0):
                                for j in range(int(tracked_obj.numTLV)):
                                    pos[k + j + 1, 0, 2] = tracked_obj.posX[j]
                                    pos[k + j + 1, 1, 2] = tracked_obj.posY[j]
                                    pos[k + j + 1, 2, 2] = tracked_obj.posZ[j]
                                    range_pos[k + j + 1, 2] = tracked_obj.range[j]
                                    doppler[k + j + 1, 2] = tracked_obj.doppler[j]
                                    color[k + j + 1, 2] = [1, 0, 0, 1]
                        elif (det_obj.numObj > 0) & (self.show_moving_Objs & self.show_tracked_Objs):
                            for i, k in zip(range(det_obj.numObj), range(int(det_obj.numObj + tracked_obj.numTLV))):
                                if i<len(Ransac_Filter_object.RansacFilter) and (Ransac_Filter_object.RansacFilter[i] == 1): 
                                    pos[k, 0, 1] = det_obj.x[i]
                                    pos[k, 1, 1] = det_obj.y[i]
                                    pos[k, 2, 1] = det_obj.z[i]
                                    range_pos[k, 1] = det_obj.range[i]
                                    doppler[k, 1] = det_obj.doppler[i]
                                    color[k, 1] = [0, 0, 1, 1]
                                elif i>len(Ransac_Filter_object.RansacFilter):      # the detected object's index is out of bounds for ransac filter's array, just skip it as it is wrong
                                    # print("detected object is out of bounds for ransac filter. Obj Num: "+i)
                                    continue

                            if (tracked_obj is not None) & (tracked_obj.numTLV > 0):
                                for j in range(int(tracked_obj.numTLV)):
                                    pos[k + j + 1, 0, 2] = tracked_obj.posX[j]
                                    pos[k + j + 1, 1, 2] = tracked_obj.posY[j]
                                    pos[k + j + 1, 2, 2] = tracked_obj.posZ[j]
                                    range_pos[k + j + 1, 2] = tracked_obj.range[j]
                                    doppler[k + j + 1, 2] = tracked_obj.doppler[j]
                                    color[k + j + 1, 2] = [1, 0, 0, 1]
                        elif (det_obj.numObj > 0) & (self.show_moving_Objs & self.show_stationary_Objs):
                            for i, k in zip(range(det_obj.numObj), range(int(det_obj.numObj + tracked_obj.numTLV))):
                                if i<len(Ransac_Filter_object.RansacFilter) and (Ransac_Filter_object.RansacFilter[i] == 1): 
                                    pos[k, 0, 1] = det_obj.x[i]
                                    pos[k, 1, 1] = det_obj.y[i]
                                    pos[k, 2, 1] = det_obj.z[i]
                                    range_pos[k, 1] = det_obj.range[i]
                                    doppler[k, 1] = det_obj.doppler[i]
                                    color[k, 1] = [0, 0, 1, 1]
                                elif i>len(Ransac_Filter_object.RansacFilter):      # the detected object's index is out of bounds for ransac filter's array, just skip it as it is wrong
                                    # print("detected object is out of bounds for ransac filter. Obj Num: "+i)
                                    continue
                                else:
                                    pos[k, 0, 0] = det_obj.x[i]
                                    pos[k, 1, 0] = det_obj.y[i]
                                    pos[k, 2, 0] = det_obj.z[i]
                                    range_pos[k, 0] = det_obj.range[i]
                                    doppler[k, 0] = det_obj.doppler[i]
                                    color[k, 0] = [0, 1, 0, 1]
                        elif (det_obj.numObj > 0) & (self.show_stationary_Objs & self.show_tracked_Objs):
                            for i, k in zip(range(det_obj.numObj), range(int(det_obj.numObj + tracked_obj.numTLV))):
                                if i<len(Ransac_Filter_object.RansacFilter) and (Ransac_Filter_object.RansacFilter[i] == 0):
                                    pos[k, 0, 0] = det_obj.x[i]
                                    pos[k, 1, 0] = det_obj.y[i]
                                    pos[k, 2, 0] = det_obj.z[i]
                                    range_pos[k, 0] = det_obj.range[i]
                                    doppler[k, 0] = det_obj.doppler[i]
                                    color[k, 0] = [0, 1, 0, 1]
                                elif i>len(Ransac_Filter_object.RansacFilter):      # the detected object's index is out of bounds for ransac filter's array, just skip it as it is wrong
                                    # print("detected object is out of bounds for ransac filter. Obj Num: "+i)
                                    continue

                            if (tracked_obj is not None) & (tracked_obj.numTLV > 0):
                                for j in range(int(tracked_obj.numTLV)):
                                    pos[k + j + 1, 0, 2] = tracked_obj.posX[j]
                                    pos[k + j + 1, 1, 2] = tracked_obj.posY[j]
                                    pos[k + j + 1, 2, 2] = tracked_obj.posZ[j]
                                    range_pos[k + j + 1, 2] = tracked_obj.range[j]
                                    doppler[k + j + 1, 2] = tracked_obj.doppler[j]
                                    color[k + j + 1, 2] = [1, 0, 0, 1]
                                k = k + int(tracked_obj.numTLV) - 1
                        elif (det_obj.numObj > 0) & (self.show_moving_Objs):
                            for i, k in zip(range(det_obj.numObj), range(int(det_obj.numObj + tracked_obj.numTLV))):
                                if i<len(Ransac_Filter_object.RansacFilter) and (Ransac_Filter_object.RansacFilter[i] == 1): #
                                    pos[k, 0, 1] = det_obj.x[i]
                                    pos[k, 1, 1] = det_obj.y[i]
                                    pos[k, 2, 1] = det_obj.z[i]
                                    range_pos[k, 1] = det_obj.range[i]
                                    doppler[k, 1] = det_obj.doppler[i]
                                    color[k, 1] = [0, 0, 1, 1]
                                elif i>len(Ransac_Filter_object.RansacFilter):      # the detected object's index is out of bounds for ransac filter's array, just skip it as it is wrong
                                    # print("detected object is out of bounds for ransac filter. Obj Num: "+ i)
                                    continue

                        elif (det_obj.numObj > 0) & (self.show_stationary_Objs):
                            for i, k in zip(range(det_obj.numObj), range(int(det_obj.numObj + tracked_obj.numTLV))):
                                if i<len(Ransac_Filter_object.RansacFilter) and (Ransac_Filter_object.RansacFilter[i] == 0):
                                    pos[k, 0, 0] = det_obj.x[i]
                                    pos[k, 1, 0] = det_obj.y[i]
                                    pos[k, 2, 0] = det_obj.z[i]
                                    range_pos[k, 0] = det_obj.range[i]
                                    doppler[k, 0] = det_obj.doppler[i]
                                    color[k, 0] = [0, 1, 0, 1]
                                elif i>len(Ransac_Filter_object.RansacFilter):      # the detected object's index is out of bounds for ransac filter's array, just skip it as it is wrong
                                    # print("detected object is out of bounds for ransac filter. Obj Num: "+i)
                                    continue

                        elif (det_obj.numObj > 0) & (self.show_tracked_Objs):
                            if (tracked_obj is not None) & (tracked_obj.numTLV > 0):
                                for j in range(int(tracked_obj.numTLV)):
                                    pos[j, 0, 2] = tracked_obj.posX[j]
                                    pos[j, 1, 2] = tracked_obj.posY[j]
                                    pos[j, 2, 2] = tracked_obj.posZ[j]
                                    range_pos[j, 2] = tracked_obj.range[j]
                                    doppler[j, 1] = tracked_obj.doppler[j]
                                    color[j, 2] = [0, 0, 1, 1]
                    except AttributeError as e:
                        print("attribute error, skipping frame")    
                # else:
                #     print("Error: Ransac Filter TLV is empty")


            else:
                numDetObj = self.outputDict['numDetectedObj']
                numTLVs = self.outputDict['numTLVs']
                det_obj = self.outputDict['pointCloud']

                pos = np.zeros((int((numTLVs) + numDetObj), 3, 3))
                color = np.zeros((numDetObj + int(numTLVs), 3, 4))
                doppler = np.zeros(((int(numTLVs) + numDetObj), 3))
                range_pos = np.zeros((int(numTLVs) + numDetObj, 3))
                i, j, k = 0, 0, 0

                if (numDetObj > 0) & (self.show_moving_Objs & self.show_stationary_Objs & self.show_tracked_Objs):
                    for i, k in zip(range(numDetObj), range(int(numDetObj + numTLVs))):
                        pos[k, 0, 0] = det_obj[i][0]
                        pos[k, 1, 0] = det_obj[i][1]
                        pos[k, 2, 0] = det_obj[i][2]
                        # range_pos[k, 0] = detObj.range[i]
                        doppler[k, 0] = det_obj[i][4]
                        color[k, 0] = [0, 1, 0, 1]
                    if (tracked_obj is not None) & (numTLVs > 0):
                        for j in range(int(numTLVs)):
                            pos[k + j + 1, 0, 2] = tracked_obj.posX[j]
                            pos[k + j + 1, 1, 2] = tracked_obj.posY[j]
                            pos[k + j + 1, 2, 2] = tracked_obj.posZ[j]
                            range_pos[k + j + 1, 2] = tracked_obj.range[j]
                            doppler[k + j + 1, 2] = tracked_obj.doppler[j]
                            color[k + j + 1, 2] = [1, 0, 0, 1]

                elif (numDetObj > 0) & (self.show_moving_Objs & self.show_tracked_Objs):
                    for i, k in zip(range(numDetObj), range(int(numDetObj + numTLVs))):
                        pos[k, 0, 0] = det_obj[i][0]
                        pos[k, 1, 0] = det_obj[i][1]
                        pos[k, 2, 0] = det_obj[i][2]
                        # range_pos[k, 0] = detObj.range[i]
                        doppler[k, 0] = det_obj[i][4]
                        color[k, 0] = [0, 1, 0, 1]
                    if (tracked_obj is not None) & (numTLVs > 0):
                        for j in range(int(numTLVs)):
                            pos[k + j + 1, 0, 2] = tracked_obj.posX[j]
                            pos[k + j + 1, 1, 2] = tracked_obj.posY[j]
                            pos[k + j + 1, 2, 2] = tracked_obj.posZ[j]
                            range_pos[k + j + 1, 2] = tracked_obj.range[j]
                            doppler[k + j + 1, 2] = tracked_obj.doppler[j]
                            color[k + j + 1, 2] = [1, 0, 0, 1]

                elif (numDetObj > 0) & (self.show_moving_Objs & self.show_stationary_Objs):
                    for i, k in zip(range(numDetObj), range(int(numDetObj + numTLVs))):
                        pos[k, 0, 0] = det_obj[i][0]
                        pos[k, 1, 0] = det_obj[i][1]
                        pos[k, 2, 0] = det_obj[i][2]
                        # range_pos[k, 0] = detObj.range[i]
                        doppler[k, 0] = det_obj[i][4]
                        color[k, 0] = [0, 1, 0, 1]

                elif (numDetObj > 0) & (self.show_stationary_Objs & self.show_tracked_Objs):
                    for i, k in zip(range(numDetObj), range(int(numDetObj + numTLVs))):
                        pos[k, 0, 0] = det_obj[i][0]
                        pos[k, 1, 0] = det_obj[i][1]
                        pos[k, 2, 0] = det_obj[i][2]
                        # range_pos[k, 0] = detObj.range[i]
                        doppler[k, 0] = det_obj[i][4]
                        color[k, 0] = [0, 1, 0, 1]
                    if (tracked_obj is not None) & (numTLVs > 0):
                        for j in range(int(numTLVs)):
                            pos[k + j + 1, 0, 2] = tracked_obj.posX[j]
                            pos[k + j + 1, 1, 2] = tracked_obj.posY[j]
                            pos[k + j + 1, 2, 2] = tracked_obj.posZ[j]
                            range_pos[k + j + 1, 2] = tracked_obj.range[j]
                            doppler[k + j + 1, 2] = tracked_obj.doppler[j]
                            color[k + j + 1, 2] = [1, 0, 0, 1]
                        k = k + int(numTLVs) - 1

                elif (numDetObj > 0) & (self.show_moving_Objs):
                    for i, k in zip(range(numDetObj), range(int(numDetObj + numTLVs))):
                        pos[k, 0, 0] = det_obj[i][0]
                        pos[k, 1, 0] = det_obj[i][1]
                        pos[k, 2, 0] = det_obj[i][2]
                        # range_pos[k, 0] = detObj.range[i]
                        doppler[k, 0] = det_obj[i][4]
                        color[k, 0] = [0, 1, 0, 1]

                elif (numDetObj > 0) & (self.show_stationary_Objs):
                    for i, k in zip(range(numDetObj), range(int(numDetObj + numTLVs))):
                        pos[k, 0, 0] = det_obj[i][0]
                        pos[k, 1, 0] = det_obj[i][1]
                        pos[k, 2, 0] = det_obj[i][2]
                        # range_pos[k, 0] = detObj.range[i]
                        doppler[k, 0] = det_obj[i][4]
                        color[k, 0] = [0, 1, 0, 1]

                elif (numDetObj > 0) & (self.show_tracked_Objs):
                    if (tracked_obj is not None) & (numTLVs > 0):
                        for j in range(int(numTLVs)):
                            pos[j, 0, 2] = tracked_obj.posX[j]
                            pos[j, 1, 2] = tracked_obj.posY[j]
                            pos[j, 2, 2] = tracked_obj.posZ[j]
                            range_pos[j, 2] = tracked_obj.range[j]
                            doppler[j, 1] = tracked_obj.doppler[j]
                            color[j, 2] = [0, 0, 1, 1]
            
            self.stat_pos = pos[:, :, 0]
            self.mov_pos = pos[:, :, 1]
            self.track_pos = pos[:, :, 2]
            self.stat_color = color[:, 0]
            self.mov_color = color[:, 1]
            self.track_color = color[:, 2]
            self.stat_range = range_pos[:, 0]
            self.mov_range = range_pos[:, 1]
            self.track_range = range_pos[:, 2]
            self.stat_dop = doppler[:, 0]
            self.mov_dop = doppler[:, 1]
            self.track_dop = doppler[:, 2]
            self.mov_color = self.mov_color[~np.all(self.mov_pos == 0, axis=1)]
            self.track_color = self.track_color[~np.all(self.track_pos == 0, axis=1)]
            self.track_range = self.track_range[~np.all(self.track_pos == 0, axis=1)]
            self.mov_range = self.mov_range[~np.all(self.mov_pos == 0, axis=1)]
            self.track_dop = self.track_dop[~np.all(self.track_pos == 0, axis=1)]
            self.mov_dop = self.mov_dop[~np.all(self.mov_pos == 0, axis=1)]
            self.mov_pos = self.mov_pos[~np.all(self.mov_pos == 0, axis=1)]
            self.track_pos = self.track_pos[~np.all(self.track_pos == 0, axis=1)]
            

            for i in range(len(self.stat_pos)):
                self.symbol.append(stationary_symbol)
                self.sizes.append(stationary_size)
                self.colors.append(stationary_color)
            for i in range(len(self.mov_pos)):
                self.symbol.append(moving_symbol)
                self.sizes.append(moving_size)
                self.colors.append(moving_color)
            for i in range(len(self.track_pos)):
                self.symbol.append(tracked_symbol)
                self.sizes.append(tracked_size)
                self.colors.append(tracked_color)
            position = np.concatenate((np.concatenate((self.stat_pos, self.mov_pos)), self.track_pos))
            pointcolor = np.concatenate((np.concatenate((self.stat_color, self.mov_color)), self.track_color))
            objectRange = np.concatenate((np.concatenate((self.stat_range, self.mov_range)), self.track_range))
            objectDoppler = np.concatenate((np.concatenate((self.stat_dop, self.mov_dop)), self.track_dop))
            self.scatter.setData(pos=position, color=pointcolor, size=np.float32(self.sizes))
            self.XYscatterplot.setData(position[:, 0], position[:, 1], symbol=self.symbol, brush=self.colors, size=np.array(self.sizes))
            self.YZscatterplot.setData(position[:, 1], position[:, 2], symbol=self.symbol, brush=self.colors, size=self.sizes)
            self.RangeDoppler_ScatterPlot.setData(objectRange, objectDoppler, symbol=self.symbol, brush=self.colors, size=self.sizes)
            # QApplication.processEvents() # screen refresh issue get stuck sometimes, this could work for this

        except UnboundLocalError or AttributeError as err:
            print(f"skipping due to error {err}")
            # continue  

        # Graph the targets
        try:
            if (self.drawTracks):
                if (self.targets is not None):
                    for track in self.targets:
                        trackID = int(track[0])
                        trackColor = self.trackColorMap[trackID]
                        self.drawTrack(track, trackColor)
        except:
            print("Unable to draw all tracks, ignoring and continuing execution...")
        self.done.emit()
