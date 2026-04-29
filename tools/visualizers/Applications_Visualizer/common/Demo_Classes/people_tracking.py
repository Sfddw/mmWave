# General Library Imports
# PyQt Imports
# Local Imports
# Logger
# # Different methods to color the points 
COLOR_MODE_SNR = 'SNR'
COLOR_MODE_HEIGHT = 'Height'
COLOR_MODE_DOPPLER = 'Doppler'
COLOR_MODE_TRACK = 'Associated Track'

MAX_PERSISTENT_FRAMES = 30

import requests
from collections import deque
import numpy as np
import time
import string

from PySide2.QtCore import Qt, QThread
from PySide2.QtGui import QPixmap, QFont
import pyqtgraph.opengl as gl
import pyqtgraph as pg
from PySide2.QtWidgets import QGroupBox, QGridLayout, QLabel, QWidget, QVBoxLayout, QTabWidget, QComboBox, QCheckBox, QSlider, QFormLayout

from Common_Tabs.plot_3d import Plot3D
from Common_Tabs.plot_1d import Plot1D
from Demo_Classes.Helper_Classes.fall_detection import *
from demo_defines import *
from graph_utilities import get_trackColors, eulerRot
from gl_text import GLTextItem

from gui_threads import updateQTTargetThread3D

import logging

log = logging.getLogger(__name__)


class PeopleTracking(Plot3D, Plot1D):
    def __init__(self):
        Plot3D.__init__(self)
        Plot1D.__init__(self)
        self.fallDetection = FallDetection()
        self.tabs = None
        self.cumulativeCloud = None
        self.colorGradient = pg.GradientWidget(orientation='right')
        self.colorGradient.restoreState({'ticks': [ (1, (255, 0, 0, 255)), (0, (131, 238, 255, 255))], 'mode': 'hsv'})
        self.colorGradient.setVisible(False)
        self.maxTracks = int(5) # default to 5 tracks
        self.frameTime = int(55) # default : 55 ms
        self.trackColorMap = get_trackColors(self.maxTracks)

        self.apiUrl = "http://192.168.0.89:8000/ingest/status"
        self.apiStallId = 3                 # 화장실 칸
        self.lastApiSendTime = 0
        self.apiSendIntervalSec = 1.0       # 1초에 한 번만 전송

        self.latestTargetPresent = False
        self.latestFallDetected = False
        self.latestBreathStatus = "na"

        self.latestTargetIds = []
        self.latestPrimaryTargetId = None

    def setupGUI(self, gridLayout, demoTabs, device):
        # Init setup pane on left hand side
        statBox = self.initStatsPane()
        gridLayout.addWidget(statBox,2,0,1,1)

        demoGroupBox = self.initPlotControlPane()
        gridLayout.addWidget(demoGroupBox,3,0,1,1)

        fallDetectionOptionsBox = self.initFallDetectPane()
        gridLayout.addWidget(fallDetectionOptionsBox, 4,0,1,1)

        demoTabs.addTab(self.plot_3d, '3D Plot')
        demoTabs.addTab(self.rangePlot, 'Range Plot')
        self.device = device
        self.tabs = demoTabs

    def updateGraph(self, outputDict):
        self.plotStart = int(round(time.time()*1000))
        self.updatePointCloud(outputDict)

        self.cumulativeCloud = None

        # Track indexes on 6843 are delayed a frame. So, delay showing the current points by 1 frame for 6843
        if ('frameNum' in outputDict and outputDict['frameNum'] > 1 and len(self.previousClouds[:-1]) > 0 and DEVICE_DEMO_DICT[self.device]["isxWRx843"]):
            # For all the previous point clouds (except the most recent, whose tracks are being computed mid-frame)
            for frame in range(len(self.previousClouds[:-1])):
                # if it's not empty
                if(len(self.previousClouds[frame]) > 0):
                    # if it's the first member, assign it equal
                    if(self.cumulativeCloud is None):
                        self.cumulativeCloud = self.previousClouds[frame]
                    # if it's not the first member, concatinate it
                    else:
                        self.cumulativeCloud = np.concatenate((self.cumulativeCloud, self.previousClouds[frame]),axis=0)
        elif (len(self.previousClouds) > 0):
            # For all the previous point clouds, including the current frame's
            for frame in range(len(self.previousClouds[:])):
                # if it's not empty
                if(len(self.previousClouds[frame]) > 0):
                    # if it's the first member, assign it equal
                    if(self.cumulativeCloud is None):
                        self.cumulativeCloud = self.previousClouds[frame]
                    # if it's not the first member, concatinate it
                    else:
                        self.cumulativeCloud = np.concatenate((self.cumulativeCloud, self.previousClouds[frame]),axis=0)

        if ('numDetectedPoints' in outputDict):
            self.numPointsDisplay.setText('Points: '+ str(outputDict['numDetectedPoints']))
        if ('numDetectedTracks' in outputDict):
            self.numTargetsDisplay.setText('Targets: '+ str(outputDict['numDetectedTracks']))
        # ===== FastAPI 전송용 상태 초기화 =====
        # 기본값은 항상 사람 없음 / 낙상 없음
        self.latestFallDetected = False

        # trackData의 pid/tid 기준으로 타겟 존재 유무 판단
        self._update_target_presence_by_pid(outputDict)
# ==================================

        # # Tracks
        # for cstr in self.coordStr:
        #     cstr.setVisible(False)

        # # Plot
        # if (self.tabs.currentWidget() == self.plot_3d):
        #     if ('trackData' in outputDict):
        #         tracks = outputDict['trackData']
        #         for i in range(outputDict['numDetectedTracks']):
        #             rotX, rotY, rotZ = eulerRot(tracks[i,1], tracks[i,2], tracks[i,3], self.elev_tilt, self.az_tilt)
        #             tracks[i,1] = rotX
        #             tracks[i,2] = rotY
        #             tracks[i,3] = rotZ
        #             tracks[i,3] = tracks[i,3] + self.sensorHeight

        #         # If there are heights to display
        #         if ('heightData' in outputDict):
        #             if (len(outputDict['heightData']) != len(outputDict['trackData'])):
        #                 log.warning("WARNING: number of heights does not match number of tracks")

        #             # For each height heights for current tracks
        #             for height in outputDict['heightData']:
        #                 # Find track with correct TID
        #                 for track in outputDict['trackData']:
        #                     # Found correct track
        #                     if (int(track[0]) == int(height[0])):
        #                         tid = int(height[0])
        #                         height_str = 'tid : ' + str(height[0]) + ', height : ' + str(round(height[1], 2)) + ' m'
        #                         print("DEBUG height_str =", height_str)
        #                         print("DEBUG track xyz =", track[1], track[2], track[3])
        #                         # If this track was computed to have fallen, display it on the screen
        #                         if(self.displayFallDet.checkState() == 2):
        #                             # Compute the fall detection results for each object
        #                             fallDetectionDisplayResults = self.fallDetection.step(outputDict['heightData'], outputDict['trackData'])
        #                             if (fallDetectionDisplayResults[tid] > 0): 
        #                                 print("FALL DETECTED!!!!!!!!!!!!!!!!!!")
        #                                 height_str = height_str + " FALL DETECTED"
        #                         self.coordStr[tid].setText(height_str)
        #                         self.coordStr[tid].setX(track[1])
        #                         self.coordStr[tid].setY(track[2])
        #                         self.coordStr[tid].setZ(track[3])
        #                         self.coordStr[tid].setVisible(True)
        #                         break
        #     else:
        #         tracks = None
        #     if (self.plotComplete):
        #         self.plotStart = int(round(time.time()*1000))
        #         self.plot_3d_thread = updateQTTargetThread3D(self.cumulativeCloud, tracks, self.scatter, self.plot_3d, 0, self.ellipsoids, "", colorGradient=self.colorGradient, pointColorMode=self.pointColorMode.currentText(), trackColorMap=self.trackColorMap)
        #         self.plotComplete = 0
        #         self.plot_3d_thread.done.connect(lambda: self.graphDone(outputDict))
        #         self.plot_3d_thread.start(priority=QThread.HighPriority)
        
        # Tracks
        for cstr in self.coordStr:
            cstr.setVisible(False)

        # Plot
        if (self.tabs.currentWidget() == self.plot_3d):
            if ('trackData' in outputDict):
                tracks = outputDict['trackData']

                for i in range(outputDict['numDetectedTracks']):
                    rotX, rotY, rotZ = eulerRot(
                        tracks[i, 1], tracks[i, 2], tracks[i, 3],
                        self.elev_tilt, self.az_tilt
                    )
                    tracks[i, 1] = rotX
                    tracks[i, 2] = rotY
                    tracks[i, 3] = rotZ
                    tracks[i, 3] = tracks[i, 3] + self.sensorHeight
                    # print(self.sensorHeight)

                # heightData를 tid 기준으로 정리
                height_map = {}
                if 'heightData' in outputDict:
                    if len(outputDict['heightData']) != len(outputDict['trackData']):
                        log.warning("WARNING: number of heights does not match number of tracks")

                    for height in outputDict['heightData']:
                        height_map[int(height[0])] = float(height[1])

                # 낙상 결과도 tid 기준으로 정리
                fall_result_map = {}

                if self.displayFallDet.checkState() == 2:
                    # 실제 heightData가 있으면 그걸 사용
                    if 'heightData' in outputDict:
                        fall_input = outputDict['heightData']
                    else:
                        # 없으면 z값(track[3])을 가짜 height로 사용
                        fall_input = []
                        for track in outputDict['trackData']:
                            fall_input.append([int(track[0]), float(track[3])])

                    fallDetectionDisplayResults = self.fallDetection.step(
                        fall_input,
                        outputDict['trackData']
                    )

                    for h in fall_input:
                        h_tid = int(h[0])
                        if h_tid < len(fallDetectionDisplayResults):
                            fall_result_map[h_tid] = fallDetectionDisplayResults[h_tid]

                # trackData 기준으로 항상 라벨 표시
                for track in tracks:
                    tid = int(track[0])
                    x = round(float(track[1]), 2)
                    y = round(float(track[2]), 2)
                    z = round(float(track[3]), 2)

                    if tid in height_map:
                        height_val = round(float(height_map[tid]), 2)
                        label_text = f"tid : {tid}, height : {height_val} m, x : {x} m, y : {y} m, z : {z} m"
                        # label_text = f"x : {x}, y : {y} m, z : {z} m"
                    else:
                        # label_text = f"tid : {tid}, height : N/A, x : {x} m, y : {y} m, z : {z} m"
                        label_text = f"y : {y} m, z : {z} m"

                    if tid in fall_result_map and fall_result_map[tid] > 0:
                        label_text += " FALL DETECTED"

                        # 현재 유효한 pid/tid가 있을 때만 낙상 감지로 전송
                        if self.latestTargetPresent and tid in self.latestTargetIds:
                            self.latestFallDetected = True

                    self.coordStr[tid].setText(label_text)
                    self.coordStr[tid].setX(float(track[1]))
                    self.coordStr[tid].setY(float(track[2]))
                    self.coordStr[tid].setZ(float(track[3]))
                    self.coordStr[tid].setVisible(True)
            else:
                tracks = None

            if (self.plotComplete):
                self.plotStart = int(round(time.time()*1000))
                self.plot_3d_thread = updateQTTargetThread3D(
                    self.cumulativeCloud,
                    tracks,
                    self.scatter,
                    self.plot_3d,
                    0,
                    self.ellipsoids,
                    "",
                    colorGradient=self.colorGradient,
                    pointColorMode=self.pointColorMode.currentText(),
                    trackColorMap=self.trackColorMap
                )
                self.plotComplete = 0
                self.plot_3d_thread.done.connect(lambda: self.graphDone(outputDict))
                self.plot_3d_thread.start(priority=QThread.HighPriority)
        elif (self.tabs.currentWidget() == self.rangePlot):
            self.update1DGraph(outputDict)
            self.graphDone(outputDict)

        if ('frameNum' in outputDict):
            self.frameNumDisplay.setText('Frame: ' + str(outputDict['frameNum']))

    def graphDone(self, outputDict):
        if ('frameNum' in outputDict):
            self.frameNumDisplay.setText('Frame: ' + str(outputDict['frameNum']))

        if ('powerData' in outputDict):
            powerData = outputDict['powerData']
            self.updatePowerNumbers(powerData)

        plotTime = int(round(time.time()*1000)) - self.plotStart
        self.plotTimeDisplay.setText('Plot Time: ' + str(plotTime) + 'ms')
        self.plotComplete = 1

    def updatePowerNumbers(self, powerData):
        if powerData['power1v2'] == 65535:
            self.avgPower.setText('Average Power: N/A')
        else:
            powerStr = str((powerData['power1v2'] \
                + powerData['power1v2RF'] + powerData['power1v8'] + powerData['power3v3']) * 0.1)
            self.avgPower.setText('Average Power: ' + powerStr[:5] + ' mW')

    def _update_target_presence_by_pid(self, outputDict):
        """
        numDetectedTracks와 trackData의 pid/tid를 함께 확인해서
        실제 타겟이 있을 때만 사람 존재로 판단한다.

        기본값은 항상 사람 없음이다.
        """

        self.latestTargetPresent = False
        self.latestTargetIds = []
        self.latestPrimaryTargetId = None

        # 1) numDetectedTracks가 0이면 무조건 사람 없음
        try:
            num_tracks = int(outputDict.get('numDetectedTracks', 0) or 0)
        except:
            num_tracks = 0

        if num_tracks <= 0:
            return

        # 2) trackData가 없으면 사람 없음
        tracks = outputDict.get('trackData', None)

        if tracks is None:
            return

        try:
            if len(tracks) == 0:
                return
        except:
            return

        valid_ids = []

        # 3) numDetectedTracks 개수만큼만 검사
        #    이전/stale trackData가 더 남아있는 경우를 방지
        try:
            check_tracks = tracks[:num_tracks]
        except:
            check_tracks = tracks

        for track in check_tracks:
            try:
                pid = int(track[0])
                x = float(track[1])
                y = float(track[2])
                z = float(track[3])

                # NaN / inf 방어
                if not np.isfinite(x) or not np.isfinite(y) or not np.isfinite(z):
                    continue

                # pid가 음수면 무효
                if pid < 0:
                    continue

                # maxTracks 범위 밖이면 무효 처리
                if pid >= self.maxTracks:
                    continue

                valid_ids.append(pid)

            except Exception:
                continue

        if len(valid_ids) > 0:
            self.latestTargetPresent = True
            self.latestTargetIds = valid_ids
            self.latestPrimaryTargetId = valid_ids[0]

    def _maybe_send_stall_status(self, stall_id, target_present, fall_detected, breath_status):
        """
        FastAPI 서버로 현재 칸 상태를 전송한다.
        너무 자주 보내지 않도록 apiSendIntervalSec 간격으로 제한한다.
        """
        now = time.time()

        if (now - self.lastApiSendTime) < self.apiSendIntervalSec:
            return

        self.lastApiSendTime = now

        payload = {
            "stall_id": int(stall_id),
            "targetPresent": bool(target_present),
            "fallDetected": bool(fall_detected),
            "breathStatus": breath_status,
        }

        try:
            res = requests.post(self.apiUrl, json=payload, timeout=0.3)
            res.raise_for_status()
            print("[FastAPI SEND OK]", payload)
        except Exception as e:
            print("[FastAPI SEND FAIL]", e, payload)

    def initStatsPane(self):
        statBox = QGroupBox('Statistics')
        self.frameNumDisplay = QLabel('Frame: 0')
        self.plotTimeDisplay = QLabel('Plot Time: 0 ms')
        self.numPointsDisplay = QLabel('Points: 0')
        self.numTargetsDisplay = QLabel('Targets: 0')
        self.avgPower = QLabel('Average Power: 0 mw')
        self.statsLayout = QVBoxLayout()
        self.statsLayout.addWidget(self.frameNumDisplay)
        self.statsLayout.addWidget(self.plotTimeDisplay)
        self.statsLayout.addWidget(self.numPointsDisplay)
        self.statsLayout.addWidget(self.numTargetsDisplay)
        self.statsLayout.addWidget(self.avgPower)
        statBox.setLayout(self.statsLayout)
        return statBox

    def initPlotControlPane(self):
        plotControlBox = QGroupBox('Plot Controls')
        self.pointColorMode = QComboBox()
        self.pointColorMode.addItems([COLOR_MODE_SNR, COLOR_MODE_HEIGHT, COLOR_MODE_DOPPLER, COLOR_MODE_TRACK])

        self.displayFallDet = QCheckBox('Detect Falls')
        self.snapTo2D = QCheckBox('Snap to 2D')
        self.displayFallDet.stateChanged.connect(self.fallDetDisplayChanged)
        self.persistentFramesInput = QComboBox()
        self.persistentFramesInput.addItems([str(i) for i in range(1, MAX_PERSISTENT_FRAMES + 1)])
        self.persistentFramesInput.setCurrentIndex(self.numPersistentFrames - 1)
        self.persistentFramesInput.currentIndexChanged.connect(self.persistentFramesChanged)
        plotControlLayout = QFormLayout()
        plotControlLayout.addRow("Color Points By:",self.pointColorMode)
        plotControlLayout.addRow("Enable Fall Detection", self.displayFallDet)
        plotControlLayout.addRow("# of Persistent Frames",self.persistentFramesInput)
        plotControlLayout.addRow(self.snapTo2D)
        plotControlBox.setLayout(plotControlLayout)

        return plotControlBox

    def persistentFramesChanged(self, index):
        self.numPersistentFrames = index + 1

    def fallDetDisplayChanged(self, state):
        if state:
            self.fallDetectionOptionsBox.setVisible(True)
        else:
            self.fallDetectionOptionsBox.setVisible(False)

    def updateFallDetectionSensitivity(self):
        self.fallDetection.setFallSensitivity(((self.fallDetSlider.value() / self.fallDetSlider.maximum()) * 0.4) + 0.4) # Range from 0.4 to 0.8

    def initFallDetectPane(self):
        self.fallDetectionOptionsBox = QGroupBox('Fall Detection Sensitivity')
        self.fallDetLayout = QGridLayout()
        self.fallDetSlider = FallDetectionSliderClass(Qt.Horizontal)
        self.fallDetSlider.setTracking(True)
        self.fallDetSlider.setTickPosition(QSlider.TicksBothSides)
        self.fallDetSlider.setTickInterval(10)
        self.fallDetSlider.setRange(0, 100)
        self.fallDetSlider.setSliderPosition(50)
        self.fallDetSlider.valueChanged.connect(self.updateFallDetectionSensitivity)
        self.lessSensitiveLabel = QLabel("Less Sensitive")
        self.fallDetLayout.addWidget(self.lessSensitiveLabel,0,0,1,1)
        self.moreSensitiveLabel = QLabel("More Sensitive")
        self.fallDetLayout.addWidget(self.moreSensitiveLabel,0,10,1,1)
        self.fallDetLayout.addWidget(self.fallDetSlider,1,0,1,11)
        self.fallDetectionOptionsBox.setLayout(self.fallDetLayout)
        if(self.displayFallDet.checkState() == 2):
            self.fallDetectionOptionsBox.setVisible(True)
        else:
            self.fallDetectionOptionsBox.setVisible(False)

        return self.fallDetectionOptionsBox

    def parseTrackingCfg(self, args):
        self.maxTracks = int(args[4])
        # Parse frameTime from trackingCfg only when CLI format with 7 params is used
        if len(args) == 8:
            self.frameTime = int(args[7])
        else:
            self.frameTime = None
        self.updateNumTracksBuffer() # Update the max number of tracks based off the config file
        self.trackColorMap = get_trackColors(self.maxTracks)
        for m in range(self.maxTracks):
            # Add track gui object
            mesh = gl.GLLinePlotItem()
            mesh.setVisible(False)
            self.plot_3d.addItem(mesh)
            self.ellipsoids.append(mesh)
            # Add track coordinate string
            text = GLTextItem()
            text.setGLViewWidget(self.plot_3d)
            text.setFont(QFont('Arial', 12))   # 추가
            text.setVisible(False)
            self.plot_3d.addItem(text)
            self.coordStr.append(text)
            # Add track classifier label string
            classifierText = GLTextItem()
            classifierText.setGLViewWidget(self.plot_3d)
            classifierText.setVisible(False)
            self.plot_3d.addItem(classifierText)
            self.classifierStr.append(classifierText)

    def updateNumTracksBuffer(self):
        # Update max number of tracks and frame period for Fall Detection
        if self.frameTime is not None:
            self.fallDetection = FallDetection(self.maxTracks, self.frameTime)
        else:
            self.fallDetection = FallDetection(self.maxTracks)