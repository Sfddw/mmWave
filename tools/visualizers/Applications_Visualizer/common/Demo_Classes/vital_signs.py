from Demo_Classes.people_tracking import PeopleTracking

from gui_common import median
from demo_defines import DEVICE_DEMO_DICT

from PySide2.QtWidgets import QGroupBox, QGridLayout, QLabel, QWidget
from PySide2.QtGui import QFont
import pyqtgraph as pg
from PySide2.QtCore import Qt, QTimer

import os
import csv
import time
from datetime import datetime, timedelta

import atexit
import math
import matplotlib.pyplot as plt
import matplotlib.dates as mdates

# Vitals Configurables
MAX_VITALS_PATIENTS = 2
NUM_FRAMES_PER_VITALS_PACKET = 15
NUM_VITALS_FRAMES_IN_PLOT = 150
NUM_HEART_RATES_FOR_MEDIAN = 10
NUM_VITALS_FRAMES_IN_PLOT_IWRL6432 = 15


class VitalSigns(PeopleTracking):
    def __init__(self):
        PeopleTracking.__init__(self)
        self.hearPlotData = []
        self.breathPlotData = []
        self.vitalsDict = None
        self.numTracks = None
        self.vitalsPatientData = []
        self.xWRLx432 = False
        self.vitals = []

        # CSV 로그 저장용
        self.lastVitalLogTime = 0
        self.vitalLogIntervalSec = 1.0
        self.vitalCsvPath = os.path.join(os.path.expanduser("~"), "Desktop", "vitalsign.csv")
        self._initVitalCsv()

        # 이미지 로그 저장용
        self.lastVitalImageLogTime = 0
        self.vitalImageLogIntervalSec = 1.0
        self.vitalImageDir = os.path.join(os.path.expanduser("~"), "Desktop", "vitalsign_images")
        os.makedirs(self.vitalImageDir, exist_ok=True)

        # 전체 세션 저장용
        self.sessionStartTime = time.time()
        self.sessionSaved = False

        self.sessionElapsed = []
        self.sessionHeartRateSeries = []
        self.sessionBreathRateSeries = []
        self.sessionStatusSeries = []
        self.sessionRangeBinSeries = []
        self.sessionXSeries = []
        self.sessionYSeries = []
        self.sessionZSeries = []

        self.sessionStartDateTime = datetime.now()
        self.sessionDateTimeSeries = []
        
        self.sessionHeartWaveform = []
        self.sessionBreathWaveform = []
        self.sessionWaveIndex = []
        self.sessionWaveDateTime = []

        self.lastWavePacketDateTime = None

        self.waveSampleCounter = 0

        self.sessionOutputDir = os.path.join(os.path.expanduser("~"), "Desktop", "vitalsign_session")
        os.makedirs(self.sessionOutputDir, exist_ok=True)

        # ===== 숨참기 이벤트 표시용 =====
        # 시간축 그래프(ax1, ax3)에 쓸 이벤트 시각
        self.sessionEventTimes = []
        self.sessionEventLabels = []

        # waveform 축(ax2)에 쓸 이벤트 발생 시점의 wave sample index
        self.sessionEventWaveIndices = []
        # ============================

        atexit.register(self.saveSessionGraph)

    ## csv 저장
    def _logVitalToCsv(
        self,
        patientId,
        patientStatus,
        breathRateText,
        heartRateText,
        rangeBin,
        xValue,
        yValue,
        zValue,
        breathDeviation="",
        heartAmp="",
        breathAmp="",
        heartWaveformStr="",
        breathWaveformStr="",
        eventText=""
    ):
        now = time.time()
        if (now - self.lastVitalLogTime) < self.vitalLogIntervalSec:
            return

        self.lastVitalLogTime = now
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")

        with open(self.vitalCsvPath, mode='a', newline='', encoding='utf-8-sig') as f:
            writer = csv.writer(f)
            writer.writerow([
                timestamp,
                patientId,
                patientStatus,
                breathRateText,
                heartRateText,
                rangeBin,
                xValue,
                yValue,
                zValue,
                breathDeviation,
                heartAmp,
                breathAmp,
                heartWaveformStr,
                breathWaveformStr,
                eventText
            ])

    ## 이미지 저장 함수
    def _saveVitalPaneImage(self, patientId, patientStatus, breathRateText, heartRateText):
        now = time.time()
        if (now - self.lastVitalImageLogTime) < self.vitalImageLogIntervalSec:
            return

        self.lastVitalImageLogTime = now

        if patientId >= len(self.vitals):
            return

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        safe_status = str(patientStatus).replace(" ", "_")
        filename = f"patient{patientId}_{timestamp}_{safe_status}.png"
        save_path = os.path.join(self.vitalImageDir, filename)

        # patient pane 전체(상태 + 수치 + 그래프) 저장
        pixmap = self.vitals[patientId]['pane'].grab()
        pixmap.save(save_path, "PNG")

    ## 문자열을 숫자로 바꾸는 보조 함수
    def _to_float_or_nan(self, value):
        try:
            return float(value)
        except:
            return math.nan

    ## 세션 데이터 누적 함수
    def _appendSessionData(self, patientId, patientStatus, breathRateText, heartRateText,
                           xValue, yValue, zValue):
        elapsed = time.time() - self.sessionStartTime
        now_dt = datetime.now()

        self.sessionElapsed.append(elapsed)
        self.sessionDateTimeSeries.append(now_dt)
        self.sessionHeartRateSeries.append(self._to_float_or_nan(heartRateText))
        self.sessionBreathRateSeries.append(self._to_float_or_nan(breathRateText))
        self.sessionStatusSeries.append(patientStatus)
        self.sessionRangeBinSeries.append(self.vitalsPatientData[patientId]['rangeBin'])
        self.sessionXSeries.append(self._to_float_or_nan(xValue))
        self.sessionYSeries.append(self._to_float_or_nan(yValue))
        self.sessionZSeries.append(self._to_float_or_nan(zValue))

        # 전체 waveform도 누적 저장
        if self.vitalsDict is not None and 'heartWaveform' in self.vitalsDict and 'breathWaveform' in self.vitalsDict:
            heart_wf = list(self.vitalsDict['heartWaveform'])
            breath_wf = list(self.vitalsDict['breathWaveform'])

            sample_count = len(heart_wf)

            if sample_count > 0:
                # 현재 vitals packet 도착 시각
                current_packet_dt = now_dt

                # 이전 packet 시각이 없으면 1초를 임시 간격으로 사용
                if self.lastWavePacketDateTime is None:
                    interval_sec = 1.0
                else:
                    interval_sec = (current_packet_dt - self.lastWavePacketDateTime).total_seconds()

                    # 비정상 간격 방어
                    if interval_sec <= 0 or interval_sec > 5.0:
                        interval_sec = 1.0

                dt_per_sample = interval_sec / sample_count

                # 이전 packet ~ 현재 packet 사이에 15개 샘플을 균등 배치
                start_dt = current_packet_dt.timestamp() - interval_sec + dt_per_sample

                for idx, (h, b) in enumerate(zip(heart_wf, breath_wf)):
                    sample_dt = datetime.fromtimestamp(start_dt + idx * dt_per_sample)

                    self.sessionWaveIndex.append(self.waveSampleCounter)
                    self.sessionWaveDateTime.append(sample_dt)
                    self.sessionHeartWaveform.append(h)
                    self.sessionBreathWaveform.append(b)
                    self.waveSampleCounter += 1

                self.lastWavePacketDateTime = current_packet_dt

    # ===== 숨참기 이벤트를 세션에도 기록 =====
    def _appendSessionEvent(self, event_label):
        now_dt = datetime.now()
        self.sessionEventTimes.append(now_dt)
        self.sessionEventLabels.append(event_label)
        self.sessionEventWaveIndices.append(self.waveSampleCounter)
    # =====================================

    ## 종료 시 전체 세션 그래프 저장 함수
    def saveSessionGraph(self):
        from datetime import timedelta

        if self.sessionSaved:
            return

        if len(self.sessionElapsed) == 0:
            return

        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        save_path = os.path.join(self.sessionOutputDir, f"vitals_session_{timestamp}.svg")

        def _build_ticks_from_start(dt_list, step_seconds=10):
                if not dt_list:
                    return []

                start = dt_list[0].replace(microsecond=0)
                end = dt_list[-1].replace(microsecond=0)

                if end < start:
                    end = start

                ticks = []
                cur = start
                while cur <= end:
                    ticks.append(cur)
                    cur += timedelta(seconds=step_seconds)

                if not ticks or ticks[-1] < end:
                    ticks.append(end)

                return ticks
        
        def _apply_datetime_axis(ax, dt_list):
                if not dt_list:
                    return

                if len(dt_list) == 1:
                    one = dt_list[0]
                    ax.set_xlim(one - timedelta(seconds=1), one + timedelta(seconds=1))
                else:
                    ax.set_xlim(dt_list[0], dt_list[-1])

                ax.margins(x=0)

                ticks = _build_ticks_from_start(dt_list, step_seconds=10)
                if ticks:
                    ax.set_xticks(ticks)

                ax.xaxis.set_major_formatter(mdates.DateFormatter('%H:%M:%S'))
                ax.tick_params(axis='x', labelbottom=True)

                for label in ax.get_xticklabels():
                    label.set_rotation(30)
                    label.set_horizontalalignment('right')

        fig = plt.figure(figsize=(18, 12))

        try:
            # 1) Heart / Breath rate
            ax1 = fig.add_subplot(3, 1, 1)
            ax1.plot(self.sessionDateTimeSeries, self.sessionHeartRateSeries, label='Heart Rate')
            ax1.plot(self.sessionDateTimeSeries, self.sessionBreathRateSeries, label='Breath Rate')
            ax1.set_title(f'Vital Rate Trend (Whole Session) - {self.sessionStartDateTime.strftime("%Y/%m/%d")}')
            ax1.set_xlabel('Time')
            ax1.set_ylabel('Rate')
            ax1.grid(True)
            ax1.legend()

            _apply_datetime_axis(ax1, self.sessionDateTimeSeries)

            if len(self.sessionDateTimeSeries) > 0:
                y1_top = ax1.get_ylim()[1]
                for event_time, event_label in zip(self.sessionEventTimes, self.sessionEventLabels):
                    ax1.axvline(event_time, color='red', linewidth=2.8)
                    ax1.text(
                        event_time,
                        y1_top,
                        f"{event_label}\n{event_time.strftime('%H:%M:%S')}",
                        color='red',
                        fontsize=16,
                        ha='center',
                        va='bottom',
                        fontweight='bold'
                    )

            # 2) Whole session waveform
            ax2 = fig.add_subplot(3, 1, 2)
            ax2.plot(self.sessionWaveDateTime, self.sessionHeartWaveform, label='Heart Waveform')
            ax2.plot(self.sessionWaveDateTime, self.sessionBreathWaveform, label='Breath Waveform')
            ax2.set_title('Whole Session Waveform')
            ax2.set_xlabel('Time')
            ax2.set_ylabel('Amplitude')
            ax2.grid(True)
            ax2.legend()

            _apply_datetime_axis(ax2, self.sessionWaveDateTime)

            if len(self.sessionWaveDateTime) > 0:
                for event_time, event_label in zip(self.sessionEventTimes, self.sessionEventLabels):
                    ax2.axvline(event_time, color='red', linewidth=2.8)
                    ax2.text(
                        event_time,
                        -0.08,
                        f"{event_label}\n{event_time.strftime('%H:%M:%S')}",
                        transform=ax2.get_xaxis_transform(),
                        color='red',
                        fontsize=13,
                        ha='center',
                        va='top',
                        fontweight='bold',
                        clip_on=False
                    )

            # 3) Range / Position trend
            ax3 = fig.add_subplot(3, 1, 3)
            ax3.plot(self.sessionElapsed, self.sessionRangeBinSeries, label='Range Bin')
            ax3.plot(self.sessionElapsed, self.sessionXSeries, label='X')
            ax3.plot(self.sessionElapsed, self.sessionYSeries, label='Y')
            ax3.plot(self.sessionElapsed, self.sessionZSeries, label='Z')
            ax3.set_title('Range / Position Trend')
            ax3.set_xlabel('Elapsed Time (s)')
            ax3.set_ylabel('Value')
            ax3.grid(True)
            ax3.legend()

            if len(self.sessionElapsed) > 0:
                y3_top = ax3.get_ylim()[1]
                for event_time, event_label in zip(self.sessionEventTimes, self.sessionEventLabels):
                    event_elapsed = (event_time - self.sessionStartDateTime).total_seconds()
                    ax3.axvline(event_elapsed, color='red', linewidth=2.8)
                    ax3.text(
                        event_elapsed,
                        y3_top,
                        f"{event_label}\n{event_time.strftime('%H:%M:%S')}",
                        color='red',
                        fontsize=14,
                        ha='center',
                        va='bottom',
                        fontweight='bold'
                    )

            plt.tight_layout()
            plt.subplots_adjust(hspace=0.35, bottom=0.10)

            plt.savefig(save_path, format='svg', bbox_inches='tight')
            self.sessionSaved = True
            print(f"[INFO] Session graph saved: {save_path}")

        except Exception as e:
            print(f"[ERROR] saveSessionGraph failed: {e}")

        finally:
            plt.close(fig)



    def logHoldBreathEvent(self):
        timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")

        with open(self.vitalCsvPath, mode='a', newline='', encoding='utf-8-sig') as f:
            writer = csv.writer(f)
            writer.writerow([
                timestamp,
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",
                "",   # breath_deviation
                "",
                "",
                "",
                "",
                "숨참기"
            ])

        self._appendSessionEvent("숨참기")

    def _initVitalCsv(self):
        if not os.path.exists(self.vitalCsvPath):
            with open(self.vitalCsvPath, mode='w', newline='', encoding='utf-8-sig') as f:
                writer = csv.writer(f)
                writer.writerow([
                    "timestamp",
                    "patient_id",
                    "status",
                    "breath_rate",
                    "heart_rate",
                    "range_bin",
                    "x_value",
                    "y_value",
                    "z_value",
                    "breath_deviation",
                    "heart_amp",
                    "breath_amp",
                    "heart_waveform",
                    "breath_waveform",
                    "event"
                ])

    def _calc_wave_amplitude(self, wave):
        if wave is None or len(wave) == 0:
            return ""
        try:
            wave_list = [float(x) for x in wave]
            # peak-to-peak amplitude
            return round(max(wave_list) - min(wave_list), 4)
        except:
            return ""
        
    def _wave_to_string(self, wave):
        if wave is None or len(wave) == 0:
            return ""
        try:
            return "|".join([str(round(float(x), 4)) for x in wave])
        except:
            return ""

    def setupGUI(self, gridLayout, demoTabs, device):
        PeopleTracking.setupGUI(self, gridLayout, demoTabs, device)

        self.xWRLx432 = DEVICE_DEMO_DICT[device]["isxWRLx432"]

        self.initVitalsPlots()

        gridLayout.addWidget(self.vitalsPane, 0, 2, 8, 1)

    def initVitalsPlots(self):
        self.vitalsPane = QGroupBox('Vital Signs')
        vitalsPaneLayout = QGridLayout()
        self.vitals = []

        for i in range(MAX_VITALS_PATIENTS):
            patientDict = {}
            patientName = 'Patient' + str(i+1)

            # Initialize the pane and layout
            patientPane = QGroupBox(patientName)
            patientPaneLayout = QGridLayout()

            # Set up basic labels so we can edit their appearance
            statusLabel = QLabel('Patient Status:')
            breathLabel = QLabel('Breath Rate:')
            heartLabel = QLabel('Heart Rate:')
            rangeBinLabel = QLabel('Range Bin:')

            # Set up patient vitals plot
            patientDict['plot'] = pg.PlotWidget()
            patientDict['plot'].setBackground('w')
            patientDict['plot'].showGrid(x=True, y=True)
            patientDict['plot'].invertX(True)

            if (self.xWRLx432 == 1):
                patientDict['plot'].setXRange(0, NUM_VITALS_FRAMES_IN_PLOT_IWRL6432, padding=0.01)
                patientDict['plot'].setYRange(0, 120, padding=0.1)
                patientDict['plot'].getPlotItem().setLabel('left', 'Hear Rate and Breath Rate per minute')
                patientDict['plot'].getPlotItem().setLabel('bottom', 'Vital Signs Frame Number')
            else:
                patientDict['plot'].setXRange(0, NUM_VITALS_FRAMES_IN_PLOT, padding=0.01)
                patientDict['plot'].setYRange(-1, 1, padding=0.1)

            patientDict['plot'].setMouseEnabled(False, False)
            patientDict['heartGraph'] = pg.PlotCurveItem(pen=pg.mkPen(width=3, color='r'))
            patientDict['breathGraph'] = pg.PlotCurveItem(pen=pg.mkPen(width=3, color='b'))
            patientDict['plot'].addItem(patientDict['heartGraph'])
            patientDict['plot'].addItem(patientDict['breathGraph'])

            # Set up all other patient data fields
            patientDict['breathRate'] = QLabel('Undefined')
            patientDict['heartRate'] = QLabel('Undefined')
            patientDict['status'] = QLabel('Undefined')
            patientDict['rangeBin'] = QLabel('Undefined')
            patientDict['name'] = patientName

            # Format text to make it attractive
            labelFont = QFont('Arial', 16)
            labelFont.setBold(True)
            dataFont = QFont('Arial', 12)
            heartLabel.setFont(labelFont)
            breathLabel.setFont(labelFont)
            statusLabel.setFont(labelFont)
            rangeBinLabel.setFont(labelFont)
            patientDict['breathRate'].setStyleSheet('color: blue')
            patientDict['heartRate'].setStyleSheet('color: red')
            patientDict['status'].setFont(dataFont)
            patientDict['breathRate'].setFont(dataFont)
            patientDict['heartRate'].setFont(dataFont)
            patientDict['rangeBin'].setFont(dataFont)

            # Put the widgets into the layout
            patientPaneLayout.addWidget(patientDict['plot'], 2, 0, 1, 4)
            patientPaneLayout.addWidget(statusLabel, 0, 0, alignment=Qt.AlignHCenter)
            patientPaneLayout.addWidget(patientDict['status'], 1, 0, alignment=Qt.AlignHCenter)
            patientPaneLayout.addWidget(breathLabel, 0, 1, alignment=Qt.AlignHCenter)
            patientPaneLayout.addWidget(patientDict['breathRate'], 1, 1, alignment=Qt.AlignHCenter)
            patientPaneLayout.addWidget(heartLabel, 0, 2, alignment=Qt.AlignHCenter)
            patientPaneLayout.addWidget(patientDict['heartRate'], 1, 2, alignment=Qt.AlignHCenter)
            patientPaneLayout.addWidget(rangeBinLabel, 0, 3, alignment=Qt.AlignHCenter)
            patientPaneLayout.addWidget(patientDict['rangeBin'], 1, 3, alignment=Qt.AlignHCenter)

            patientPane.setLayout(patientPaneLayout)
            patientDict['pane'] = patientPane

            # Make patient vitals data accessable by other functions
            self.vitals.append(patientDict)

            if (i != 0):
                patientPane.setVisible(False)

            # Add this patient to the overall vitals pane
            vitalsPaneLayout.addWidget(patientPane, i, 0)

        self.vitalsPane.setLayout(vitalsPaneLayout)

    def updateGraph(self, outputDict):
        self.vitalsDict = None
        self.numTracks = None
        PeopleTracking.updateGraph(self, outputDict)

        if not self.latestTargetPresent:
            self.latestBreathStatus = "na"

        # Vital Signs Info
        if ('vitals' in outputDict):
            self.vitalsDict = outputDict['vitals']

        # Number of Tracks
        if ('numDetectedTracks' in outputDict):
            self.numTracks = outputDict['numDetectedTracks']

        # Vital Signs info
        if (self.vitalsDict is not None and self.numTracks is not None):
            # Update info for each patient
            patientId = self.vitalsDict['id']

            # Check that patient id is valid
            if (patientId < self.maxTracks):
                self.vitalsPatientData[patientId]['rangeBin'] = self.vitalsDict['rangeBin']
                self.vitalsPatientData[patientId]['breathDeviation'] = self.vitalsDict['breathDeviation']
                self.vitalsPatientData[patientId]['breathRate'] = self.vitalsDict['breathRate']

                # Take the median of the last n heartrates to prevent it from being sporadic
                self.vitalsPatientData[patientId]['heartRate'].append(self.vitalsDict['heartRate'])
                while (len(self.vitalsPatientData[patientId]['heartRate']) > NUM_HEART_RATES_FOR_MEDIAN):
                    self.vitalsPatientData[patientId]['heartRate'].pop(0)

                heartRateList = self.vitalsPatientData[patientId]['heartRate'].copy()
                medianHeartRate = median(heartRateList)

                # Check if the patient is holding their breath, and if there is a patient detected at all
                if (float(self.vitalsDict['breathDeviation']) == 0 or self.numTracks == 0):
                    patientStatus = 'No Patient Detected'
                    breathRateText = "N/A"
                    heartRateText = "N/A"

                    # Workaround to ensure waveform is flat when no track is present
                    for i in range(NUM_FRAMES_PER_VITALS_PACKET):
                        self.vitalsDict['heartWaveform'][i] = 0
                        self.vitalsDict['breathWaveform'][i] = 0
                else:
                    if (medianHeartRate == 0):
                        heartRateText = "Updating"
                    else:
                        if (self.xWRLx432 == 1):
                            heartRateText = str(round(self.vitalsDict['heartWaveform'][0], 1))
                        else:
                            heartRateText = str(round(medianHeartRate, 1))

                    # Patient breathing normally
                    if (float(self.vitalsDict['breathDeviation']) >= 0.02):
                        patientStatus = 'Presence'
                        if (self.vitalsPatientData[patientId]['breathRate'] == 0):
                            breathRateText = "Updating"
                        else:
                            # Round the floats to 1 decimal place and format them for display
                            breathRateText = str(round(self.vitalsPatientData[patientId]['breathRate'], 1))
                    # Patient holding breath
                    else:
                        patientStatus = 'Holding Breath'
                        breathRateText = "N/A"

                    # ===== FastAPI 전송용 호흡 상태 변환 =====
                # React/FastAPI에서는 normal / abnormal / na 세 가지로 사용
                if patientStatus == 'Presence':
                    if breathRateText == "N/A":
                        self.latestBreathStatus = "abnormal"
                    elif breathRateText == "Updating":
                        # 아직 업데이트 중이면 비정상으로 보지 않고 임시로 normal 처리
                        # 원하면 "abnormal"로 바꿔도 됨
                        self.latestBreathStatus = "normal"
                    else:
                        self.latestBreathStatus = "normal"

                elif patientStatus == 'Holding Breath':
                    self.latestBreathStatus = "abnormal"

                else:
                    # No Patient Detected
                    self.latestBreathStatus = "na"
                # ======================================

                if (self.xWRLx432 == 1):
                    self.vitalsPatientData[patientId]['heartWaveform'].extend(self.vitalsDict['heartWaveform'])
                    while (len(self.vitalsPatientData[patientId]['heartWaveform']) > NUM_VITALS_FRAMES_IN_PLOT_IWRL6432):
                        self.vitalsPatientData[patientId]['heartWaveform'].pop(0)

                    # Add breathing rate waveform data for this packet to the graph
                    self.vitalsPatientData[patientId]['breathWaveform'].extend(self.vitalsDict['breathWaveform'])
                    while (len(self.vitalsPatientData[patientId]['breathWaveform']) > NUM_VITALS_FRAMES_IN_PLOT_IWRL6432):
                        self.vitalsPatientData[patientId]['breathWaveform'].pop(0)
                else:
                    # Add heart rate waveform data for this packet to the graph
                    self.vitalsPatientData[patientId]['heartWaveform'].extend(self.vitalsDict['heartWaveform'])
                    while (len(self.vitalsPatientData[patientId]['heartWaveform']) > NUM_VITALS_FRAMES_IN_PLOT):
                        self.vitalsPatientData[patientId]['heartWaveform'].pop(0)

                    # Add breathing rate waveform data for this packet to the graph
                    self.vitalsPatientData[patientId]['breathWaveform'].extend(self.vitalsDict['breathWaveform'])
                    while (len(self.vitalsPatientData[patientId]['breathWaveform']) > NUM_VITALS_FRAMES_IN_PLOT):
                        self.vitalsPatientData[patientId]['breathWaveform'].pop(0)

                # Copy waveforms so that we can reverse their orientation
                heartWaveform = self.vitalsPatientData[patientId]['heartWaveform'].copy()
                heartWaveform.reverse()

                # Copy waveforms so that we can reverse their orientation
                breathWaveform = self.vitalsPatientData[patientId]['breathWaveform'].copy()
                breathWaveform.reverse()

                # Update relevant info in GUI
                self.vitals[patientId]['heartGraph'].setData(heartWaveform)
                self.vitals[patientId]['breathGraph'].setData(breathWaveform)
                self.vitals[patientId]['heartRate'].setText(heartRateText)
                self.vitals[patientId]['breathRate'].setText(breathRateText)
                self.vitals[patientId]['status'].setText(patientStatus)
                self.vitals[patientId]['rangeBin'].setText(str(self.vitalsPatientData[patientId]['rangeBin']))

                xValue = "N/A"
                yValue = "N/A"
                zValue = "N/A"

                if 'trackData' in outputDict:
                    for track in outputDict['trackData']:
                        if int(track[0]) == int(patientId):
                            xValue = round(float(track[1]), 3)
                            yValue = round(float(track[2]), 3)
                            zValue = round(float(track[3]), 3)
                            break

                heartAmp = ""
                breathAmp = ""
                heartWaveformStr = ""
                breathWaveformStr = ""
                breathDeviation = ""

                if self.vitalsDict is not None:
                    breathDeviation = self.vitalsDict.get('breathDeviation', "")
                    heartAmp = self._calc_wave_amplitude(self.vitalsDict.get('heartWaveform', []))
                    breathAmp = self._calc_wave_amplitude(self.vitalsDict.get('breathWaveform', []))

                    heartWaveformStr = self._wave_to_string(self.vitalsDict.get('heartWaveform', []))
                    breathWaveformStr = self._wave_to_string(self.vitalsDict.get('breathWaveform', []))

                    

                self._logVitalToCsv(
                patientId=patientId,
                patientStatus=patientStatus,
                breathRateText=breathRateText,
                heartRateText=heartRateText,
                rangeBin=self.vitalsPatientData[patientId]['rangeBin'],
                xValue=xValue,
                yValue=yValue,
                zValue=zValue,
                breathDeviation=breathDeviation,
                heartAmp=heartAmp,
                breathAmp=breathAmp,
                heartWaveformStr=heartWaveformStr,
                breathWaveformStr=breathWaveformStr
)

                self._appendSessionData(
                    patientId=patientId,
                    patientStatus=patientStatus,
                    breathRateText=breathRateText,
                    heartRateText=heartRateText,
                    xValue=xValue,
                    yValue=yValue,
                    zValue=zValue
                )

        # 실제 포인트/클러스터가 없으면 서버 전송값은 무조건 사람 없음
        if not self.latestTargetPresent:
            self.latestFallDetected = False
            self.latestBreathStatus = "na"

        # ===== FastAPI 서버로 3개 상태값 전송 =====
        self._maybe_send_stall_status(
            stall_id=self.apiStallId,
            target_present=self.latestTargetPresent,
            fall_detected=self.latestFallDetected,
            breath_status=self.latestBreathStatus
        )
        # ======================================

    def parseTrackingCfg(self, args):
        PeopleTracking.parseTrackingCfg(self, args)
        if (self.maxTracks == 1):
            self.vitals[1]['pane'].setVisible(False)

        for i in range(min(self.maxTracks, MAX_VITALS_PATIENTS)):
            # Initialize Vitals output dictionaries for each potential patient
            patientDict = {}
            patientDict['id'] = i
            patientDict['rangeBin'] = 0
            patientDict['breathDeviation'] = 0
            patientDict['heartRate'] = []
            patientDict['breathRate'] = 0
            patientDict['heartWaveform'] = []
            patientDict['breathWaveform'] = []
            self.vitalsPatientData.append(patientDict)

            # Make each patient's pane visible
            self.vitals[i]['pane'].setVisible(True)