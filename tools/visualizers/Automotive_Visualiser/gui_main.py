# ----- Imports -------------------------------------------------------

# Standard Imports
import os
import serial.tools.list_ports
#from tkinter import filedialog #not required now
# PyQt5 Imports
from PyQt5.QtWidgets import (QTableWidgetItem, QFormLayout, QHBoxLayout, QVBoxLayout, QScrollArea, QSplitter)
from PyQt5.QtGui import QPixmap, QImage
import cv2
from collections import OrderedDict
from gl_classes import GLTextItem
# Local File Imports
from gui_threads import *
from gui_parser import uartParser
from enet import *
from graphUtilities import *
from cachedData import *
from interfaces.canfd import *



# ----- Defines -------------------------------------------------------
compileGui = 1
MAX_FRAME_RATE = 35 #maximum frame rate allowed, you can change it if you wish to.
# Initial state of object view. state 0 for not displaying object. state 1 for displaying object
stat_state = 0
mov_state = 0
track_state = 0

maxNumObj = 0
maxNumTrk = 0
# CachedData holds the data from the last configuration run for faster prototyping and testing
cachedData = cachedDataType()
# Only when compiling
# if (compileGui):
#   from fbs_runtime.application_context.PyQt5 import ApplicationContext

cfg_parse = ""
deviceName = cachedData.getCachedDeviceName()
detObj_RansacFilter = None
num_frames = 0


class Window(QDialog):
    def __init__(self, parent=None, size=[]):
        super(Window, self).__init__(parent)
        # set window toolbar options, and title
        self.setWindowFlags(
            Qt.Window |
            Qt.CustomizeWindowHint |
            Qt.WindowTitleHint |
            Qt.WindowMinimizeButtonHint |
            Qt.WindowMaximizeButtonHint |
            Qt.WindowCloseButtonHint
        )
        self.setWindowTitle("TI mmWave ADAS Visualizer")

        if (0):  # set to 1 to save terminal output to logFile, set 0 to show terminal output
            ts = time.localtime()
            terminalFileName = str(
                'logData/logfile_' + str(ts[2]) + str(ts[1]) + str(ts[0]) + '_' + str(ts[3]) + str(ts[4]) + '.txt')
            sys.stdout = open(terminalFileName, 'w')

        print('Python is ', struct.calcsize("P") * 8, ' bit')
        print('Python version: ', sys.version_info)

        # TODO bypass serial read function to also log to a file

        self.frameTime = 50.0
        self.graphFin = 1
        self.hGraphFin = 1
        self.threeD = 1
        self.lastFramePoints = np.zeros((5, 1))
        self.plotTargets = 1
        self.frameNum = 0
        self.profile = {'startFreq': 60.25, 'numLoops': 64, 'numTx': 3, 'sensorHeight': 3, 'maxRange': 10, 'az_tilt': 0,
                        'elev_tilt': 0, 'enabled': 0}
        self.chirpComnCfg = {'DigOutputSampRate': 23, 'DigOutputBitsSel': 0, 'DfeFirSel': 0, 'NumOfAdcSamples': 128,
                             'ChirpTxMimoPatSel': 4, 'ChirpRampEndTime': 36.1, 'ChirpRxHpfSel': 1}
        self.chirpTimingCfg = {'ChirpIdleTime': 8, 'ChirpAdcSkipSamples': 24, 'ChirpTxStartTime': 0,
                               'ChirpRfFreqSlope': 47.95, 'ChirpRfFreqStart': 60}
        self.guiMonitor = {'pointCloud': 1, 'rangeProfile': 0, 'NoiseProfile': 0, 'rangeAzimuthHeatMap': 0,
                           'rangeDopplerHeatMap': 0, 'statsInfo': 0}
        self.rangeRes = 0
        self.rangeAxisVals = np.zeros(int(self.chirpComnCfg['NumOfAdcSamples'] / 2))
        self.sensorHeight = 1.5
        self.numFrameAvg = 10
        self.configSent = 0
        self.PlaybackSent = 0
        self.Playbackstate = 0
        self.previousFirstZ = -1
        self.yzFlip = 0
        self.file = 0
        self.frame_rate = 20  #default frame_rate
        self.frame_counter = 0
        self.numObjects = 0
        self.replay_thread = None
        self.uart_thread = None
        self.isWebcamPopulated = False #initialise webcam later
        self.isWebcamEnabled = False
        self.connectCheck = False
        self.PlottingStarted = False
        self.isRecordingOn = False
        self.automaticRecording = True

        # timer to reset fall detected message

        self.fallTimer = QTimer()
        self.fallTimer.setSingleShot(True)
        self.fallTimer.timeout.connect(self.resetFallText)
        self.fallResetTimerOn = 0
        self.fallThresh = -0.22

        self.trackColorMap = None
        self.prevConfig = DEMO_NAME_OOB_2944
        self.pointBounds = {'enabled': False, 'minX': 0, 'maxX': 0, 'minY': 0, 'maxY': 0, 'minZ': 0, 'maxZ': 0}

        # color gradients
        self.Gradients = OrderedDict([
            ('bw', {'ticks': [(0.0, (0, 0, 0, 255)), (1, (255, 255, 255, 255))], 'mode': 'rgb'}),
            ('hot', {'ticks': [(0.3333, (185, 0, 0, 255)), (0.6666, (255, 220, 0, 255)), (1, (255, 255, 255, 255)),
                               (0, (0, 0, 0, 255))], 'mode': 'rgb'}),
            ('jet', {'ticks': [(1, (166, 0, 0, 255)), (0.32247191011235954, (0, 255, 255, 255)),
                               (0.11348314606741573, (0, 68, 255, 255)), (0.6797752808988764, (255, 255, 0, 255)),
                               (0.902247191011236, (255, 0, 0, 255)), (0.0, (0, 0, 166, 255)),
                               (0.5022471910112359, (0, 255, 0, 255))], 'mode': 'rgb'}),
            ('summer', {'ticks': [(1, (255, 255, 0, 255)), (0.0, (0, 170, 127, 255))], 'mode': 'rgb'}),
            ('space', {'ticks': [(0.562, (75, 215, 227, 255)), (0.087, (255, 170, 0, 254)), (0.332, (0, 255, 0, 255)),
                                 (0.77, (85, 0, 255, 255)), (0.0, (255, 0, 0, 255)), (1.0, (255, 0, 127, 255))],
                       'mode': 'rgb'}),
            ('winter', {'ticks': [(1, (0, 255, 127, 255)), (0.0, (0, 0, 255, 255))], 'mode': 'rgb'}),
            ('spectrum2', {'ticks': [(1.0, (255, 0, 0, 255)), (0.0, (255, 0, 255, 255))], 'mode': 'hsv'}),
            ('heatmap', {'ticks': [(1, (255, 0, 0, 255)), (0, (131, 238, 255, 255))], 'mode': 'hsv'})
        ])

        cmap = 'heatmap'
        if (cmap in self.Gradients):
            self.gradientMode = self.Gradients[cmap]
        self.zRange = [-3, 3]
        self.plotHeights = 1
        # Gui size
        if (size):
            left = 50
            top = 50
            width = math.ceil(size.width() * 0.9)
            height = math.ceil(size.height() * 0.9)
            self.setGeometry(left, top, width, height)
        # Persistent point cloud
        self.previousClouds = []

        # Set up graph pyqtgraph
        # 3D plot parameters along with EVM bounding box in plot
        self.init3dGraph()
        self.initColorGradient()
        # Range plot parameters
        self.init1dGraph()
        self.initsubplot()
        # Add connect options
        # Connection to COM port pane on left
        self.initConnectionPane()
        # Statistics - below COM port pane
        self.initStatsPane()
        # Configuration pane - below statistics
        self.initConfigPane()
        # Plot controls below configuration
        self.initPlotControlPane()
        # Sensor position pane - sensor origin can be set here
        self.initSensorPositionPane()
        # boundary box
        self.initBoundaryBoxPane()
        # Object view pane to select objects to view
        self.ObjectViewPane()
        # Initialise legends pane
        self.FlashDevice()
        self.LegendPane()
        self.Filectrl()
        self.checkBoxForm()
        self.ExitAppPane()

        # Set the layout
        # Create tab for different graphing options
        self.graphTabs = QTabWidget()
        self.graphTabs.addTab(self.pcplot, '3D Plot')
        self.graphTabs.addTab(self.XYplot, 'XY 2D Plot')
        self.graphTabs.addTab(self.subplot, 'Other 2D plots')

        self.graphTabs.currentChanged.connect(self.whoVisible)

        # creating a splitter

        splitter = QSplitter(Qt.Vertical)

        splitter.addWidget(self.scroll_area_combox)
        # splitter.addWidget(self.statBox)
        splitter.addWidget(self.configBox)
        # splitter.addWidget(self.plotControlBox)
        # splitter.addWidget(self.spBox)
        # splitter.addWidget(self.scroll_area_boxTab)
        # splitter.addWidget(self.fileControlBox)  #3, 2, 2, 1
        # splitter.addWidget(self.legendBox) # , 2, 2, 1, 1

        total_height = size.height()
        splitter.setSizes([int(total_height*0.35), #combox
                           int(total_height*0.05),   #configbox
                        #    int(total_height*0.35),    #fileControl (replay)
                           ])

        self.controlTabs = QTabWidget()

        self.controlTabs.addTab(self.scroll_area_boxTab, "Point Bounds")
        self.controlTabs.addTab(self.plotControlBox, "Plot Controls")
        self.controlTabs.addTab(self.spBox, "Sensor Position")

        # Create a new QTabWidget for the main layout
        self.mainTabs = QTabWidget()

        # for the splitter and it is first tab
        splitter_tab = QWidget()
        splitter_layout = QVBoxLayout(splitter_tab)
        splitter_layout.addWidget(splitter)
        self.mainTabs.addTab(splitter_tab, "Live")

        replay_tab = QWidget()
        replay_layout= QVBoxLayout(replay_tab)
        replay_layout.addWidget(self.fileControlBox)
        self.mainTabs.addTab(replay_tab, "Replay")


        # for FlashDeviceBox, ViewControlBox, Control Tabs, CheckboxList, and ExitAppBox
        controls_tab = QWidget()
        controls_layout = QVBoxLayout(controls_tab)
        controls_layout.addWidget(self.flashDeviceBox)
        controls_layout.addWidget(self.viewControlBox)
        controls_layout.addWidget(self.controlTabs)
        controls_layout.addWidget(self.checkboxlist)
        controls_layout.addWidget(self.exitAppBox)
        self.mainTabs.addTab(controls_tab, "Controls")

        

        # Replace the splitter in the grid layout with mainTabs
        gridlay = QGridLayout()
        gridlay.addWidget(self.statBox, 0, 0, 1, 1)
        gridlay.addWidget(self.mainTabs, 1, 0, 5, 1)
        gridlay.addWidget(self.graphTabs, 0, 1, 7, 1)
        gridlay.addWidget(self.colorGradient, 0, 2, 6, 1)
        gridlay.addWidget(self.legendBox, 6, 0, 1, 1)

        gridlay.setColumnStretch(0, 2)
        gridlay.setColumnStretch(1, 3)


        # Set the layout
        self.setLayout(gridlay)

        # Set up parser
        self.parser = uartParser(type=self.configType.currentText())

        # Check cached data for previously used demo and device to set as default options
        if (deviceName != ""):
            try:
                self.deviceType.setCurrentIndex(DEVICE_LIST.index(deviceName))
                if (deviceName == "AWR2944"):
                    self.parserType = "DoubleCOMPort"
            except:
                print("Device not found. Using default option")
                self.deviceType.setCurrentIndex(0)
        demoName = cachedData.getCachedDemoName()
        if (demoName != ""):
            try:
                if (self.deviceType.currentText() in DEVICE_LIST[0]):
                    self.configType.setCurrentIndex(AWR2944_DEMO_TYPES.index(demoName))
            except:
                print("Demo not found. Using default option")
                self.configType.setCurrentIndex(0)

    def initConnectionPane(self):
        # Create Tab Widget
        self.tabWidget = QTabWidget()

        # First Tab - COM Ports connection
        self.comPortTab = QWidget()
        self.initComPortTab()  # Separate function for COM layout
        comTabLayout = QVBoxLayout()
        comTabLayout.addWidget(self.comBox)
        self.comPortTab.setLayout(comTabLayout)
        self.tabWidget.addTab(self.comPortTab, "COM Ports")

        # # Second Tab - Webcam feed
        self.webcamTab = QWidget()
        self.initWebcamPane()
        webcamLayout = QVBoxLayout()
        webcamLayout.addWidget(self.webcamContainer)
        self.webcamTab.setLayout(webcamLayout)
        self.tabWidget.addTab(self.webcamTab, "Webcam Feed")

        container_widget_combox = QWidget()
        layout_combox = QVBoxLayout(container_widget_combox)

        layout_combox.addWidget(self.tabWidget)

        layout_combox.setContentsMargins(0,0,0,0)

        self.scroll_area_combox = QScrollArea()

        self.scroll_area_combox.setWidgetResizable(True)
        self.scroll_area_combox.setWidget(container_widget_combox)


    def initComPortTab(self):
        # Initialize UI elements for COM Ports
        self.cliCom = QLineEdit('')
        self.cliComBaudrate = QLineEdit('115200')
        self.dataCom = QLineEdit('')
        self.dataComBaudrate = QLineEdit('3125000')
        self.configType = QComboBox()
        self.deviceType = QComboBox()
        # self.osType = QComboBox()
        self.interfaceType = QComboBox()

        self.connectStatus = QLabel('Not Connected')
        self.connectButton = QPushButton('Connect')
        self.connectButton.clicked.connect(self.connectCom)

        self.sensorStopButton = QPushButton('Sensor Stop')
        self.sensorStopButton.clicked.connect(self.stopSensor)

        self.sensorStartButton = QPushButton('Sensor Start')
        self.sensorStartButton.clicked.connect(self.startSensor)


        self.deviceType.addItems(DEVICE_LIST)
        self.deviceType.currentIndexChanged.connect(self.onChangeDeviceType)
        self.configType.addItems(AWR2944_DEMO_TYPES)
        self.configType.currentIndexChanged.connect(self.onChangeConfigType)
        self.interfaceType.addItems(AWR2944_INTERFACE_LIST)
        self.interfaceType.currentIndexChanged.connect(self.onChangeInterfaceType)

        # Create layout for COM Ports and apply it to comBox
        self.comLayout = QGridLayout()
        self.comLayout.addWidget(QLabel('Device:'), 0, 0)
        self.comLayout.addWidget(self.deviceType, 0, 1)
        # self.comLayout.addWidget(QLabel('Operating System:'), 1, 0)
        # self.comLayout.addWidget(self.osType, 1, 1)
        self.comLayout.addWidget(QLabel('CLI COM:'), 2, 0)
        self.comLayout.addWidget(self.cliCom, 2, 1)
        self.comLayout.addWidget(self.cliComBaudrate, 2, 2)
        self.comLayout.addWidget(QLabel('DATA COM:'), 3, 0)
        self.comLayout.addWidget(self.dataCom, 3, 1)
        self.comLayout.addWidget(self.dataComBaudrate, 3, 2)
        self.comLayout.addWidget(QLabel('Demo:'), 4, 0)
        self.comLayout.addWidget(self.configType, 4, 1)
        self.comLayout.addWidget(QLabel('Interface:'), 5, 0)
        self.comLayout.addWidget(self.interfaceType, 5, 1)
        self.comLayout.addWidget(self.connectButton, 6, 0)
        self.comLayout.addWidget(self.connectStatus, 6, 1)
        self.comLayout.addWidget(self.sensorStopButton, 7, 0)
        self.comLayout.addWidget(self.sensorStartButton, 7, 1)

        self.comBox = QGroupBox('Connect to COM Ports')
        self.comBox.setLayout(self.comLayout)

        self.configType.setCurrentIndex(0)  # initialize this to a stable value

        # Find all Com Ports
        serialPorts = list(serial.tools.list_ports.comports())

        # Find default CLI Port and Data Port
        for port in serialPorts:
            if (CLI_XDS_SERIAL_PORT_NAME in port.description or CLI_SIL_SERIAL_PORT_NAME in port.description):
                print(f'\tCLI COM Port found: {port.device}')
                comText = port.device
                comText = comText.replace("COM", "")
                self.cliCom.setText(comText)

            elif (DATA_XDS_SERIAL_PORT_NAME in port.description or DATA_SIL_SERIAL_PORT_NAME in port.description):
                print(f'\tData COM Port found: {port.device}')
                comText = port.device
                comText = comText.replace("COM", "")
                self.dataCom.setText(comText)


    def initWebcamPane(self):
        # Camera selection dropdown
        self.cameraSelect = QComboBox()
        
        # Webcam display label
        self.webcamLabel = QLabel("Video will show up here")
        self.webcamLabel.setAlignment(Qt.AlignCenter)
        # self.populateCameraList()
        self.cameraSelect.currentIndexChanged.connect(self.changeCamera)

        # Enable/Disable button
        self.toggleButton = QPushButton("Search for cameras")
        self.toggleButton.clicked.connect(self.toggleWebcam)

        # Frame rate input
        frameRateLabel = QLabel("Frame Rate")
        self.frameRateInput = QLineEdit(str(self.frame_rate))  # Showing current frame rate
        self.frameRateInput.setPlaceholderText("max frame rate 35")
        self.frameRateInput.setFixedWidth(50)
        self.frameRateInput.editingFinished.connect(self.updateFrameRate)

        self.automaticRecordingButton = QPushButton('Automatic Recording Enabled' + chr(int('0x2714', base=16)))
        self.automaticRecordingButton.clicked.connect(self.switchautomaticRecording)

        #making horiontal layout
        frameRateLayout = QHBoxLayout()
        frameRateLayout.setSpacing(5)
        frameRateLayout.addWidget(frameRateLabel)
        frameRateLayout.addWidget(self.frameRateInput)
        frameRateLayout.addWidget(self.automaticRecordingButton)
        frameRateLayout.addStretch(1)

        # Container for webcam feed, camera select, toggle button, and frame rate input
        self.webcamContainer = QWidget()
        containerLayout = QVBoxLayout(self.webcamContainer)
        containerLayout.addWidget(self.cameraSelect)
        containerLayout.addLayout(frameRateLayout) #adding the framerate layout here
        containerLayout.addWidget(self.toggleButton)
        containerLayout.addWidget(self.webcamLabel)


        # Initialize video capture as None, and the timer for updating frames
        self.capture = None
        self.timer = QTimer()
        self.timer.timeout.connect(self.updateWebcam)

    def updateFrameRate(self):
        try:
            # Parse input and validate frame rate
            entered_rate = int(self.frameRateInput.text())
            if entered_rate > MAX_FRAME_RATE:
                QMessageBox.warning(self, "Frame Rate Limit", f"Frame rate cannot exceed {MAX_FRAME_RATE}. Setting to max frame rate.")
                self.frame_rate = MAX_FRAME_RATE
                self.frameRateInput.setText(str(MAX_FRAME_RATE))
            else:
                self.frame_rate = entered_rate
        except ValueError:
            QMessageBox.warning(self, "Invalid Input", "Please enter a valid integer for frame rate.")
            self.frameRateInput.setText(str(self.frame_rate))  # Reset to previous frame rate if input is invalid
        finally:
            self.timer.stop()
        self.timer.start((int)(1000/self.frame_rate))

    def populateCameraList(self):
        self.cameraSearchThread = CameraSearchThread()
        self.cameraSearchThread.camerasFound.connect(self.onCamerasFound)
        self.cameraSearchThread.start()

    def onCamerasFound(self, cameras):
        self.cameraList = cameras
        self.cameraSelect.clear()  # Clear existing items in the dropdown
        if cameras:
            for camera_index in cameras:
                self.cameraSelect.addItem(f"Camera {camera_index}")
            self.toggleButton.setText("Enable webcam")
            self.webcamLabel.setText(f"Available camera(s): {self.cameraSelect.count()}")
            self.isWebcamPopulated = True
        else:
            self.toggleButton.setText("Unable to find, search again")
            self.webcamLabel.setText("No cameras found.")
            self.cameraSelect.addItem("No cameras available")
            self.isWebcamPopulated = False
        if self.cameraSearchThread is not None:
            del self.cameraSearchThread #kill the thread now that the work is done

#soham original webcam
    # def populateCameraList(self):
    #     # Clear existing items in the camera dropdown
    #     self.cameraSelect.clear()
    #     self.numCameras = 3 #please change this to change the number of cameras the visualizer searches for
    #     for index in range(self.numCameras):  # It searches for "self.numCameras" number of cameras during intialisation.
    #         capture = cv2.VideoCapture(index)
            
    #         if capture is not None and capture.isOpened():
    #             # Add the camera index to the dropdown if it's available
    #             self.cameraSelect.addItem(f"Camera {index}")
    #             capture.release()
                
    #     # Set label if no cameras are found
    #     if self.cameraSelect.count() == 0:
    #         self.webcamLabel.setText("No cameras detected.")
    #     else:
    #         self.webcamLabel.setText(f"{self.cameraSelect.count()} camera(s) available.")


    def changeCamera(self):
        camera_index = self.cameraSelect.currentIndex()
        if self.capture and self.capture.isOpened():
            self.capture.release()
        self.capture = cv2.VideoCapture(camera_index)
        if not self.capture.isOpened():
            self.webcamLabel.setText("Failed to open camera.")
        else:
            self.webcamLabel.setText(f"Camera {camera_index} enabled")

    def switchautomaticRecording(self):
        if self.automaticRecording:
            self.automaticRecording = False
            self.automaticRecordingButton.setText("Automatic Recording Disabed" + chr(int('0x274C', base=16)))
        else:
            self.automaticRecording = True
            self.automaticRecordingButton.setText('Automatic Recording Enabled' + chr(int('0x2714', base=16)))
        self.checkRecordingStatus()

    def updateWebcam(self):
        if self.capture and self.capture.isOpened():
            ret, frame = self.capture.read()
            if ret:
                frame_rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                desired_width, desired_height = 640, 480 #480p resolution #change values here to change resolution

                height, width, channel = frame_rgb.shape
                aspect_ratio = width / height
                if width > height:
                    new_width = desired_width
                    new_height = int(desired_width / aspect_ratio)
                else:
                    new_height = desired_height
                    new_width = int(desired_height * aspect_ratio)

                resized_frame = cv2.resize(frame_rgb, (new_width, new_height))
                bytes_per_line = 3 * new_width
                qImg = QImage(resized_frame.data, new_width, new_height, bytes_per_line, QImage.Format_RGB888)
                self.webcamLabel.setPixmap(QPixmap.fromImage(qImg))

                #check if isRecordingOn = True, as long as it is on, keep recording, once, it is false, stop recording
                if self.isRecordingOn:
                    if not hasattr(self, 'video_writer') or self.video_writer is None:
                        # Initialize the video writer and file
                        print("recording started")
                        if (os.path.exists('Stored Data/') == False):
                        # Note that this will create the folder in the caller's path, not necessarily in the Industrial Viz Folder                        
                            os.mkdir('Stored Data/')
                        from datetime import datetime
                        filepath = datetime.now().strftime("%m_%d_%Y_%H_%M_%S")
                        videoName = 'Stored Data/' + '/Camera_' + filepath + '.mp4'
                        fourcc = cv2.VideoWriter_fourcc(*'mp4v')  # Codec for MP4
                        self.video_writer = cv2.VideoWriter(videoName, fourcc, self.frame_rate, (new_width, new_height)) #video is also recorded in specified framerate

                    # Write the resized frame to the video file
                    frame_bgr = cv2.cvtColor(resized_frame, cv2.COLOR_RGB2BGR)
                    self.video_writer.write(frame_bgr)

                else:
                    self.stopRecording()
                    # # Release the video writer if recording stops
                    # if hasattr(self, 'video_writer') and self.video_writer is not None:
                    #     print("recording stopped")
                    #     self.video_writer.release()
                    #     self.video_writer = None

            else:
                self.webcamLabel.setText("Failed to read frame.")
        else:
            self.webcamLabel.setText("Webcam Disabled")

    def stopRecording(self):
        # Release the video writer if recording stops
        if hasattr(self, 'video_writer') and self.video_writer is not None:
            print("recording stopped")
            self.video_writer.release()
            self.video_writer = None


#if automatic recording is enabled, only then will it start recording automatically when live data is coming and webcam is on
#if automatic recording is disabled, then it will not record even when live data is coming and webcam is on
#by default, automatic recording is on
    def checkRecordingStatus(self):
        if self.isWebcamEnabled ==True and self.PlottingStarted == True and self.uart_thread is not None and self.automaticRecording:
            if self.isRecordingOn == False: #start recording
                #recording start function
                self.isRecordingOn = True
                # print("recording on")
        elif self.isRecordingOn: #it was recording and now, one of the 4 conditions have failed, so stop recording
            #recording stop function
            self.isRecordingOn = False
            # print("recording off")

        

    def toggleWebcam(self):
        if self.isWebcamPopulated:
            if self.isWebcamEnabled:
                # Disable webcam
                print("webcam switched off")
                self.capture.release()
                self.timer.stop()
                self.webcamLabel.setText("Webcam Disabled")
                self.toggleButton.setText("Enable Webcam")
                self.isWebcamEnabled = False
                self.checkRecordingStatus()
                self.stopRecording() #the recording has stopped anyway because the webcam has been disabled already, but the video writer has not been disabled when we disable webcam as it did not enter the part of code required to release the writer. Hence manually entering it.
            else:
                # Enable webcam
                print("webcam switched on")
                camera_index = self.cameraSelect.currentIndex()
                self.capture = cv2.VideoCapture(camera_index)
                if self.capture.isOpened():
                    self.timer.start((int)(1000/self.frame_rate)) #change self.frame_rate to change the frame_rate
                    self.toggleButton.setText("Disable Webcam")
                    self.webcamLabel.setText(f"Webcam {camera_index} Enabled")
                    self.isWebcamEnabled = True
                    self.checkRecordingStatus()
                    
                else:
                    self.webcamLabel.setText("Failed to open camera.")
        else: #webcam not populated
            print("search for webcam")
            self.toggleButton.setText("Search in Progress, please don't press anything now..")
            self.webcamLabel.setText("Searching for cameras, please wait..")
            self.populateCameraList()


    def closeEvent(self, event):
        # Ensure camera and timer are released when the window is closed
        if self.capture:
            self.capture.release()
        self.timer.stop()
        super(Window, self).closeEvent(event)

    def ObjectViewPane(self):
        self.viewControlBox = QGroupBox('View Controls')
        self.viewControlLayout = QFormLayout()
        self.obj_stat = QCheckBox('Stationary')
        self.viewControlLayout.addRow(self.obj_stat)
        self.obj_mov = QCheckBox('Moving')
        self.viewControlLayout.addRow(self.obj_mov)
        self.obj_track = QCheckBox('Tracked')
        self.viewControlLayout.addRow(self.obj_track)
        self.obj_stat.setChecked(True)
        self.obj_mov.setChecked(True)
        self.obj_track.setChecked(True)
        self.viewControlBox.setLayout(self.viewControlLayout)

    def LegendPane(self):
        self.legendBox = QGroupBox('Legend')
        
        # Create the icons in a single horizontal layout
        self.legendLayout = QHBoxLayout()  # Use horizontal layout instead of vertical

        self.legendStationary = QLabel('Stationary ' + chr(int('0x2795', base=16)))  # Unicode for plus
        self.legendMoving = QLabel('Moving ' + chr(int('0x1f535', base=16)))  # Unicode for blue circle
        self.legendTracked = QLabel('Tracked ' + chr(int('0x274c', base=16)))  # Unicode for x cross
        
        # Add all labels horizontally
        self.legendLayout.addWidget(self.legendStationary)
        self.legendLayout.addWidget(self.legendMoving)
        self.legendLayout.addWidget(self.legendTracked)

        self.legendBox.setLayout(self.legendLayout)

        # Optionally I am setting a fixed height to reduce its size
        self.legendBox.setFixedHeight(70)  

    def checkBoxForm(self):
        self.checkboxlist = QGroupBox('Capture Options')
        self.checkboxlistLayout = QFormLayout()
        self.captureFramedata = QCheckBox('Capture Frame Data')
        self.captureNote = QLabel('(Check/Uncheck box before connecting COM Port)')
        self.checkboxlistLayout.addRow(self.captureFramedata)
        self.captureFramedata.setChecked(True)
        self.checkboxlistLayout.addWidget(self.captureNote)
        self.captureParseddata = QCheckBox('Capture Parsed Data')
        self.checkboxlistLayout.addRow(self.captureParseddata)
        self.captureParseddata.setChecked(True)
        self.checkboxlist.setLayout(self.checkboxlistLayout)


    def Filectrl(self):
        self.fileControlBox = QGroupBox('File Control')
        self.fileControlLayout = QFormLayout()
        self.PlaybackNote = QLabel('Playback')
        self.fileControlLayout.addRow(self.PlaybackNote)
        self.Playback = QPushButton('Select File to playback')
        self.fileControlLayout.addRow(self.Playback)
        self.Playback.clicked.connect(self.selectPlayback)
        self.PauseNote = QLabel('Granular Control')
        self.fileControlLayout.addRow(self.PauseNote)
        self.PauseButton = QPushButton('Play/Pause')
        self.fileControlLayout.addRow(self.PauseButton)
        self.PauseButton.clicked.connect(self.selectPause)
        buttonLayout = QHBoxLayout()
        self.PrevButton = QPushButton('Prev')
        self.PrevButton.clicked.connect(self.selectPrev)
        self.NextButton = QPushButton('Next')
        self.NextButton.clicked.connect(self.selectNext)
        buttonLayout.addWidget(self.PrevButton)
        buttonLayout.addWidget(self.NextButton)
        self.fileControlLayout.addRow(buttonLayout)


        #add seekbar
        self.slider = QSlider(Qt.Horizontal, self)
        self.slider.setGeometry(50,50,400,30)
        self.slider.setMinimum(0)
        self.slider.setMaximum(50)
        self.slider.setTickPosition(QSlider.TicksBelow)
        self.slider.sliderMoved.connect(self.sliderMoved)        
        self.fileControlLayout.addRow(self.slider)
        self.fileControlBox.setLayout(self.fileControlLayout)

        

    def selectPrev(self):
        if self.Playbackstate == 1:
            position = (self.replay_thread.frame_number -1)
            if position == 0:
                print("Already on the first frame")
            else:
                # print("Seeking to previous frame")
                self.replay_thread.seekFrame = position
                self.replay_thread.isSeekClicked = 1
        else:
            print("Cannot go to previous frame during livestream")

    def selectNext(self):
        if self.Playbackstate == 1:
            position = (self.replay_thread.frame_number +1)
            if position == self.replay_thread.total_frames:
                print("Already on the last frame")
            else:
                # print("Seeking to next frame")
                self.replay_thread.seekFrame = position
                self.replay_thread.isSeekClicked = 1
        else:
            print("Cannot go to next frame during livestream")

    def updateSlider(self, position):
        self.slider.setValue(position)

    def sliderMoved(self, position):
        self.seekToFrameWithBar(position)

    def seekToFrameWithBar(self, frame_number):
        if self.Playbackstate == 1:
            print(f"Seeking to frame {frame_number}")
            self.replay_thread.seekFrame = frame_number
            self.replay_thread.isSeekClicked = 1
        else:
            print("Cannot slide to different frames during livestream")

    def selectPause(self):
        if self.Playbackstate == 1:
            self.pause = self.replay_thread.pause #get from the replay_thread the current status of pause/play
            if(self.pause):
                self.pause = False
                print("Playing")
            else:
                self.pause = True
                print("Paused")
            self.replay_thread.pause = self.pause
        else:
            print("cannot pause during livestream of data")

    def ExitAppPane(self):
        self.exitAppBox = QGroupBox()
        self.exitAppLayout = QGridLayout()

        self.resetDeviceBtn = QPushButton('Reset Device')
        self.exitAppBtn = QPushButton('Exit')

        self.exitAppBtn.clicked.connect(self.exitApp)
        self.resetDeviceBtn.clicked.connect(self.resetDevice)

        self.exitAppLayout.addWidget(self.resetDeviceBtn)
        self.exitAppLayout.addWidget(self.exitAppBtn)

        self.exitAppBox.setLayout(self.exitAppLayout)

        # Reduce the height of ExitAppPane
        self.exitAppBox.setFixedHeight(90)  # Set the fixed height to a small value like 100px


    def initStatsPane(self):
        self.statBox = QGroupBox('Statistics')
        self.frameNumDisplay = QLabel('Frame: 0')
        self.plotTimeDisplay = QLabel('Average Plot Time: 0 ms')
        self.numPointsDisplay = QLabel('Points: 0')
        self.numTargetsDisplay = QLabel('Targets: 0')
        self.frameDropDisplay = QLabel('Frames Dropped: 0')
        self.statsLayout = QVBoxLayout()
        self.frameNumDisplay.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        self.plotTimeDisplay.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        self.numPointsDisplay.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        self.numTargetsDisplay.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)
        self.frameDropDisplay.setSizePolicy(QSizePolicy.Preferred, QSizePolicy.Minimum)

        h1_layout = QHBoxLayout() # make 1st row
        h2_layout = QHBoxLayout() # make 2nd row

        h1_layout.addWidget(self.frameNumDisplay)
        h1_layout.addWidget(self.plotTimeDisplay)
        h1_layout.setSpacing(0)
        h1_layout.setContentsMargins(0,0,0,0)

        h2_layout.addWidget(self.numPointsDisplay)
        h2_layout.addWidget(self.numTargetsDisplay)
        h2_layout.addWidget(self.frameDropDisplay)
        h2_layout.setSpacing(0)
        h2_layout.setContentsMargins(0,0,0,0)

        # Add the horizontal layouts to the vertical layout
        self.statsLayout.addLayout(h1_layout)

        self.statsLayout.addLayout(h2_layout)

        # Set the layout for the group box
        self.statBox.setLayout(self.statsLayout)

    def initConfigPane(self):
        self.configBox = QGroupBox('Configuration')
        self.selectConfig = QPushButton('Select Configuration')
        self.sendConfig = QPushButton('Start and Send Configuration')
        self.start = QPushButton("Start without Send Configuration ")
        self.selectConfig.clicked.connect(self.selectCfg)
        self.sendConfig.clicked.connect(self.sendCfg)
        self.start.clicked.connect(self.startApp)
        self.configTable = QTableWidget(3, 4)
        # Set parameter names
        self.configTable.setItem(0, 0, QTableWidgetItem('Radar Parameter'))
        self.configTable.setItem(0, 1, QTableWidgetItem('Value'))
        self.configTable.setItem(0, 3, QTableWidgetItem('Value'))
        self.configTable.setItem(1, 0, QTableWidgetItem('Max Range'))
        self.configTable.setItem(2, 0, QTableWidgetItem('Range Resolution'))
        self.configTable.setItem(0, 2, QTableWidgetItem('Max Velocity'))
        self.configTable.setItem(1, 2, QTableWidgetItem('Velocity Resolution'))
        self.configLayout = QVBoxLayout()

        button_h1 = QHBoxLayout()
        button_h1.addWidget(self.selectConfig)
        button_h1.addWidget(self.sendConfig)

        # self.configLayout.addWidget(self.selectConfig)
        # self.configLayout.addWidget(self.sendConfig)
        self.configLayout.addLayout(button_h1)
        self.configLayout.addWidget(self.start)
        self.configLayout.addWidget(self.configTable)
        self.configBox.setLayout(self.configLayout)

    
    # def setControlLayout(self):
    #     self.controlBox = QGroupBox('Control')
    #     self.rangecfar = QSlider(Qt.Horizontal)
    #     self.azcfar = QSlider(Qt.Horizontal)
    #     self.snrthresh = QSlider(Qt.Horizontal)
    #     self.pointsthresh = QSlider(Qt.Horizontal)
    #     self.gatinggain = QSlider(Qt.Horizontal)
    #     self.controlLayout = QVBoxLayout()
    #     self.rangelabel = QLabel('Range CFAR Threshold: ')
    #     self.azlabel = QLabel('Azimuth CFAR Threshold: ')
    #     self.snrlabel = QLabel('SNR Threshold: ')
    #     self.pointslabel = QLabel('Points Threshold: ')
    #     self.gatinglabel = QLabel('Gating Gain: ')
    #     self.controlLayout.addWidget(self.rangelabel)
    #     self.controlLayout.addWidget(self.rangecfar)
    #     self.controlLayout.addWidget(self.azlabel)
    #     self.controlLayout.addWidget(self.azcfar)
    #     self.controlLayout.addWidget(self.snrlabel)
    #     self.controlLayout.addWidget(self.snrthresh)
    #     self.controlLayout.addWidget(self.pointslabel)
    #     self.controlLayout.addWidget(self.pointsthresh)
    #     self.controlLayout.addWidget(self.gatinglabel)
    #     self.controlLayout.addWidget(self.gatinggain)
    #     self.controlBox.setLayout(self.controlLayout)

    def initPlotControlPane(self):
        self.plotControlBox = QGroupBox('Plot Controls')
        self.pointColorMode = QComboBox()
        self.pointColorMode.addItems([COLOR_MODE_SNR, COLOR_MODE_HEIGHT, COLOR_MODE_DOPPLER, COLOR_MODE_TRACK])
        self.plotTracks = QCheckBox('Plot Tracks')
        self.persistentFramesInput = QComboBox()
        self.persistentFramesInput.addItems(['1', '2', '3', '4', '5', '6', '7', '8', '9', '10'])
        self.persistentFramesInput.setCurrentIndex(2)
        self.plotControlLayout = QFormLayout()
        self.plotControlLayout.addRow("Color Points By:", self.pointColorMode)
        self.plotControlLayout.addRow(self.plotTracks)
        self.plotControlLayout.addRow("# of Persistent Frames", self.persistentFramesInput)
        self.plotControlBox.setLayout(self.plotControlLayout)
        # Initialize button values
        self.plotTracks.setChecked(True)

    def initSensorPositionPane(self):
        self.az_tilt = QLineEdit('0')
        self.elev_tilt = QLineEdit('0')
        self.s_height = QLineEdit(str(self.profile['sensorHeight']))
        self.spLayout = QGridLayout()

        self.spLayout.addWidget(QLabel('Azimuth Tilt'), 0, 0, 1, 1)
        self.spLayout.addWidget(self.az_tilt, 0, 1, 1, 1)
        self.spLayout.addWidget(QLabel('Elevation Tilt'), 1, 0, 1, 1)
        self.spLayout.addWidget(self.elev_tilt, 1, 1, 1, 1)
        self.spLayout.addWidget(QLabel('Sensor Height'), 2, 0, 1, 1)
        self.spLayout.addWidget(self.s_height, 2, 1, 1, 1)

        self.spBox = QGroupBox('Sensor Position')
        self.spBox.setLayout(self.spLayout)
        self.s_height.textEdited.connect(self.onChangeSensorPosition)
        self.az_tilt.textEdited.connect(self.onChangeSensorPosition)
        self.elev_tilt.textEdited.connect(self.onChangeSensorPosition)
        # Force an update so that sensor is at default postion
        self.onChangeSensorPosition()

     # Boundary box control section
    def setBoxControlLayout(self, name):
        # Set up one boundary box control
        boxControl = QGroupBox(name)

        description = QLabel('')
        # Input boxes
        lx = QLineEdit('-6')
        rx = QLineEdit('6')
        ny = QLineEdit('0')
        fy = QLineEdit('6')
        bz = QLineEdit('-6')
        tz = QLineEdit('6')
        enable = QCheckBox()

        # Set up color options
        color = QComboBox()
        color.addItem('Blue', 'b')
        color.addItem('Red', 'r')
        color.addItem('Green', 'g')
        color.addItem('Yellow', 'y')
        color.addItem('Cyan', 'c')
        color.addItem('Magenta', 'm')
        # color.addItem('Black', 'k')
        color.addItem('White', 'w')

        boxConLayout = QGridLayout()

        boxConLayout.addWidget(QLabel('Description:'), 0, 0, 1, 1)
        boxConLayout.addWidget(description, 0, 1, 1, 2)
        boxConLayout.addWidget(QLabel('Left X'), 1, 0, 1, 1)
        boxConLayout.addWidget(lx, 1, 1, 1, 1)
        boxConLayout.addWidget(QLabel('Right X'), 1, 2, 1, 1)
        boxConLayout.addWidget(rx, 1, 3, 1, 1)
        boxConLayout.addWidget(QLabel('Near Y'), 2, 0, 1, 1)
        boxConLayout.addWidget(ny, 2, 1, 1, 1)
        boxConLayout.addWidget(QLabel('Far Y'), 2, 2, 1, 1)
        boxConLayout.addWidget(fy, 2, 3, 1, 1)
        boxConLayout.addWidget(QLabel('Bottom Z'), 3, 0, 1, 1)
        boxConLayout.addWidget(bz, 3, 1, 1, 1)
        boxConLayout.addWidget(QLabel('Top Z'), 3, 2, 1, 1)
        boxConLayout.addWidget(tz, 3, 3, 1, 1)
        boxConLayout.addWidget(QLabel('Color'), 4, 0, 1, 1)
        boxConLayout.addWidget(color, 4, 1, 1, 1)
        boxConLayout.addWidget(QLabel('Enable Box'), 4, 2, 1, 1)
        boxConLayout.addWidget(enable, 4, 3, 1, 1)
        boxControl.setLayout(boxConLayout)
        boundList = [lx, rx, ny, fy, bz, tz]

        # Connect onchange listeners
        for text in boundList:
            text.textEdited.connect(self.onChangeBoundaryBox)
        enable.stateChanged.connect(self.onChangeBoundaryBox)
        color.currentIndexChanged.connect(self.onChangeBoundaryBox)
        # Return dictionary of all related controls for this box
        return {'name': name, 'boxCon': boxControl, 'boundList': boundList, 'checkEnable': enable,
                'description': description, 'color': color}

    def FlashDevice(self):
        self.flashDeviceBox = QGroupBox('Flash Device')
        self.flashDeviceLayout = QGridLayout()
        self.loadSblUartBtn = QPushButton('Load SBL UART Uniflash')
        self.loadSblUartBtn.clicked.connect(self.loadSblUartUniflashImage)
        self.loadSblQspiBtn = QPushButton('Load SBL QSPI')
        self.loadSblQspiBtn.clicked.connect(self.loadSblQspiImage)
        self.loadDemoBtn = QPushButton('Load Demo')
        self.loadDemoBtn.clicked.connect(self.loadDemoApp)
        self.flashBtn = QPushButton('Flash')
        self.flashBtn.clicked.connect(self.flashApp)
        self.flashDeviceLayout.addWidget(self.loadSblUartBtn,0,0)
        self.flashDeviceLayout.addWidget(self.loadSblQspiBtn,1,0)
        self.flashDeviceLayout.addWidget(self.loadDemoBtn,2,0)
        self.flashDeviceLayout.addWidget(self.flashBtn,3,0)
        self.flashDeviceBox.setLayout(self.flashDeviceLayout)

    def loadSblUartUniflashImage(self):
        SBL_UART = filedialog.askopenfilename(initialdir='C:/ti/', title='Select SBL UART Uniflash Image',
                                              filetypes=[('TIIMAGE File', '.tiimage')])
        cfg_file = open('flash_config.cfg', 'w')
        cfg_file.write(f'--flash-writer={SBL_UART}\n')
        cfg_file.close()

    def loadSblQspiImage(self):
        SBL_QSPI = filedialog.askopenfilename(initialdir='C:/ti/', title='Select SBL UART Uniflash Image',
                                              filetypes=[('TIIMAGE File', '.tiimage')])
        cfg_file = open('flash_config.cfg', 'a')
        cfg_file.write(f'--file={SBL_QSPI} --operation=flash --flash-offset=0x0\n')
        cfg_file.close()

    def loadDemoApp(self):
        DEMO_PATH = filedialog.askopenfilename(initialdir='C:/ti/', title='Select Demo Application',
                                               filetypes=[('APPIMAGE File', '.appimage')])
        cfg_file = open('flash_config.cfg', 'a')
        cfg_file.write(f'--file={DEMO_PATH} --operation=flash --flash-offset=0xA0000\n')
        cfg_file.close()

    def flashApp(self):
        serialPorts = list(serial.tools.list_ports.comports())
        uart_port = None
        for port in serialPorts:
            if (CLI_XDS_SERIAL_PORT_NAME in port.description or CLI_SIL_SERIAL_PORT_NAME in port.description):
                uart_port = port.device

# changed the '\' to '/' to suppress warnings
        os.system('utils/StudiolinkCLI_29xx.exe sop 0 5')
        os.system('utils/StudiolinkCLI_29xx.exe reset 0')
        os.system(f'python utils\\uart_uniflash.py -p {uart_port} --cfg=flash_config.cfg')
        os.system('utils/StudiolinkCLI_29xx.exe sop 0 4')
        os.system('utils/StudiolinkCLI_29xx.exe reset 0')

    def stopSensor(self):
        command = 'sensorStop\n'
        self.parser.sendLine(command)
        print(f'{command} issued\n')
        self.PlottingStarted = False
        self.checkRecordingStatus()

    def startSensor(self):
        command = 'sensorStart\n'
        self.parser.sendLine(command)
        print(f'{command} issued\n')
        self.PlottingStarted = True
        self.checkRecordingStatus()


    def onChangeConfigType(self):
        newConfig = self.configType.currentText()
        cachedData.setCachedDemoName(newConfig)
        print('Demo Changed to: ' + newConfig)
        # First, undo any changes that the last demo made
        # These should be the inverse of the changes made in 2nd part of this function

        # Undo OOB
        if (self.prevConfig == DEMO_NAME_OOB_2944):
            # Unlock plot tracks
            self.plotTracks.setChecked(True)
            self.plotTracks.setDisabled(True)
        elif (self.prevConfig == DEMO_NAME_HECR):
            self.plotTracks.setChecked(True)
            self.plotTracks.setDisabled(True)

        # Now, apply any specific GUI changes for the new demo
        # Configure for Out of Box
        if (newConfig == DEMO_NAME_OOB_2944):
            # Lock plot tracks off
            self.plotTracks.setChecked(False)
            self.plotTracks.setDisabled(False)
            global_settings.demo_type = DEMO_NAME_OOB_2944

        elif (newConfig == DEMO_NAME_HECR):
            self.plotTracks.setChecked(False)
            self.plotTracks.setDisabled(False)
            global_settings.demo_type = DEMO_NAME_HECR
            print("HECR Demo loaded")

        # Save this so that the next time we change configs we know what to undo
        self.prevConfig = newConfig

    # Callback function to reset settings when device is changed
    def onChangeDeviceType(self):
        newDevice = self.deviceType.currentText()
        cachedData.setCachedDeviceName(newDevice)
        print('Device Changed to: ' + newDevice)
        if newDevice in DEVICE_LIST[0]:
            self.configType.currentIndexChanged.disconnect()
            self.dataCom.setEnabled(True)
            self.configType.clear()
            self.configType.addItems(AWR2944_DEMO_TYPES)
            self.interfaceType.clear()
            self.interfaceType.addItems(AWR2944_INTERFACE_LIST)
            self.parser.parserType = "DoubleCOMPort"
            self.configType.setCurrentIndex(-1)
            self.configType.currentIndexChanged.connect(self.onChangeConfigType)
            self.configType.setCurrentIndex(0)

        elif newDevice in DEVICE_LIST[1]:
            self.configType.currentIndexChanged.disconnect()
            self.dataCom.setEnabled(True)
            self.configType.clear()
            self.configType.addItems(AWR2544_DEMO_TYPES)
            self.interfaceType.clear()
            self.interfaceType.addItems(AWR2544_INTERFACE_LIST)
            self.parser.parserType = "DoubleCOMPort"
            self.configType.setCurrentIndex(-1)
            self.configType.currentIndexChanged.connect(self.onChangeConfigType)
            self.configType.setCurrentIndex(0)

    def onChangeInterfaceType(self):
        newInterface = self.interfaceType.currentText()
        print('Streaming Interface Changed To:', newInterface)

    # Gets called whenever the sensor position box is modified
    def onChangeSensorPosition(self):
        try:
            newHeight = float(self.s_height.text())
            newAzTilt = float(self.az_tilt.text())
            newElevTilt = float(self.elev_tilt.text())
            print("Sensor position changed to \nHeight: ", newHeight, "\nAzimutal tilt: ", newAzTilt,
                  "\nElevation tilt:", newElevTilt)
        except:
            print("Error in gui_main.py: Failed to update sensor position")
            return
        command = "\nsensorPosition " + self.s_height.text() + " " + self.az_tilt.text() + " " + self.elev_tilt.text() + " \n"
        # self.cThread = sendCommandThread(self.parser,command)
        # self.cThread.start(priority=QThread.HighestPriority-2)

        # Update Profile info
        self.profile['sensorHeight'] = newHeight

        # Move evmBox to new position
        self.evmBox.resetTransform()
        self.evmBox.rotate(-1 * newElevTilt, 1, 0, 0)
        self.evmBox.rotate(-1 * newAzTilt, 0, 0, 1)
        self.evmBox.translate(0, 0, newHeight)

    def initBoundaryBoxPane(self):
        # Set up all boundary box controls
        self.boundaryBoxes = []
        self.boxTab = QTabWidget()

        container_widget_boxTab = QWidget()
        layout = QVBoxLayout(container_widget_boxTab)

        layout.addWidget(self.boxTab)

        layout.setContentsMargins(0,0,0,0)

        self.scroll_area_boxTab = QScrollArea()

        self.scroll_area_boxTab.setWidgetResizable(True)
        self.scroll_area_boxTab.setWidget(container_widget_boxTab)

        self.addBoundBox('pointBounds')

    # def initBoundaryBoxPane(self):
    #     # Set up all boundary box controls
    #     self.boundaryBoxes = []

    #     # Create a container widget
    #     container_widget_boxTab = QWidget()
    #     layout = QVBoxLayout(container_widget_boxTab)

    #     # Add pointBounds directly to the layout
    #     self.addBoundBox('pointBounds')

    #     # Set up container layout margins
    #     layout.setContentsMargins(0, 0, 0, 0)

    #     # Set up the scroll area
    #     self.scroll_area_boxTab = QScrollArea()
    #     self.scroll_area_boxTab.setWidgetResizable(True)
    #     self.scroll_area_boxTab.setWidget(container_widget_boxTab)

    # def initBoundaryBoxPane(self):
    #     # Set up all boundary box controls
    #     self.boundaryBoxes = []

    #     # Create a container widget and layout for the scroll area
    #     container_widget_boxTab = QWidget()
    #     layout = QVBoxLayout(container_widget_boxTab)
    #     container_widget_boxTab.setLayout(layout)  # Ensure the layout is set

    #     # Set up the scroll area
    #     self.scroll_area_boxTab = QScrollArea()
    #     self.scroll_area_boxTab.setWidgetResizable(True)
    #     self.scroll_area_boxTab.setWidget(container_widget_boxTab)

    #     # Add the initial boundary box
    #     self.addBoundBox('pointBounds')

    # def initBoundaryBoxPane(self):
    #     # Set up all boundary box controls
    #     self.boundaryBoxes = []

    #     # Create a container widget and layout for the scroll area
    #     container_widget_boxTab = QWidget()
    #     layout = QVBoxLayout()
    #     container_widget_boxTab.setLayout(layout) # Ensure the layout is set

    #     # Set up the scroll area
    #     self.scroll_area_boxTab = QScrollArea()
    #     self.scroll_area_boxTab.setWidgetResizable(True)
    #     self.scroll_area_boxTab.setWidget(container_widget_boxTab)

    #     # Add the initial boundary box
    #     self.addBoundBox('pointBounds')

    # For live tuning when available
    def onChangeBoundaryBox(self):
        index = 0
        for box in self.boundaryBoxes:
            # Update dimensions of box
            try:
                xl = float(box['boundList'][0].text())
                xr = float(box['boundList'][1].text())
                yl = float(box['boundList'][2].text())
                yr = float(box['boundList'][3].text())
                zl = float(box['boundList'][4].text())
                zr = float(box['boundList'][5].text())

                boxLines = getBoxLines(xl, yl, zl, xr, yr, zr)
                boxColor = pg.glColor(box['color'].itemData(box['color'].currentIndex()))
                self.boundaryBoxViz[index].setData(pos=boxLines, color=boxColor, width=2, antialias=True, mode='lines')
                # Update visibility
                if (box['checkEnable'].isChecked()):
                    self.boundaryBoxViz[index].setVisible(True)
                    if ('pointBounds' in box['name']):
                        self.pointBounds['enabled'] = True
                        self.pointBounds['minX'] = xl
                        self.pointBounds['maxX'] = xr
                        self.pointBounds['minY'] = yl
                        self.pointBounds['maxY'] = yr
                        self.pointBounds['minZ'] = zl
                        self.pointBounds['maxZ'] = zr

                else:
                    self.boundaryBoxViz[index].setVisible(False)
                    if ('pointBounds' in box['name']):
                        self.pointBounds['enabled'] = False

                index = index + 1
            except:
                # You get here if you enter an invalid number
                # When you enter a minus sign for a negative value, you will end up here before you type the full number
                pass

    def initColorGradient(self):
        self.colorGradient = pg.GradientWidget(orientation='right')
        self.colorGradient.restoreState(self.gradientMode)
        self.colorGradient.setVisible(False)

    def init3dGraph(self):
        # Create plot
        self.pcplot = gl.GLViewWidget()
        # Sets background to a pastel grey
        self.pcplot.setBackgroundColor(70, 72, 79)
        # Create the background grid
        self.gz = gl.GLGridItem()
        self.gz.setSize(60,60,60)
        self.pcplot.addItem(self.gz)

        # Create scatter plot for point cloud
        self.scatter = gl.GLScatterPlotItem(size=5)
        self.scatter.setData(pos=np.zeros((1, 3)))
        self.pcplot.addItem(self.scatter)

        # Create 2d box to represent EVM
        evmSizeX = 0.0625
        evmSizeZ = 0.125
        verts = np.empty((2, 3, 3))
        verts[0, 0, :] = [-evmSizeX, 0, evmSizeZ]
        verts[0, 1, :] = [-evmSizeX, 0, -evmSizeZ]
        verts[0, 2, :] = [evmSizeX, 0, -evmSizeZ]
        verts[1, 0, :] = [-evmSizeX, 0, evmSizeZ]
        verts[1, 1, :] = [evmSizeX, 0, evmSizeZ]
        verts[1, 2, :] = [evmSizeX, 0, -evmSizeZ]
        self.evmBox = gl.GLMeshItem(vertexes=verts, smooth=False, drawEdges=True, edgeColor=pg.glColor('r'),
                                    drawFaces=False)
        self.pcplot.addItem(self.evmBox)

        # Initialize other elements
        self.boundaryBoxViz = []
        self.coordStr = []
        self.classifierStr = []
        self.ellipsoids = []

    def init1dGraph(self):
        # Set up the plot widget and scatter plot
        self.XYplot = pg.GraphicsLayoutWidget()
        self.XYplot.setBackground('w')
        self.XYscatterplot = pg.ScatterPlotItem(symbol='o', size=8)
        self.XY_Plot = self.XYplot.addPlot(title="X-Y Range plot")
        self.XY_Plot.addItem(self.XYscatterplot)
        self.XY_Plot.setXRange(-30, 30, padding=0)
        self.XY_Plot.setYRange(0, 50, padding=0)
        self.XY_Plot.showGrid(x=True, y=True, alpha=0.4)
        self.XY_Plot.setLabel('bottom', 'X', units='m')
        self.XY_Plot.setLabel('left', 'Y', units='m')

        # Crosshair lines
        self.vLine = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen(color='r', width=1))
        self.hLine = pg.InfiniteLine(angle=0, movable=False, pen=pg.mkPen(color='r', width=1))
        self.XY_Plot.addItem(self.vLine, ignoreBounds=True)
        self.XY_Plot.addItem(self.hLine, ignoreBounds=True)

        # Label for displaying coordinates
        self.coordLabel = pg.TextItem(anchor=(0, 1))
        self.XY_Plot.addItem(self.coordLabel)

        # Connect the mouse movement to the function
        self.proxy = pg.SignalProxy(self.XY_Plot.scene().sigMouseMoved, rateLimit=60, slot=self.mouseMoved)


        # Clear scatter plot data initially
        self.XYscatterplot.clear()


    def mouseMoved(self, evt):
        # Extract the position of the mouse event
        pos = evt[0] # evt[0] contains the QPointF from SignalProxy
        if self.XY_Plot.sceneBoundingRect().contains(pos):
            mousePoint = self.XY_Plot.vb.mapSceneToView(pos)
            self.vLine.setPos(mousePoint.x())
            self.hLine.setPos(mousePoint.y())
            self.coordLabel.setText(f"X={mousePoint.x():.2f}, Y={mousePoint.y():.2f}")
            self.coordLabel.setPos(mousePoint.x(), mousePoint.y())

    def initsubplot(self):
        # Creating other subplots
        self.subplot = pg.GraphicsLayoutWidget()
        self.subplot.setBackground('w')


        # YZ scatter plot settings
        self.YZscatterplot = pg.ScatterPlotItem(symbol='o', size=10)
        self.YZ_Plot = self.subplot.addPlot(0, 0)
        self.YZ_Plot.addItem(self.YZscatterplot)
        self.YZ_Plot.setXRange(0, 60, padding=0)
        self.YZ_Plot.setYRange(0, 10, padding=0)
        self.YZ_Plot.showGrid(x=True, y=True, alpha=0.4)
        self.YZ_Plot.setLabel('bottom', 'Y', units='m')
        self.YZ_Plot.setLabel('left', 'Z', units='m')
        self.YZ_Plot.setTitle("Y-Z Range plot")


        # Crosshair lines for YZ plot
        self.vLineYZ = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen(color='r', width=1))
        self.hLineYZ = pg.InfiniteLine(angle=0, movable=False, pen=pg.mkPen(color='r', width=1))
        self.YZ_Plot.addItem(self.vLineYZ, ignoreBounds=True)
        self.YZ_Plot.addItem(self.hLineYZ, ignoreBounds=True)


        # Label for YZ coordinates
        self.coordLabelYZ = pg.TextItem(anchor=(0, 1))
        self.YZ_Plot.addItem(self.coordLabelYZ)


        # Connect mouse movement to YZ plot
        self.proxyYZ = pg.SignalProxy(self.YZ_Plot.scene().sigMouseMoved, rateLimit=60, slot=self.mouseMovedYZ)


        # Range Doppler plot settings
        self.RangeDoppler_ScatterPlot = pg.ScatterPlotItem(symbol='x', size=10)
        self.RangeDoppler_Plot = self.subplot.addPlot(1, 0)
        self.RangeDoppler_Plot.addItem(self.RangeDoppler_ScatterPlot)
        self.RangeDoppler_Plot.setXRange(0, 50, padding=0)
        self.RangeDoppler_Plot.setYRange(-10, 10, padding=0)
        self.RangeDoppler_Plot.showGrid(x=True, y=True, alpha=0.4)
        self.RangeDoppler_Plot.setLabel('bottom', 'Range', units='m')
        self.RangeDoppler_Plot.setLabel('left', 'Doppler', units='m/s')
        self.RangeDoppler_Plot.setTitle("Range Doppler plot")


        # Crosshair lines for Range Doppler plot
        self.vLineRD = pg.InfiniteLine(angle=90, movable=False, pen=pg.mkPen(color='r', width=1))
        self.hLineRD = pg.InfiniteLine(angle=0, movable=False, pen=pg.mkPen(color='r', width=1))
        self.RangeDoppler_Plot.addItem(self.vLineRD, ignoreBounds=True)
        self.RangeDoppler_Plot.addItem(self.hLineRD, ignoreBounds=True)


        # Label for Range Doppler coordinates
        self.coordLabelRD = pg.TextItem(anchor=(0, 1))
        self.RangeDoppler_Plot.addItem(self.coordLabelRD)


        # Connect mouse movement to Range Doppler plot
        self.proxyRD = pg.SignalProxy(self.RangeDoppler_Plot.scene().sigMouseMoved, rateLimit=60, slot=self.mouseMovedRangeDoppler)


        # Clear scatter plot data initially

        self.YZscatterplot.clear()
        self.RangeDoppler_ScatterPlot.clear()


    def mouseMovedYZ(self, evt):
        # Extract the position of the mouse event in YZ plot
        pos = evt[0] # evt[0] contains the QPointF from SignalProxy
        if self.YZ_Plot.sceneBoundingRect().contains(pos):
            mousePoint = self.YZ_Plot.vb.mapSceneToView(pos)
            self.vLineYZ.setPos(mousePoint.x())
            self.hLineYZ.setPos(mousePoint.y())
            self.coordLabelYZ.setText(f"Y={mousePoint.x():.2f}, Z={mousePoint.y():.2f}")
            self.coordLabelYZ.setPos(mousePoint.x(), mousePoint.y())


    def mouseMovedRangeDoppler(self, evt):
        # Extract the position of the mouse event in Range Doppler plot
        pos = evt[0] # evt[0] contains the QPointF from SignalProxy
        if self.RangeDoppler_Plot.sceneBoundingRect().contains(pos):
            mousePoint = self.RangeDoppler_Plot.vb.mapSceneToView(pos)
            self.vLineRD.setPos(mousePoint.x())
            self.hLineRD.setPos(mousePoint.y())
            self.coordLabelRD.setText(f"Range={mousePoint.x():.2f}, Doppler={mousePoint.y():.2f}")
            self.coordLabelRD.setPos(mousePoint.x(), mousePoint.y())


    def updateGraph(self, outputDict):
        detObj = None
        pointCloud = None
        numPoints = 0
        byteVecIdx = 0
        classifierOutput = None
        tracks = None
        trackIndexs = None
        numTracks = 0
        self.frameNum = 0
        error = 0
        occupancyStates = None
        vitalsDict = None
        rangeProfile = None
        self.useFilter = 0
        heights = None
        enhancedPresenceDet = None
        gestureNeuralNetProb = None
        gesture = None
        detObj_compact = None
        trackObj = None

        # if 'numDetectedObj' in outputDict:
        #     print('Detected Object: ', outputDict['numDetectedObj'])

        # Point Cloud
        if 'pointCloud' in outputDict:
            pointCloud = outputDict['pointCloud']

        # compact point cloud
        if 'detObj_compact' in outputDict:
            detObj_compact = outputDict['detObj_compact']

        if 'trackedObj' in outputDict:
            trackObj = outputDict['trackedObj']

        # Ransac filter mask for each object for motion detection
        if 'detObj_RansacFilter' in outputDict:
            global detObj_RansacFilter
            detObj_RansacFilter = outputDict['detObj_RansacFilter']

        # Frame number
        if 'frameNum' in outputDict:
            self.frameNum = outputDict['frameNum']

        # Error
        if 'error' in outputDict:
            error = outputDict['error']

        if error != 0:
            print("Parsing Error on frame: %d" % self.frameNum)
            print("\tError Number: %d" % error)

        numPoints = outputDict['numDetectedObj']
        self.numObjects = numPoints

        # Update text for display
        self.numPointsDisplay.setText('Points: ' + str(numPoints))
        self.numTargetsDisplay.setText('Targets: ' + str(numTracks))

        # Rotate point cloud and tracks to account for elevation and azimuth tilt
        if (self.profile['elev_tilt'] != 0 or self.profile['az_tilt'] != 0):
            if (pointCloud is not None):
                for i in range(numPoints):
                    pointCloud_range = []
                    rotX, rotY, rotZ = eulerRot(pointCloud[i, 0], pointCloud[i, 1], pointCloud[i, 2],
                                                self.profile['elev_tilt'], self.profile['az_tilt'])
                    pointCloud[i, 0] = rotX
                    pointCloud[i, 1] = rotY
                    pointCloud[i, 2] = rotZ
            # TODO account for change in elev and azimuth tilt in OBJ_COMPACT TLV

        # Shift points to account for sensor height
        if self.profile['sensorHeight'] != 0:
            if pointCloud is not None:
                pointCloud[:, 2] = pointCloud[:, 2] + self.profile['sensorHeight']

        # Point cloud Persistence
        numPersistentFrames = int(self.persistentFramesInput.currentText())

        # Add current point cloud to the cumulative cloud
        self.previousClouds.append(pointCloud)
        # If we have more point clouds than we need, delete the oldest ones
        while len(self.previousClouds) > numPersistentFrames:
            self.previousClouds.pop(0)

        cumulativeCloud = np.concatenate(self.previousClouds)
        if self.graphTabs.currentWidget() == self.XYplot or self.pcplot or self.subplot:
            if self.graphFin:
                self.plotstart = int(round(time.time() * 1000))
                self.graphFin = 0
                self.get_thread = updateQTTargetThread3D(outputDict, cumulativeCloud, tracks, self.scatter, self.pcplot,
                                                         self.XYscatterplot,
                                                         self.XYplot, self.subplot, self.YZscatterplot,
                                                         self.RangeDoppler_ScatterPlot, numTracks,
                                                         self.ellipsoids, detObj_compact, detObj_RansacFilter,
                                                         self.obj_stat.isChecked(), self.obj_mov.isChecked(),
                                                         self.obj_track.isChecked(), self.coordStr, trackObj,
                                                         classifierOutput, self.zRange, self.colorGradient,
                                                         self.pointColorMode.currentText(), self.plotTracks.isChecked(),
                                                         self.trackColorMap, self.pointBounds)
                self.get_thread.done.connect(self.graphDone)
                self.get_thread.start(priority=QThread.HighestPriority - 1)
                self.get_thread.wait()
                del self.get_thread
        else:
            print(f'Warning: Invalid Widget Selected: ${self.graphTabs.currentWidget()}')

    def graphDone(self):
        plotend = int(round(time.time() * 1000))
        plotime = plotend - self.plotstart
        try:
            if (self.frameNum > 1):
                self.averagePlot = (plotime * 1 / self.frameNum) + (
                            self.averagePlot * (self.frameNum - 1) / (self.frameNum))
            else:
                self.averagePlot = plotime
        except:
            self.averagePlot = plotime
        self.graphFin = 1
        pltstr = 'Average Plot time: ' + str(plotime)[:5] + ' ms'
        fnstr = 'Frame: ' + str(self.frameNum)
        self.frameNumDisplay.setText(fnstr)
        self.plotTimeDisplay.setText(pltstr)
        if self.Playbackstate == 1:
            self.updateSlider(self.replay_thread.frame_number)  #updating the slider so it increments with every frame
        # to check frames dropped/lost
        if self.isFirstFrame == True:
            self.prevFrameNum = self.frameNum
            self.totalFramesLost = 0 #reset the total frames dropped as this is the first frame
            self.isFirstFrame = False
        if self.isFirstFrame == False:
            self.IdealNextFrame= self.prevFrameNum+1
            if (self.IdealNextFrame) != self.frameNum and (self.prevFrameNum)<self.frameNum:
                print(f"frame(s) lost after frame num {self.prevFrameNum}")
                # print(f"no. of frames dropped: {self.frameNum - self.prevFrameNum}")

                self.totalFramesLost += self.frameNum - (self.prevFrameNum) #self.prevFrameNum had been incremented before
                self.prevFrameNum = self.frameNum
            elif (self.prevFrameNum)<self.frameNum:
                self.prevFrameNum = self.frameNum

        fdstr = 'Frames Dropped: ' + str(self.totalFramesLost)
        self.frameDropDisplay.setText(fdstr)

    def resetFallText(self):
        self.fallAlert.setText('Standing')
        self.fallPic.setPixmap(self.standingPicture)
        self.fallResetTimerOn = 0

    def updateFallThresh(self):
        try:
            newThresh = float(self.fallThreshInput.text())
            self.fallThresh = newThresh
            self.fallThreshMarker.setPos(self.fallThresh)
        except:
            print('No numerical threshold')

#This is where the connection is established and transfer starts (captureData)
    def connectCom(self):
        if self.connectCheck == False:
            if self.replay_thread is not None:  #replay was happening before, delete it now as we are trying to livestream data
                self.replay_thread.wait()
                del self.replay_thread
                self.replay_thread = None
                self.isFirstFrame = True
                print("Replay stopped to capture live data now.")

            self.parser.frameTime = self.frameTime
            print('Parser type: ', self.configType.currentText())
            self.Playbackstate = 0 # we will be live streaming data, so no use of playback mode now
            self.canStream = None
            self.enetStream = None
            self.server_socket = None
            # self.replayStream = None

            self.isFirstFrame = True
            # allBinData = 0
            
            # if self.Playbackstate == 0:
            if self.interfaceType.currentText() == AWR2944_INTERFACE_LIST[1]:
                self.canStream = CANFD_Interface()
                self.canStream.init_connection()

            elif self.interfaceType.currentText() == AWR2944_INTERFACE_LIST[2]:
                # AWR2944
                if self.deviceType.currentText() == DEVICE_LIST[0]:
                    self.enetStream = EnetStream_AWR2944(self.captureFramedata.isChecked())


                # AWR2544
                elif self.deviceType.currentText() == DEVICE_LIST[1]:
                    self.enetStream = EnetStream_AWR2544()
                    self.enetStream.connectInterface()
            # init threads and timers
            # This is the thread that does the work of receiving and capturing data from different interfaces
            self.uart_thread = parseUartThread(self.parser, self.captureFramedata.isChecked(), self.Playbackstate,
                                            self.captureParseddata.isChecked(), self.enetStream, self.server_socket,
                                            self.canStream) #self.replayStream
            
            if self.interfaceType.currentText() == AWR2944_INTERFACE_LIST[2]:    #if enetStream
                self.enetStream.fin.connect(self.uart_thread.fin.emit) #defined fin.emit in enetStream as well, connecting the signals from UART and enet, so that whichever sends signal, graphs are updated.

            if self.configType.currentText() != 'Replay':
                self.uart_thread.fin.connect(self.parseData)
            self.uart_thread.fin.connect(self.updateGraph)
            self.parseTimer = QTimer()
            self.parseTimer.setSingleShot(False)
            self.parseTimer.timeout.connect(self.parseData)
            try:
                if os.name == "nt": #if windows
                    uart = "COM" + self.cliCom.text()
                    data = "COM" + self.dataCom.text()
                else:
                    uart = self.cliCom.text()
                    data = self.dataCom.text()
        
                if self.deviceType.currentText() in DEVICE_LIST:
                    self.parser.connectComPorts(uart, data, self.cliComBaudrate.text(), self.dataComBaudrate.text())
                    print(f"Connected to {self.deviceType.currentText()} with UART Port at {uart} and Data Port at {data}")
                self.connectStatus.setText('Connected')
                self.connectButton.setText('Disconnect')
                self.connectCheck = True
            # TODO: create the disconnect button action
            except Exception as e:
                print(e)
                self.connectStatus.setText('Unable to Connect')
            # if self.configType.currentText() == "Replay":
            #     self.connectStatus.setText('Replay')

        else: #it is already connected, disconnect
            self.parser.disconnectComPorts()
            if self.uart_thread is not None:
                del self.uart_thread
                self.uart_thread = None
            self.connectStatus.setText('Disconnected')
            self.connectButton.setText('Connect')
            self.connectCheck = False

    # Select and parse the configuration file
    # Use the most recently used cfg file path as the default option
    def selectCfg(self):
        try:
            file = self.selectFile()
            cachedData.setCachedCfgPath(file)  # cache the file and demo used
            self.parseCfg(file)
        except Exception as e:
            print(e)
            print('No cfg file selected!')

    def selectFile(self):
        try:
            current_dir = os.getcwd()
            configDirectory = current_dir
            path = cachedData.getCachedCfgPath()
            if (path != ""):
                configDirectory = path
        except:
            configDirectory = ''

        fd = QFileDialog()
        filt = "cfg(*.cfg)"
        filename = fd.getOpenFileName(directory=configDirectory, filter=filt)
        return filename[0]

    def selectPlayback(self):
        
        try:
            if self.uart_thread is not None:
                self.connectCom()
                print("Disconnected from the device to replay instead")
        finally:
            self.isFirstFrame = True
            self.prevFrameNum = 0
            # self.totalFramesLost = 0
            
            self.canStream = None
            self.enetStream = None
            self.server_socket = None
            self.pause = True
            # self.replayStream = None
            try:

                self.file = self.selectPlaybackFile()
                cachedData.setCachedCfgPath(self.file)  # cache the file and demo used

                if self.replay_thread is not None:  #there was a previous instance of replay, kill it and run the new replay
                    del self.replay_thread
                    self.replay_thread = None
                self.isFirstFrame = True # to reset frames dropped 
                self.Playbackstate = 1

                self.replay_thread = replayThread(self.file)

                self.slider.setMinimum(1)
                self.slider.setMaximum(self.replay_thread.total_frames)
                if self.configType.currentText() != 'Replay':
                    self.replay_thread.fin.connect(self.replayData)
                self.replay_thread.fin.connect(self.updateGraph)
                self.replay_thread.start(priority=QThread.HighestPriority)

            except Exception as e:
                if self.replay_thread is not None:
                    del self.replay_thread
                    self.replay_thread = None
                print(e)
                print('No file selected for playback!')

    def selectPlaybackFile(self):
        try:
            current_dir = os.getcwd()
            configDirectory = current_dir
            path = cachedData.getCachedCfgPath()
            if (path != ""):
                configDirectory = path
        except:
            configDirectory = ''

        fd = QFileDialog()
        filt = ""  
        filename = fd.getOpenFileName(directory=configDirectory)
        return filename[0]

    # Add a boundary box to the boundary boxes tab
    def addBoundBox(self, name, minX=0, maxX=0, minY=0, maxY=0, minZ=0, maxZ=0):
        newBox = self.setBoxControlLayout(name)
        self.boundaryBoxes.append(newBox)
        self.boundaryBoxViz.append(gl.GLLinePlotItem())
        boxIndex = len(self.boundaryBoxes) - 1

        # container_layout = self.scroll_area_boxTab.widget().layout()
        # container_layout.addWidget(newBox['boxcon'])

        self.boxTab.addTab(newBox['boxCon'], name)
        self.boundaryBoxes[boxIndex]['boundList'][0].setText(str(minX))
        self.boundaryBoxes[boxIndex]['boundList'][1].setText(str(maxX))
        self.boundaryBoxes[boxIndex]['boundList'][2].setText(str(minY))
        self.boundaryBoxes[boxIndex]['boundList'][3].setText(str(maxY))
        self.boundaryBoxes[boxIndex]['boundList'][4].setText(str(minZ))
        self.boundaryBoxes[boxIndex]['boundList'][5].setText(str(maxZ))

        # Specific functionality for various types of boxes
        # Point boundary box
        if ('pointBounds' in name):
            desc = 'Remove points outside of this zone\nDefaults to last boundaryBox in .cfg'
            self.boundaryBoxes[boxIndex]['description'].setText(desc)
            self.boundaryBoxes[boxIndex]['checkEnable'].setDisabled(False)
        # Zone occupancy box
        elif ('occZone' in name):
            desc = 'Checks occupancy status on these zones'
            self.boundaryBoxes[boxIndex]['description'].setText(desc)
            self.boundaryBoxes[boxIndex]['checkEnable'].setChecked(True)
            self.boundaryBoxes[boxIndex]['color'].setCurrentText('Green')
            # Lock each text field
            for textBox in self.boundaryBoxes[boxIndex]['boundList']:
                textBox.setDisabled(True)
            # Lock enable box
            self.boundaryBoxes[boxIndex]['checkEnable'].setDisabled(True)
            self.boundaryBoxes[boxIndex]['color'].setDisabled(True)
        elif ('trackerBounds' in name):
            desc = 'Checks for tracks in this zone'
            self.boundaryBoxes[boxIndex]['description'].setText(desc)
            self.boundaryBoxes[boxIndex]['checkEnable'].setChecked(True)
            # Lock each text field
            for textBox in self.boundaryBoxes[boxIndex]['boundList']:
                textBox.setDisabled(True)
            # Lock enable box
            self.boundaryBoxes[boxIndex]['checkEnable'].setDisabled(True)
        elif ('mpdBox' in name):
            desc = 'checks for motion or presence in the box'
            self.boundaryBoxes[boxIndex]['description'].setText(desc)
            self.boundaryBoxes[boxIndex]['checkEnable'].setChecked(True)
            self.boundaryBoxes[boxIndex]['color'].setCurrentText('Blue')
            # Lock each text field
            for textBox in self.boundaryBoxes[boxIndex]['boundList']:
                textBox.setDisabled(True)
            # Lock enable box
            self.boundaryBoxes[boxIndex]['checkEnable'].setDisabled(True)
            self.boundaryBoxes[boxIndex]['color'].setDisabled(True)
        # Set visible if enabled
        if (self.boundaryBoxes[boxIndex]['checkEnable'].isChecked()):
            self.boundaryBoxViz[boxIndex].setVisible(True)
        else:
            self.boundaryBoxViz[boxIndex].setVisible(False)
        self.pcplot.addItem(self.boundaryBoxViz[boxIndex])
        self.onChangeBoundaryBox()

    def parseCfg(self, fname):
        with open(fname, 'r') as cfg_file:
            self.cfg = cfg_file.readlines()
            global cfg_parse
            cfg_parse = (self.cfg)
        counter = 0
        chirpCount = 0
        for line in self.cfg:
            args = line.split()
            if (len(args) > 0):
                if (args[0] == 'frameCfg'):
                    num_frames = args[4]
                # cfarCfg
                if (args[0] == 'cfarCfg'):
                    pass
                    # self.cfarConfig = {args[10], args[11], '1'}
                # trackingCfg
                elif (args[0] == 'trackingCfg'):
                    if (len(args) < 5):
                        print("Error: trackingCfg had fewer arguments than expected")
                        continue
                    self.profile['maxTracks'] = int(args[4])
                    self.trackColorMap = get_trackColors(self.profile['maxTracks'])
                    for m in range(self.profile['maxTracks']):
                        # Add track gui object
                        mesh = gl.GLLinePlotItem()
                        mesh.setVisible(False)
                        self.pcplot.addItem(mesh)
                        self.ellipsoids.append(mesh)
                        # Add track coordinate string
                        text = GLTextItem()
                        text.setGLViewWidget(self.pcplot)
                        text.setVisible(False)
                        self.pcplot.addItem(text)
                        self.coordStr.append(text)
                        # Add track classifier label string
                        classifierText = GLTextItem()
                        classifierText.setGLViewWidget(self.pcplot)
                        classifierText.setVisible(False)
                        self.pcplot.addItem(classifierText)
                        self.classifierStr.append(classifierText)
                elif (args[0] == 'AllocationParam'):
                    pass
                    # self.allocConfig = tuple(args[1:6])
                elif (args[0] == 'GatingParam'):
                    pass
                    # self.gatingConfig = tuple(args[1:4])
                elif (args[0] == 'SceneryParam' or args[0] == 'boundaryBox'):
                    if (len(args) < 7):
                        print("Error: SceneryParam/boundaryBox had fewer arguments than expected")
                        continue
                    self.boundaryLine = counter
                    leftX = float(args[1])
                    rightX = float(args[2])
                    nearY = float(args[3])
                    farY = float(args[4])
                    bottomZ = float(args[5])
                    topZ = float(args[6])
                    self.addBoundBox('trackerBounds', leftX, rightX, nearY, farY, bottomZ, topZ)
                    # Default pointBounds box to have the same values as the last boundaryBox in the config
                    # These can be changed by the user
                    self.boundaryBoxes[0]['boundList'][0].setText(str(leftX))
                    self.boundaryBoxes[0]['boundList'][1].setText(str(rightX))
                    self.boundaryBoxes[0]['boundList'][2].setText(str(nearY))
                    self.boundaryBoxes[0]['boundList'][3].setText(str(farY))
                    self.boundaryBoxes[0]['boundList'][4].setText(str(bottomZ))
                    self.boundaryBoxes[0]['boundList'][5].setText(str(topZ))
                elif (args[0] == 'staticBoundaryBox'):
                    self.staticLine = counter
                elif (args[0] == 'profileCfg'):
                    if (len(args) < 12):
                        print("Error: profileCfg had fewer arguments than expected")
                        continue
                    self.profile['startFreq'] = float(args[2])
                    self.profile['idle'] = float(args[3])
                    self.profile['adcStart'] = float(args[4])
                    self.profile['rampEnd'] = float(args[5])
                    self.profile['slope'] = float(args[8])
                    self.profile['samples'] = float(args[10])
                    self.profile['sampleRate'] = float(args[11])
                    print(self.profile)
                elif (args[0] == 'frameCfg'):
                    if (len(args) < 4):
                        print("Error: frameCfg had fewer arguments than expected")
                        continue
                    # self.frameTime = float(args[5])
                    self.frameTime = int(args[5])
                    self.profile['numLoops'] = float(args[3])
                    self.profile['numTx'] = float(args[2]) + 1
                elif (args[0] == 'chirpCfg'):
                    chirpCount += 1
                elif (args[0] == 'sensorPosition'):
                    # sensorPosition for x843 family has 3 args
                    if (self.deviceType.currentText() in DEVICE_LIST[0]):
                        if (len(args) < 4):
                            print("Error: sensorPosition had fewer arguments than expected")
                            continue
                        self.profile['sensorHeight'] = float(args[1])
                        self.profile['az_tilt'] = float(args[2])
                        self.profile['elev_tilt'] = float(args[3])

                    if (self.deviceType.currentText() in DEVICE_LIST[0]):
                        if (len(args) < 6):
                            print("Error: sensorPosition had fewer arguments than expected")
                            continue
                        # xOffset and yOffset are not implemented in the python code yet.
                        self.profile['xOffset'] = float(args[1])
                        self.profile['yOffset'] = float(args[2])
                        self.profile['sensorHeight'] = float(args[3])
                        self.profile['az_tilt'] = float(args[4])
                        self.profile['elev_tilt'] = float(args[5])
                # Only used for Small Obstacle Detection
                elif (args[0] == 'occStateMach'):
                    numZones = int(args[1])
                    if (numZones > 2):
                        print('ERROR: More zones specified by cfg than are supported in this GUI')
                # Only used for Small Obstacle Detection
                elif (args[0] == 'zoneDef'):
                    if (len(args) < 8):
                        print("Error: zoneDef had fewer arguments than expected")
                        continue
                    zoneIdx = int(args[1])
                    minX = float(args[2])
                    maxX = float(args[3])
                    minY = float(args[4])
                    maxY = float(args[5])
                    # Offset by 3 so it is in center of screen
                    minZ = float(args[6]) + self.profile['sensorHeight']
                    maxZ = float(args[7]) + self.profile['sensorHeight']

                    name = 'occZone' + str(zoneIdx)

                    self.addBoundBox(name, minX, maxX, minY, maxY, minZ, maxZ)
                elif (args[0] == 'mpdBoundaryBox'):
                    if (len(args) < 8):
                        print("Error: mpdBoundaryBox had fewer arguments than expected")
                        continue
                    zoneIdx = int(args[1])
                    minX = float(args[2])
                    maxX = float(args[3])
                    minY = float(args[4])
                    maxY = float(args[5])
                    minZ = float(args[6])
                    maxZ = float(args[7])
                    name = 'mpdBox' + str(zoneIdx)
                    self.addBoundBox(name, minX, maxX, minY, maxY, minZ, maxZ)

                elif (args[0] == 'chirpComnCfg'):
                    if (len(args) < 8):
                        print("Error: chirpComnCfg had fewer arguments than expected")
                        continue
                    try:
                        self.chirpComnCfg['DigOutputSampRate'] = int(args[1])
                        self.chirpComnCfg['DigOutputBitsSel'] = int(args[2])
                        self.chirpComnCfg['DfeFirSel'] = int(args[3])
                        self.chirpComnCfg['NumOfAdcSamples'] = int(args[4])
                        self.chirpComnCfg['ChirpTxMimoPatSel'] = int(args[5])
                        self.chirpComnCfg['ChirpRampEndTime'] = 10 * float(args[6])
                        self.chirpComnCfg['ChirpRxHpfSel'] = int(args[7])
                    except Exception as e:
                        print(e)

                elif (args[0] == 'chirpTimingCfg'):
                    if (len(args) < 6):
                        print("Error: chirpTimingCfg had fewer arguments than expected")
                        continue
                    self.chirpTimingCfg['ChirpIdleTime'] = 10.0 * float(args[1])
                    self.chirpTimingCfg['ChirpAdcSkipSamples'] = int(args[2]) << 10
                    self.chirpTimingCfg['ChirpTxStartTime'] = 10.0 * float(args[3])
                    self.chirpTimingCfg['ChirpRfFreqSlope'] = float(args[4])
                    self.chirpTimingCfg['ChirpRfFreqStart'] = float(args[5])
                elif (args[0] == 'clusterCfg'):
                    if (len(args) < 4):
                        print("Error: clusterCfg had fewer arguments than expected")
                        continue
                    self.profile['enabled'] = float(args[1])
                    self.profile['maxDistance'] = float(args[2])
                    self.profile['minPoints'] = float(args[3])

                # This is specifically guiMonitor for 60Lo, this parsing will break the gui when an SDK 3 config is sent
                elif (args[0] == 'guiMonitor'):
                    if (self.deviceType.currentText() in DEVICE_LIST[2]):
                        if (len(args) < 12):
                            print("Error: guiMonitor had fewer arguments than expected")
                            continue
                    self.guiMonitor['pointCloud'] = int(args[1])
                    self.guiMonitor['rangeProfile'] = int(args[2])
                    self.guiMonitor['NoiseProfile'] = int(args[3])
                    self.guiMonitor['rangeAzimuthHeatMap'] = int(args[4])
                    self.guiMonitor['rangeDopplerHeatMap'] = int(args[5])
                    self.guiMonitor['statsInfo'] = int(args[6])

            counter += 1

        self.rangeRes = (3e8 * (100 / self.chirpComnCfg['DigOutputSampRate']) * 1e6) / (
                    2 * self.chirpTimingCfg['ChirpRfFreqSlope'] * 1e12 * self.chirpComnCfg['NumOfAdcSamples'])
        self.rangeAxisVals = np.arange(0, self.chirpComnCfg['NumOfAdcSamples'] / 2 * self.rangeRes, self.rangeRes)
        print(self.guiMonitor['rangeProfile'])

        # Update sensor position
        self.az_tilt.setText(str(self.profile['az_tilt']))
        self.elev_tilt.setText(str(self.profile['elev_tilt']))
        self.s_height.setText(str(self.profile['sensorHeight']))
        self.onChangeSensorPosition()

    def retcfg():
        global cfg_parse
        return cfg_parse

    def sendCfg(self):
        try:
            if (self.configType.currentText() != "Replay"):
                self.parser.sendCfg(self.cfg)
                self.configSent = 1
                self.parseTimer.start(int(self.frameTime))  # need this line
                self.PlottingStarted = True
                self.checkRecordingStatus()

        except Exception as e:
            print(e)
            print('No cfg file selected!')

    def startApp(self):
        self.configSent = 1
        self.parseTimer.start(int(self.frameTime))  # need this line
        self.PlottingStarted = True
        self.checkRecordingStatus()

    def parseData(self):
        if self.connectCheck: #start it only when device is connected
            self.uart_thread.start(priority=QThread.HighestPriority)

    def replayData(self):
        if self.connectCheck==False:  #start it only when connectCheck is false, meaning we are not connected to the device
            self.replay_thread.start(priority=QThread.HighestPriority)

    def whoVisible(self):
        if (self.threeD):
            self.threeD = 0
        else:
            self.threeD = 1

# changed the '\' to '/' to suppress warnings
    def resetDevice(self):
        os.system('utils/StudiolinkCLI_29xx.exe reset 0')

    def exitApp(self):
        print('Exiting Application')
        sys.exit()


if __name__ == '__main__':
    if (compileGui):
        # appctxt = ApplicationContext()
        app = QApplication(sys.argv)
        screen = app.primaryScreen()
        size = screen.size()
        main = Window(size=size)
        main.show()
        # exit_code = appctxt.app.exec_()
        sys.exit(app.exec_())
    else:
        app = QApplication(sys.argv)
        screen = app.primaryScreen()
        size = screen.size()
        main = Window(size=size)
        main.show()
        sys.exit(app.exec())
