% -----------------------------------------------------------------------
% This is the Matlab visualizer for the AWRL1432 devices
% This version is tested with the appimage provided in the 'prebuiltBinaries' folder
%
% As this is a pre-production tool, you may experience bugs, missing/incomplete documentation and other issues.
% Please reach out to TI with feedback on any issues you encounter.
% 
% -----------------------------------------------------------------------

clear, clc;
close(findall(0, 'type', 'figure'))
cd(fileparts(which(mfilename)))

% GUI version
guiVersion = 'v1.0.0';

% Get the GUI folder
GUI_PATH = preparePath();
fprintf('GUI Path: %s\n', GUI_PATH);

% The default paths required
fHistSaveFolder   = 'fHistFiles1432';
chirpConfigFolder = 'chirpConfigs6432';
settingsFilePath  = 'utilityFiles\settings1432.txt';

% fHist file name
fhistFileName     = 'fHistRT'; % Do not include the file number (_0000, _0001, etc.) at the end
fileLoop = 0;
fileFrameSize = 1000;

% Parking Assist Demo: {true | 'false};
parkingAssistDemo = true;

% Live Recording: {true | 'false};
liveRecording = true;
saveHistoryData = true;

dialogueAnswer = questdlg('Live Recording or Playback?', ...
	'Mode', ...
	'Live Recording','Live Display','Playback','Playback');
% Handle response
switch dialogueAnswer
    case {'Live Recording', 'Live Display'}
        liveRecording = true;
        
        % Ask user for a number.
        defaultValue = -1;
        titleBar = 'Frame Count';
        userPrompt = 'Enter desired frame count (enter -1 if running indefinitely)';
        userInput = inputdlg(userPrompt, titleBar, 1, {num2str(defaultValue)});
        if isempty(userInput),return,end % Bail out if they clicked Cancel.
        % Round to nearest integer in case they entered a floating point number.
        integerValue = round(str2double(cell2mat(userInput)));
        % Check for a valid integer.
        if isnan(integerValue)
            % They didn't enter a number.  
            % They clicked Cancel, or entered a character, symbols, or something else not allowed.
            integerValue = defaultValue;
            message = sprintf('I said it had to be an integer.\nI will use %d and continue.', integerValue);
            uiwait(warndlg(message));
        end
        frameLim = integerValue;
        
        if strcmp(dialogueAnswer, 'Live Display')
            saveHistoryData = false;
        end

    case 'Playback'
        liveRecording = false;
        frameLim = -1;
end

% Show video: {true | false};
showVideo = false; % Show/save camera video

% Screen Capture: {true | 'false};
screenCapture = false; % Available only when liveRecording = false (creates some latency)

% Use a recorded video in playback mode
if(liveRecording == false)
    
    % Open file browser and store the selected file path
    [fileName, filePath] = uigetfile('*.*', 'Select a .mat file');
    
    [cfgFileName, cfgFilePath] = uigetfile('*.*', 'Select a .cfg file');
    
    % Check if a file was selected
    if isequal(fileName, 0)
        disp('User selected Cancel')
    else
        matlabFileName = fullfile(filePath, fileName);
    end
   
    % Check if a cfg file was selected
    if isequal(fileName, 0)
        disp('User selected Cancel')
    else
        cfgFileName = fullfile(cfgFilePath, cfgFileName);
    end
    
    chirpConfigurationFileName = cfgFileName;

    if(showVideo == true)
        tvTestVideoFile = '[Absolute_Path]\videoFile.mp4';
        videoDelay = 0; % (+) if videos is ahead
    end
end

% Color map for variable persistence point cloud
pcColorMap = zeros(32,3);
for kk=0:31
    pcColorMap(kk+1,:) = 0.5 * [kk/32 kk/32 kk/32];
end

% Benchmark Analysis: {true | 'false};
benchmarkAnalysis = false;

% UART speeds
controlPortBaudrate = 115200;
dataPortBaudrate    = 115200;

% Colors
tColors='bgcm';
mColors=[[0 0 0]; [0.5 0.5 0.5]];

% Tracking State Vector Type: {'2DA' | '3DA'};
trackingStateVectorType = '2DA';

% Scene Run choice: {'PerfTestArea'};
sceneRun = 'PerfTestArea';

% Label Offset, in m
labelOffset = 0.2;

% Use a webcam in live recording mode
if (showVideo == true) && (liveRecording == true)
    camlist = webcamlist;
    if isempty(camlist)
        disp('Warning: no camera found, video show mode is disabled in live streaming mode');
        showVideo = false;
    end
end

% TLV types
MMWDEMO_OUTPUT_EXT_MSG_DETECTED_POINTS 					= 301;
MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR              = 302;
MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MINOR              = 303;
MMWDEMO_OUTPUT_EXT_MSG_RANGE_AZIMUT_HEAT_MAP_MAJOR      = 304;
MMWDEMO_OUTPUT_EXT_MSG_RANGE_AZIMUT_HEAT_MAP_MINOR      = 305;
MMWDEMO_OUTPUT_EXT_MSG_STATS                            = 306;
MMWDEMO_OUTPUT_EXT_MSG_PRESENCE_INFO                    = 307;
MMWDEMO_OUTPUT_EXT_MSG_TARGET_LIST                      = 308;
MMWDEMO_OUTPUT_EXT_MSG_TARGET_INDEX                     = 309;
MMWDEMO_OUTPUT_EXT_MSG_RADAR_CUBE_MAJOR                 = 312;
MMWDEMO_OUTPUT_EXT_MSG_RADAR_CUBE_MINOR                 = 313;
MMWDEMO_OUTPUT_EXT_MSG_POINT_CLOUD_INDICES              = 314;
MMWDEMO_OUTPUT_EXT_MSG_ENHANCED_PRESENCE_INDICATION     = 315;
MMWDEMO_OUTPUT_EXT_MSG_ADC_SAMPLES                      = 316;
MMWDEMO_OUTPUT_EXT_MSG_RX_CHAN_COMPENSATION_INFO        = 318;
MMWDEMO_OUTPUT_EXT_STATS_MSG_BSD = 1034;
MMWDEMO_OUTPUT_EXT_MSG_TARGET_LIST_2D_BSD = 1035;

MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_FLOAT                = 1;
MMWDEMO_OUTPUT_MSG_RANGE_PROFILE                        = 2;
MMWDEMO_OUTPUT_MSG_NOISE_PROFILE                        = 3;
MMWDEMO_OUTPUT_MSG_AZIMUT_STATIC_HEAT_MAP               = 4;
MMWDEMO_OUTPUT_MSG_RANGE_DOPPLER_HEAT_MAP               = 5;
MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO_FLOAT      = 7;
MMWDEMO_OUTPUT_MSG_AZIMUT_ELEVATION_STATIC_HEAT_MAP     = 8;
MMWDEMO_OUTPUT_MSG_TEMPERATURE_STATS                    = 9;

% Point cloud types
PC_MAJOR = 0;
PC_MINOR = 1;

if(liveRecording == true)
    % Configuration Parameters
    settingsFileName = [GUI_PATH '\' settingsFilePath];
    fhistFilePath = [GUI_PATH '\' fHistSaveFolder];
    
    % Open the config dialog 
    [controlSerialPort, dataSerialPort, chirpConfigurationFileName, loadCfg, showVideo, vidSrcId] = configDialog(settingsFileName,showVideo,GUI_PATH);

    % Update the settings
    chirpConfigurationFileNameToWrite = chirpConfigurationFileName;
    [configPathName,configFileName,configFileExt] = fileparts(chirpConfigurationFileNameToWrite);
    writeSettings(settingsFileName, configPathName, [configFileName configFileExt], controlSerialPort, dataSerialPort);
end

% Use a webcam in live recording mode
if (showVideo == true) && (liveRecording == true)
    % Connect the webcam and configure the resolution
    vidDeviceInfo = imaqhwinfo('winvideo',vidSrcId);
    resIdx = find(contains(vidDeviceInfo.SupportedFormats,'1280x720'));
    if ~isempty(resIdx)
        % Set to 1280x720 if available
        vidSource = videoinput('winvideo', vidSrcId,vidDeviceInfo.SupportedFormats{resIdx(1)});
    else
        % Set the default resolution
        vidSource = videoinput('winvideo', vidSrcId);
    end
end

% Read Chirp Configuration file
cliCfg = readCfg(chirpConfigurationFileName);
Params = parseCfg6432(cliCfg);

% Tracker enabled
if isfield(Params,'trackingCfg')
    trackerEnabled = Params.trackingCfg(1);
else
    trackerEnabled = 0;
end

% Is Rx channel compensation enabled
if isfield(Params,'measureRangeBiasAndRxChanPhase')
    rxChainCompensationEnabled = Params.measureRangeBiasAndRxChanPhase.enabled;
else
    rxChainCompensationEnabled = 0;
end

    
% Check the motion mode for tracker
enableMajorMotion = Params.sigProcChainCfg.enableMajorMotion;
enableMinorMotion = Params.sigProcChainCfg.enableMinorMotion;
if (trackerEnabled == 1)
    trkStatus = asserterrordlg(enableMajorMotion == 1, 'Major motion must be enabled for the tracker!');
    if trkStatus == 0
        closeAllGuiWindows();
        return;
    end
end

% Check the availability of all the tracker parameters
if (trackerEnabled == 1)
    requiredTrackerCommands = {'boundaryBox', 'sensorPosition', 'staticBoundaryBox', 'gatingParam', 'stateParam', 'allocationParam', 'maxAcceleration', 'trackingCfg', 'presenceBoundaryBox'};
    trkCommandStatus = isfield(Params,requiredTrackerCommands);
    if any(trkCommandStatus == 0)
        missingTrkCommands = requiredTrackerCommands(trkCommandStatus == 0);
        errorMsg = sprintf('%s\n', 'Following commands are missing to run the tracker!');
        errorMsg = [errorMsg sprintf(repmat('  %s\n',1,length(missingTrkCommands)), missingTrkCommands{:})];
        asserterrordlg(0, errorMsg);
        closeAllGuiWindows();
        return;
    else
        maxNumTracks = Params.trackingCfg(4);
    end
end

% Parse tracking vector type
switch(trackingStateVectorType)
    case '3DA'
        %3 dimensions, 9 states, 4 measurments
        dSize = 3; sSize = 9; mSize = 4;
    case '2DA'
        %2 dimensions, 6 states, 3 measurments
        dSize = 2; sSize = 6; mSize = 3;
    otherwise
        disp('Error: state vector type is not supported');
        return;
end

% Setup tracking scene
if(strcmp(sceneRun,'PerfTestArea'))
    if isfield(Params,'sensorPosition')
        scene.elevationTilt = Params.sensorPosition.elevationTilt*pi/180;
        scene.azimuthTilt = Params.sensorPosition.azimuthTilt*pi/180;
        scene.sensorPos = [Params.sensorPosition.xOffset Params.sensorPosition.yOffset Params.sensorPosition.zOffset];
    else
        scene.elevationTilt = 0*pi/180; % (-) if upside, (+) if downside
        scene.azimuthTilt = 0*pi/180; % (+) if right, (-) if left
        scene.sensorPos = [0 0 2]; %x, y, and z of sensor
    end

    scene.numberOfBoundaryBoxes = 1; % This is fixed for the demo
    if isfield(Params,'boundaryBox')
        scene.boundaryBox(1,:) = Params.boundaryBox;
    elseif isfield(Params,'mpdBoundaryBox')
        % Set the edges of each presence boundary box
        scene.boundaryBox(1,:) = [[min(Params.mpdBoundaryBox.xMin) max(Params.mpdBoundaryBox.xMax)] ...
            [min(Params.mpdBoundaryBox.yMin) max(Params.mpdBoundaryBox.yMax)] ...
            [min(Params.mpdBoundaryBox.zMin) max(Params.mpdBoundaryBox.zMax)]];
    else
  %      scene.boundaryBox(1,:) = [[-3.5 3.5] [0 9] [-0.5 3]]; %xmin,xmax, ymin,ymax, zmin,zmax
         scene.boundaryBox(1,:) = [[-25 25] [0 50]]; %xmin,xmax, ymin,ymax
    end
    
 %   scene.boundaryBox(1,:) = [[-100 100] [0 120]];
    scene.maxPos = scene.boundaryBox(1,:) + [[-0.5 0.5] [0 0.5]]; %xmin,xmax, ymin,ymax, 
    
    if (trackerEnabled == 1)
        scene.numberOfStaticBoxes = 1;
        scene.staticBox(1,:) = Params.staticBoundaryBox;

        scene.numberOfTargetBoxes = 1;
        scene.targetBox(1,:) =  scene.staticBox(1,:);
    end
    

    if (trackerEnabled == 0)
        if isfield(Params,'mpdBoundaryBox')
            scene.numberOfZoneBoxes = Params.mpdBoundaryBox.numBoxes;
            scene.zoneBox = zeros(scene.numberOfZoneBoxes,6);
            for n=1:scene.numberOfZoneBoxes
                scene.zoneBox(n,:) = [[Params.mpdBoundaryBox.xMin(n) Params.mpdBoundaryBox.xMax(n)] ...
                    [Params.mpdBoundaryBox.yMin(n) Params.mpdBoundaryBox.yMax(n)] ...
                    [Params.mpdBoundaryBox.zMin(n) Params.mpdBoundaryBox.zMax(n)]];
            end
        else
            scene.numberOfZoneBoxes = 1;
            scene.zoneBox(1,:) = scene.boundaryBox(1,:);
        end
    end
    
end

% Rotation parameters
azimuthTilt = scene.azimuthTilt;
elevationTilt = scene.elevationTilt;
scene.RotZ_TW = [cos(azimuthTilt) sin(azimuthTilt) 0; -sin(azimuthTilt) cos(azimuthTilt) 0; 0 0 1];
scene.RotX_TW = [1 0 0; 0 cos(elevationTilt) sin(elevationTilt); 0 -sin(elevationTilt) cos(elevationTilt)];

% Sensor parameters
sensor.rangeMax = Params.dataPath.rangeResolutionMeters*Params.dataPath.numRangeBins;
sensor.rangeMin = 1;
sensor.azimFoV = 140*pi/180; %+/-70 degree FOV in azimuth direction
sensor.elevFoV = 60*pi/180; %+/-30 degree FOV in elevation direction
sensor.framePeriod = Params.frameCfg.framePeriodicity; %in ms
sensor.rangeResolution = Params.dataPath.rangeResolutionMeters;
sensor.maxRadialVelocity = Params.dataPath.dopplerResolutionMps*Params.frameCfg.numLoops/2;
sensor.radialVelocityResolution = Params.dataPath.dopplerResolutionMps;
sensor.azim = linspace(-sensor.azimFoV/2, sensor.azimFoV/2, 128);
sensor.elev = linspace(-sensor.elevFoV/2, sensor.elevFoV/2, 128);

% Processing time budget
activeChirpingTimeInUsec = (Params.profileCfg.rampEndTime + mean(Params.profileCfg.idleTime)) * Params.dataPath.numTxAnt * Params.frameCfg.numLoops;
phyProcBudgetInUsec = Params.frameCfg.framePeriodicity * 1000 - activeChirpingTimeInUsec;

% Display sensor power information
displaySensorPowerInfo = false;

% Display sensor ego motion information
displaySensorEgoMotionInfo = true;

% Target List TLV object consists of an array of targets.
% Each target has a structure define below
targetStruct = struct(...
        'tid',              {'uint32', 4}, ... % Track ID
        'posX',             {'float', 4}, ...   % Target position in X dimension, m
        'posY',             {'float', 4}, ...   % Target position in Y dimension, m
        'velX',             {'float', 4}, ...   % Target velocity in X dimension, m/s
        'velY',             {'float', 4}, ...   % Target velocity in Y dimension, m/s
        'accX',             {'float', 4}, ...   % Target acceleration in X dimension, m/s2
        'accY',             {'float', 4}, ...   % Target acceleration in Y dimension, m/s
        'EC',               {'float', 9*4}, ...% Tracking error covariance matrix, [4x4], in range/angle/doppler coordinates
        'G',                {'float', 4}, ...   % Gating function gain
        'confidence',       {'float', 4});      % Confidence level
targetLengthInBytes = lengthFromStruct(targetStruct);
indexLengthInBytes = 1;


% ************************************************************************
% Desktop setup
% We create custom group, and add tiling figures into that group
figHandle = figure('Name', 'Visualizer', 'tag', 'mainFigure');
clf(figHandle);
set(figHandle, 'WindowStyle','normal');
set(figHandle, 'WindowState','maximized');
set(figHandle,'Name',['Texas Instruments - AWRL1432 BSD Demo Visualization ' guiVersion],'NumberTitle','off')    
pause(0.1);


% Resulted tiling structure is:
%     (0)
%     |1|  |2    |  |3 |4 |   -> |Statistics | |Point Cloud   | |Heatmaps       |
%     |5|  |     |  |6 |7 |      |Chirp Cfg  | |              | |Range Profiles |
% (0) |8|  |9 |10|  |11   |      |Control    | |Cumulative PC | |Ground Truth   |
figurePairs = {'Statistics',               1; ...
    'Point Cloud',              2; ...
    'Chirp Configuration',      4; ...
    % 'Heatmap (Major)',          11; ...
    %'Cumulative Cloud', 10; ...
    %'Cumulative Doppler', 10; ...
    % 'Range Profile (Major)',    3; ...
    %                    'Heatmap (Minor)',          10; ...
    %                    'Cumulative Cloud (Minor)', 10; ...
    %                    'Range Profile (Minor)',    10; ...
    'Control',                  5 ...
    };

diamond_x= [0, 0.5, 0, -0.5, 0, inf]' * 1*4;
diamond_y = [0.5, 0, -0.5, 0, 0.5, inf]' * 1*4;
diamond_ydoppler = [0.5, 0, -0.5, 0, 0.5, inf]' * 3;

    
% Parking Assist demo, BSD demo
if (parkingAssistDemo == 1)
    figurePairs = [figurePairs; {'Range Doppler', 3}];
    % figurePairs = [figurePairs; {'Var Persistence', 9}];
end
% Add ground truth window to the end
% figurePairs = [figurePairs; {'Ground Truth', 11}];

% Get the figure tiles information
figureTitles = figurePairs(:,1).';
figureTiles = cell2mat(figurePairs(:,2).');
numFigures = size(figureTitles, 2);
hFigure = zeros(1,numFigures);
hStatGlobal = [];

% Tabs: [left, bottom, width, height]
hTabGroup(1) = uitabgroup(figHandle, 'Position', [0.0 0.4 0.14 0.6]);
hTabGroup(2) = uitabgroup(figHandle, 'Position', [0.14 0.1 0.43 0.9]);


hTabGroup(3) = uitabgroup(figHandle, 'Position', [0.57 0.1 0.43 0.9]);


hTabGroup(4) = uitabgroup(figHandle, 'Position', [0.0 0.1 0.14 0.3]);


hTabGroup(5) = uitabgroup(figHandle, 'Position', [0.0 0.0 0.14 0.1]);

% Store the figure handles
hFig = cell(numFigures,1);
exitFiguresPressed = 0;

% Figure visualization flags
enableRangeProfileMajor = enableMajorMotion & Params.guiMonitor.rangeProfileMajor;
enableRangeProfileMinor = enableMinorMotion & Params.guiMonitor.rangeProfileMinor;
enableHeatMapMajor      = enableMajorMotion & Params.guiMonitor.heatMapMajor;
enableHeatMapMinor      = enableMinorMotion & Params.guiMonitor.heatMapMinor;

% Create figures
for iFig = 1:numFigures
    hFigure(iFig) = uitab(hTabGroup(figureTiles(iFig)), 'Title', figureTitles{iFig});
    ax = axes('parent', hFigure(iFig));
    gca = ax;
    hFig{iFig} = ax;

    if(strcmp(figureTitles{iFig},'Point Cloud'))
        xlabel('X, m');
        ylabel('Y, m');
        axis equal; 
        axis(scene.maxPos);
        axis manual; 
        view(0,90);
        

        hold on;

        for n=1:scene.numberOfBoundaryBoxes
            box = scene.boundaryBox(n,:);
%            plotCube(gca, box, 'g','-');
        end

    
        grid on;
        grid minor;
        
        % Set control panels
        hCbCloudEnabled = uicontrol(hFigure(iFig),'Style', 'checkbox', 'String', 'Point Cloud','FontSize', 10,...
            'Units', 'normalized','Position', [0.02 0.95 0.2 0.04],'Value',1);

        trackingXYAx = gca;
    end
    
    if(strcmp(figureTitles{iFig},'Chirp Configuration'))
        set(gca, 'visible', 'off');
        tablePosition = [0.01 0.01 0.99 0.99];
        h = displayChirpParams(hFigure(iFig), Params, tablePosition);
    end

    if(strcmp(figureTitles{iFig},'Statistics'))     
        set(gca, 'visible', 'off');

        hStatGlobal(1) = text(0, 0.95, 'Frame: 0 (0)', 'FontSize',8);
        
        if (trackerEnabled == 1)
            hStatGlobal(2) = text(0, 0.9, 'Detection Points: 0 (0)','FontSize',8);
            hStatGlobal(3) = text(0, 0.8, 'Target Count: 0 (0)','FontSize',8);
        end
        
           
        
        hStatGlobal(4) = text(0, 0.7, 'Rx Buffer, bytes: 0 (0)','FontSize',8);
        hStatGlobal(5) = text(0, 0.65, 'CPU, ms: 0 (0)','FontSize',8);
        hStatGlobal(6) = text(0, 0.6, 'UART Tx, ms: 0 (0)','FontSize',8);
        hStatGlobal(7) = text(0, 0.55, 'Device Load, %%: 00.0 (00.0)','FontSize',8);
        
        hStatGlobal(8) = text(0, 0.45, 'UART Rx, ms: 0 (0)','FontSize',8);
        hStatGlobal(9) = text(0, 0.4, 'GUI, ms: 0 (0)','FontSize',8);
        hStatGlobal(10) = text(0, 0.35, 'Host Load, %%: 00.0 (00.0)','FontSize',8);
        
        hStatGlobal(11) = text(0, 0.25, 'Temp RFE, C: 0 (0)','FontSize',8);
        hStatGlobal(12) = text(0, 0.2, 'Temp DIG, C: 0 (0)','FontSize',8);

        hStatGlobal(13) = text(0, 0.1, 'Power, mW: 0 (0)','FontSize',8);

        hStatGlobal(14) = text(0, 0.05, 'Vs, miles/h: 0 (0)','FontSize',8);
        hStatGlobal(15) = text(0, 0.0, 'Alpha, deg: 0 (0)','FontSize',8);
        hStatGlobal(16) = text(0, -0.05, ' ','FontSize',8);
    end

%     if(strcmp(figureTitles{iFig},'ADC Data'))
%         adcSamplesAxis = 1:Params.profileCfg.numAdcSamples;
%         numVirtualAnt = Params.dataPath.numTxAnt*Params.dataPath.numRxAnt;
% %         hPlotAdcSamples = plot(adcSamplesAxis,zeros(numVirtualAnt,length(adcSamplesAxis)), 'LineWidth',1);
%         legend('Ch1', 'Ch2', 'Ch3', 'Ch4', 'Ch5', 'Ch6');
%         xlabel('ADC Samples');
%         set(gca, 'XLimSpec', 'Tight');
%         grid on
%     end
    
%     if(strcmp(figureTitles{iFig},'Heatmap (Major)'))
%         if enableHeatMapMajor == 0
%             configureDisabledWindow(gca);
%         else
%             hMapMajorAx = createHeatmapFigure(gca,...
%                 Params.dataPath.azimuthFftSize,...
%                 Params.dataPath.numValidRangeBins,...
%                 Params.dataPath.rangeIdxToMeters,...
%                 (Params.dataPath.numValidRangeBins-1) * Params.dataPath.rangeIdxToMeters * (Params.dataPath.azimuthFftSize-2)/Params.dataPath.azimuthFftSize,...
%                 (Params.dataPath.numValidRangeBins-1) * Params.dataPath.rangeIdxToMeters);
% 
%             axis(scene.maxPos(1:4));
%         end
%     end

%     if(strcmp(figureTitles{iFig},'Cumulative Cloud'))
%         if enableMajorMotion == 0
%             configureDisabledWindow(gca);
%         else
%             hPbClearCloudMajor = uicontrol(hFigure(iFig),'Style', 'pushbutton', 'String', 'Clear',...
%                 'Position', [10 10 50 20],'Callback', @clearCloudPressFcn);
%             setappdata(hPbClearCloudMajor, 'ax', gca);
%             axis equal;
%             xlabel('X, m');
%             ylabel('Y, m');
%             grid('on');
%             if(dSize == 3)
%                 zlabel('Z, m');
%                 axis(scene.maxPos);
%                 view([0,90]);
%             else
%                 axis([scene.maxPos(1:4) [-2 2]]);
%                 zlabel('Doppler, m/s');
%                 view(2);
%             end
%             hold on;
%             cumCloudMajorAx = gca;
%         end
%     end

%     if(strcmp(figureTitles{iFig},'Var Persistence'))
% %         cumCloudVarPersistAx = gca;
% 
%         hPointCloudPlot = zeros(32,1);
%         hPointCloudPlotInd = 1;
%         for kk=1:32
% %             hPointCloudPlot(kk) = plot(cumCloudVarPersistAx,0,0,'.b');
% %             hold on;
% %             set(hPointCloudPlot(kk),'XData', [], 'YData',[]);
%         end
% 
% %         axis equal;
% %         xlabel('X, m');
% %         ylabel('Y, m');
% %         grid('on');
% %         axis(scene.maxPos(1:4));        
% %         hold on;
% 
% %         hTabGroup(figureTiles(iFig)).SelectedTab = hFigure(iFig);
%     end

%     if(strcmp(figureTitles{iFig},'Cumulative Doppler'))
% 		hPbClearCumlCloudDoppler = uicontrol(hFigure(iFig),'Style', 'pushbutton', 'String', 'Clear',...
%         'Position', [10 10 50 20],'Callback', @clearCloudPressFcn);
%         setappdata(hPbClearCumlCloudDoppler, 'ax', gca);
%         if enableMajorMotion == 0
%             configureDisabledWindow(gca);
%         else
%             axis equal;
%             xlabel('Range, m');
%             ylabel('Doppler, m/s');
%             grid('on');
% 			
%             hold on;
%             cumDopplerMajorAx = gca;
%         end
%     end
    
    if(strcmp(figureTitles{iFig},'Range Doppler'))
%         hPbClearCloudDoppler = uicontrol(hFigure(iFig),'Style', 'pushbutton', 'String', 'Clear',...
%             'Position', [10 10 50 20],'Callback', @clearCloudPressFcn);
%         setappdata(hPbClearCloudDoppler, 'ax', gca);
        cumCloudDopplerAx = gca;

        hRngDopPlotNumPersistFrms = 1;
        hRngDopPlot = gobjects(hRngDopPlotNumPersistFrms,1);
        hRngDopPlotInd = 1;
        for kk=1:hRngDopPlotNumPersistFrms
            hRngDopPlot(kk) = plot(cumCloudDopplerAx,0,0,'.k');
            hold on;
            set(hRngDopPlot(kk),'XData', [], 'YData',[]);
        end

        hRngDopTrk(kk) = plot(cumCloudDopplerAx,0,0,'.k');
        
        %axis equal;
        xlabel('Range, m');
        ylabel('Doppler, m/s');
        grid('on');
        axis([scene.maxPos(3:4) [-40 40]]);
        axis manual;
        hold on;
        hTabGroup(figureTiles(iFig)).SelectedTab = hFigure(iFig);
        trackingRDAx = gca;
    end

    if(strcmp(figureTitles{iFig},'Range Profile (Major)'))
        if enableRangeProfileMajor == 0
            configureDisabledWindow(gca);
        else
            rangeAxis = Params.dataPath.rangeIdxToMeters*(0:Params.dataPath.numValidRangeBins-1);
            hPlotRrangeProfileMajor = plot(rangeAxis,zeros(1,length(rangeAxis)), 'Color','k','LineWidth',1);
            rngProfileMajorLim = [0 1];
            ylim(gca,rngProfileMajorLim);
            xlabel('Range, m');
            ylabel('dB');
            set(gca, 'XLimSpec', 'Tight');
            grid on
            rangeProfileMajorAx = gca;
        end
    end
    
    if(strcmp(figureTitles{iFig},'Control'))
        set(gca, 'visible', 'off');
        
        hRbPause = uicontrol(hFigure(iFig),'Style','radio','String','Pause','FontSize', 9,...
            'Units', 'normalized', 'Position',[0.1 0.1 0.3 0.2],'Value',0);
        hPbExit = uicontrol(hFigure(iFig),'Style', 'pushbutton', 'String', 'Exit','FontSize', 8,...
            'Units', 'normalized','Position', [0.6 0.1 0.2 0.2],'Callback', @exitPressFcn);
        setappdata(hPbExit, 'exitKeyPressed', 0);
    end
end

% Rx channel compensation window
if (rxChainCompensationEnabled == 1)
    figHandlePos = figHandle.Position;
    RxChanCompFigPos = [figHandlePos(3)-1000  figHandlePos(4)-75 1000 75];
    RxChanCompFig = uifigure('Name','RX Compensation','Position',RxChanCompFigPos,'WindowStyle','alwaysontop');
    hTextRxChanComp = uitextarea(RxChanCompFig,'Position',[0 0 RxChanCompFigPos(3) RxChanCompFigPos(4)]);
    set(hTextRxChanComp,'FontSize',14);
    hCopyBtn = uibutton(RxChanCompFig,...
                        'Text', 'Copy',...
                        'Position', [1000-120 10 100 22],...
                        'ButtonPushedFcn', @(hCopyBtn,event) rxChCompCopyToClipboard(hTextRxChanComp));
end

pause(1);

if (showVideo == true) && (liveRecording == false)
    videoFramePeriod = sensor.framePeriod;
    if exist(tvTestVideoFile, 'file' )
        vidObjRd = VideoReader(tvTestVideoFile);
        vidObjRd.CurrentTime = 0;
        videoFrameDelayNum = round(videoDelay*1000/videoFramePeriod);
    end
end

if (showVideo == true) && (liveRecording == true)
    % Display the video preview. Make the size of the image
    % match the dimensions of the video frames.
    vidRes = vidSource.VideoResolution;
    nBands = vidSource.NumberOfBands;
    hImage = imshow(zeros(vidRes(2), vidRes(1), nBands, 'uint8'),'InitialMagnification', 'fit','Border','tight','Parent',groundTruthAx);
    
    % Logging settings
    if ~exist(fhistFilePath,'dir')
        if mkdir(fhistFilePath)
        else
            error(strcat('cannot created folder', fhistFilePath, '!'));
        end
    end
    vidSource.LoggingMode = 'disk';
    vidSource.DiskLogger = VideoWriter(fullfile(fhistFilePath,'gTruthRaw_0000.mp4'), 'MPEG-4');
    vidSource.TriggerRepeat = Inf;
    vidSource.FramesPerTrigger = Inf;
    triggerconfig(vidSource, 'manual');

    % Display the video data in your GUI.
    preview(vidSource, hImage);
    start(vidSource);
    isVideoTriggered = false;
    colormap jet
end


% Frame history structure
frameStatStruct = struct('targetFrameNum', [], 'header', [], 'bytes', [], 'bytesAvailable', [], 'timestamp', 0, 'start', 0, 'packetRead', 0, ...
                     'numPoints', 0, 'pointCloud', [], 'posLocal', [], 'posWorld', [], ...
                     'numPointsMinor', 0, 'pointCloudMinor', [], 'posLocalMinor', [], 'posWorldMinor', [], ...
                     'rangeAzimuthHeatMap', [], 'rangeAzimuthHeatMapMinor', [], 'rngProfile', [], 'rngProfileMinor', [],...
                     'sensorTimingInfo', [], 'sensorTemperatureInfo', [], 'sensorPowerInfo', []);

frameStatCell = struct2cell(frameStatStruct);
frameStatNames = fieldnames(frameStatStruct);

if (trackerEnabled == 0)
if (~strcmp(motionDetectorRun, '[]'))
    if (strcmp(motionDetectorRun, 'PCMatlab'))
        frameStatStructMotion = struct('indexArray', [], 'indexArrayMinor', [], 'indexClusteredPts', [], 'indexClusteredPtsMinor', [], ...
            'motionTracker', [], 'motionStatePerZone', [], 'motionStatus', []);
    else
        if (motionBenchmarkMode == false)
            frameStatStructMotion = struct('motionStatePerZone', [], 'motionStatus', []);
        else
            frameStatStructMotion = struct('motionStatePerZone', [], 'motionStatus', [], 'motionStatePerZoneBenchmark', [], 'motionStatusBenchmark', []);
        end
    end
    frameStatCell = [frameStatCell; struct2cell(frameStatStructMotion)];
    frameStatNames = [frameStatNames; fieldnames(frameStatStructMotion)];
end
else
    if(strcmp(trackingStateVectorType, '3DA'))
        targetList = 'targetList3d';
    else
        targetList = 'targetList';
    end
    frameStatStructTracker = struct('numTargets', [], targetList, []);
    frameStatCell = [frameStatCell; struct2cell(frameStatStructTracker)];
    frameStatNames = [frameStatNames; fieldnames(frameStatStructTracker)];
    
    classifierField = 'classifierData';
    classifierFieldContent = struct('uDoppler', [], 'loEnv', [], 'upEnv', [], 'bwPwr', [], 'meanFreq', [], 'medFreq', [], 'sEntropy', [], 'tag', []);
    frameStatStructClassifier = struct(classifierField, classifierFieldContent);
    frameStatCell = [frameStatCell; struct2cell(frameStatStructClassifier)];
    frameStatNames = [frameStatNames; fieldnames(frameStatStructClassifier)];
end

highLevelCliCommands = {};

frameStatStruct = cell2struct(frameStatCell,frameStatNames);
fHist = repmat(frameStatStruct, 1, fileFrameSize);

% Tracker spesific history structure
if (trackerEnabled == 1)
    trackingHistStruct = struct('tid', 0, 'allocationTime', 0, 'tick', 0, 'posIndex', 0, 'histIndex', 0, ...
        'sHat', zeros(1000,sSize), 'ec', zeros(1000,mSize*mSize),'pos', zeros(1000,dSize), 'doppler', zeros(1000,1), ...
        'hMeshU', [], 'hMeshG', [], 'hLabel', [], 'cLabel', [], 'hPlotAssociatedPoints', [], 'hPlotTrack', [], 'hPlotCentroid', [], 'hPlotRangeDopp', [], 'hPlotUpdate', []);
    trackingHist = repmat(trackingHistStruct, 1, maxNumTracks);
end

if(liveRecording == true)
    syncPatternUINT64 = typecast(uint16([hex2dec('0102'),hex2dec('0304'),hex2dec('0506'),hex2dec('0708')]),'uint64');
    syncPatternUINT8 = typecast(uint16([hex2dec('0102'),hex2dec('0304'),hex2dec('0506'),hex2dec('0708')]),'uint8');
    
    frameHeaderStructType = struct(...
        'sync',             {'uint64', 8}, ... % See syncPatternUINT64 below
        'version',          {'uint32', 4}, ... % 
        'packetLength',     {'uint32', 4}, ... % In bytes, including header
        'platform',         {'uint32', 4}, ... %
        'frameNumber',      {'uint32', 4}, ... % Starting from 1
        'uartOverflowFrmCntr', {'uint32', 4}, ... % Counts frames when UART transfer time exceeds limit
        'numDetectObject',  {'uint32', 4}, ... % 
        'numTLVs' ,         {'uint32', 4}, ... % Number of TLVs in this frame
        'procOverflowFrmCntr', {'uint32', 4});    % Counts frames when procesing time exceeds limit

    tlvHeaderStruct = struct(...
        'type',                 {'uint32', 4}, ... % TLV object Type
        'length',               {'uint32', 4});    % TLV object Length, in bytes, including TLV header
    
    % Point Cloud TLV reporting unit for all reported points
    pointUintStruct = struct(...
        'xyzUnit',              {'float', 4}, ... % x/y/z in m
        'dopplerUnit',          {'float', 4}, ... % Doplper, in m/s
        'snrUnit',              {'float', 4}, ... % SNR, in dB
        'noiseUnit',            {'float', 4}, ... % noise, in dB
        'numDetPointsMajor',    {'uint16', 2}, ... % number of detected points in Major mode
        'numDetPointsMinor',    {'uint16', 2});    % number of detected points in Minor mode
    
    % Point Cloud TLV object consists of an array of points.
    % Each point has a structure defined below
    pointStructCartesian = struct(...
        'x',                    {'int16', 2}, ... % x in m
        'y',                    {'int16', 2}, ... % y in m
        'z',                    {'int16', 2}, ... % z in m
        'doppler',              {'int16', 2}, ... % Doplper, in m/s
        'snr',                  {'uint8', 1},...    % SNR ratio in 0.1dB
        'noise',                {'uint8', 1});    % type 0-major motion, 1-minor motion

    pointStructXYZ = struct(... 
        'x', {'float',4}, ...   % X 
        'y', {'float',4}, ...   % Y
        'z', {'float',4}, ...   % z
        'doppler', {'float',4}); %doppler 
    
    % Side info TLV 7 - MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO
    pointStructXYZ_sideinfo = struct(... 
        'snr', {'uint16',2}, ...   % SNR 
        'noise', {'uint16',2}); %Noise 
    
    frameHeaderLengthInBytes = lengthFromStruct(frameHeaderStructType);
    tlvHeaderLengthInBytes = lengthFromStruct(tlvHeaderStruct);
    pointLengthInBytes = lengthFromStruct(pointStructCartesian);
    pointUnitLengthInBytes = lengthFromStruct(pointUintStruct);
    pointStructXYZLengthinBytes = lengthFromStruct(pointStructXYZ);
    pointStructXYZ_sideinfo_LengthinBytes = lengthFromStruct(pointStructXYZ_sideinfo);
end

lostSync = 0;
gotHeader = 0;
bytesAvailableMax = 0;
cpuProcessingMax = 0;
uartTxMax = 0;
uartRxMax = 0;
guiProcessingMax = 0;
guiLoadMax = 0;
processingLoadMax = 0;
rfeTemperatureMax = 0;
digitalTemperatureMax = 0; 
sensorPowerMax = 0;
numTargetsMax = 0; 
numInputPointsMax = 0;

rngProfileMajor = [];
rngProfileMinor = [];
adcSamples = [];
sensorTimingInfo = [];
sensorTemperatureInfo = [];
sensorPowerInfo = [];

hPlotCloudHandleAllMajor = [];
hPlotCloudHandleAllMinor = [];
hPlotCloudHandleAll = [];

hTrackerHandle = [];
hPlotCloudHandleAssociatedMajor = [];
hPlotCloudHandleAssociatedMinor = [];
hPlotCloudHandleClusterMajor = [];
hPlotCloudHandleClusterMinor = [];
clusterHandleStruct = struct('hMesh', [], 'hCentroid', []);
hBoundaryBoxHandle = zeros(scene.numberOfBoundaryBoxes,2);
if (trackerEnabled == 1)
    hTargetBoxHandle = zeros(scene.numberOfTargetBoxes,1);
end


frameNum = 1;
targetFrameNum = 0;
numFramesTotal = 0;
fprintf('------------------\n');

pointCloud = single(zeros(5,0));
point3D_T = single(zeros(3,0));
point3D_W = single(zeros(3,0));
pointCloudType = single(zeros(1,0));

if (trackerEnabled == 1)
    activeTracks = zeros(1, maxNumTracks);
end

if(liveRecording == false)
    if(isfile(matlabFileName))
        load(matlabFileName,'fHist');
        disp(['Loading data from ', matlabFileName, ' ...']);
        fileFrameSize = size(fHist,2);
    else
        closeAllGuiWindows();
        return;
    end

    % create the video writer for the screen capture
    if(screenCapture == true)
        vidObjWr = VideoWriter(fullfile(fhistFilePath,'gTruth_0000.mp4'), 'MPEG-4');
        vidObjWr.FrameRate  = 1000/sensor.framePeriod;
        open(vidObjWr);
    end
end

if(liveRecording == true)
    % Configure data UART port
    if controlSerialPort ~= dataSerialPort
        hDataSerialPort = configureDataPort(dataSerialPort,dataPortBaudrate);
    end

    % Configure control UART port
    hControlSerialPort = configureControlPort(controlSerialPort,controlPortBaudrate);

    % Send Configuration Parameters to the device
    if loadCfg == 1       
        % Send CLI configuration
        fprintf('Sending configuration from %s file to Target EVM ...\n', chirpConfigurationFileName);
        for k=1:length(cliCfg)
            if isempty(strrep(strrep(cliCfg{k},char(9),''),char(32),''))
                continue;
            end
            if strcmp(cliCfg{k}(1),'%')
                continue;
            end
            
            if controlPortBaudrate > 115200
                writelineslow(hControlSerialPort, cliCfg{k});
            else
                writeline(hControlSerialPort, cliCfg{k});
            end
            fprintf('%s\n', cliCfg{k});

            if strcmp('baudRate',strtok(cliCfg{k},' '))
                [~, baudRate] = strtok(cliCfg{k},' ');
                set(hControlSerialPort, 'BaudRate', str2double(baudRate));
                controlPortBaudrate = str2double(baudRate);
                clear baudRate;
                pause(.5);
                continue;
            end

            for kk = 1:3
                cc = readline(hControlSerialPort);
                if contains(cc, 'Done')
                    fprintf('%s\n',cc);
                    break;
                elseif contains(cc, 'not recognized as a CLI command')
                    fprintf('%s\n',cc);
                elseif contains(cc, 'Debug:')
                    fprintf('%s\n',cc);
                elseif contains(cc, 'Error')
                    fprintf('%s\n',cc);
                    return;
                end
            end

        end
    else
        for k=1:length(cliCfg)
            if strcmp('baudRate',strtok(cliCfg{k},' '))
                [~, baudRate] = strtok(cliCfg{k},' ');
                set(hControlSerialPort, 'BaudRate', str2double(baudRate));
                controlPortBaudrate = str2double(baudRate);
                clear baudRate;
                break;
            end
        end
    end

    % Reconfigure control UART port as data UART port
    if controlSerialPort == dataSerialPort
        hDataSerialPort = reconfigureControlPort(hControlSerialPort);
    else
        delete(hControlSerialPort);
    end
end

if Params.adcDataSource.isSourceFromFile
    set(hDataSerialPort, 'Timeout', 600);
end

while(1)
    while(lostSync == 0)
        
        if(liveRecording == true)
            if (showVideo == true) && (isVideoTriggered == false)
                trigger(vidSource);
                isVideoTriggered = true;
            end

            frameStart = tic;
            fHist(frameNum).timestamp = frameStart;

            if(gotHeader == 0)
                % Read the header first
                [rxHeader, byteCount, outOfSyncBytes] = readFrameHeader(hDataSerialPort, frameHeaderLengthInBytes, syncPatternUINT8);
                gotHeader = 1;
            end

            % Double check the header size
            if(byteCount ~= frameHeaderLengthInBytes)
                reason = 'Header Size is wrong';
                lostSync = 1;
                break;
            end

            % Double check the sync pattern
            magicBytes = typecast(uint8(rxHeader(1:8)), 'uint64');
            if(magicBytes ~= syncPatternUINT64)
                reason = 'No SYNC pattern';
                lostSync = 1;
                break;
            end
            
            % Benchmark point
            if (benchmarkAnalysis == true)
                benchmarksDescrCurr = "Header read";
                benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
                fHist(frameNum).benchmarks(benchmarkCnt) = 1000*toc(frameStart);
                fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
            end

            % Header is read, start the frame timer
            fHist(frameNum).start = 1000*toc(frameStart);

            % Update the bytes available
            bytesAvailable = hDataSerialPort.NumBytesAvailable;
            if(bytesAvailable > bytesAvailableMax)
                bytesAvailableMax = bytesAvailable;
            end
            fHist(frameNum).bytesAvailable = bytesAvailable;
            
            % parse the header
            frameHeader = readToStruct(frameHeaderStructType, rxHeader);
            if(gotHeader == 1)
                if(frameHeader.frameNumber >= targetFrameNum)
                    % We have a valid header
                    targetFrameNum = frameHeader.frameNumber;
                    if outOfSyncBytes > 0
                        disp(['Found sync at frame ',num2str(targetFrameNum),'(',num2str(frameNum),'). ', 'Discarded out of sync bytes: ' num2str(outOfSyncBytes)]);
                    end
                    gotHeader = 0;
                else
                    reason = 'Old Frame';
                    gotHeader = 0;
                    lostSync = 1;
                    break;
                end
            end

            % Start processing the header
            fHist(frameNum).targetFrameNum = targetFrameNum;
            fHist(frameNum).header = frameHeader;

            dataLength = frameHeader.packetLength - frameHeaderLengthInBytes;

            fHist(frameNum).bytes = dataLength; 
            numInputPoints = 0;
            numInputPointsMajor = 0;
            numInputPointsMinor = 0;            
            rangeAzimuthHeatMapMajor = [];
            rangeAzimuthHeatMapMinor = [];
            rngProfileMajor = [];
            rngProfileMinor = [];
            adcSamples = [];
            sensorTimingInfo = [];
            sensorTemperatureInfo = [];
            sensorEgoMotionInfo = [];
            sensorPowerInfo = [];
            radarCubeMajor = [];
            radarCubeMinor = [];

            numTargets = 0;
            TID = zeros(1,numTargets);
            S = zeros(sSize, numTargets);
            EC = zeros(mSize*mSize, numTargets);
            G = zeros(1,numTargets);  
            Conf = zeros(1,numTargets);
            tPos = zeros(dSize,numTargets);
            mIndex = [];
            
            % Initialize the packet read time
            fHist(frameNum).packetRead = 1000*toc(frameStart) - fHist(frameNum).start;

            if(dataLength > 0)
                % Read all packet
                [rxData, byteCount] = readSerial(hDataSerialPort, double(dataLength), 'uint8');
                if(byteCount ~= double(dataLength))
                    reason = 'Data Size is wrong'; 
                    lostSync = 1;
                    break;  
                end
                offset = 0;

                % Overwrite the packet read time
                fHist(frameNum).packetRead = 1000*toc(frameStart) - fHist(frameNum).start;

                % Benchmark point
                if (benchmarkAnalysis == true)
                    benchmarksDescrCurr = "Packet read";
                    benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
                    fHist(frameNum).benchmarks(benchmarkCnt) = 1000*toc(frameStart);
                    fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
                end

                % TLV Parsing
                for nTlv = 1:frameHeader.numTLVs
                    tlvType = typecast(uint8(rxData(offset+1:offset+4)), 'uint32');
                    tlvLength = typecast(uint8(rxData(offset+5:offset+8)), 'uint32');
                    if(tlvLength + offset > dataLength)
                        reason = 'TLV Size is wrong';
                        lostSync = 1;
                        break;                    
                    end
                    offset = offset + tlvHeaderLengthInBytes;
                    valueLength = tlvLength;
                    switch(tlvType)

                        case MMWDEMO_OUTPUT_EXT_MSG_DETECTED_POINTS                           
                            % Point Cloud TLV
                            % Get the unit scale for each point cloud dimension
                            pointUnit = typecast(uint8(rxData(offset+1: offset+pointUnitLengthInBytes-4)),'single');
                            xyzUnit = pointUnit(1);
                            dopplerUnit = pointUnit(2);
                            snrUnit = pointUnit(3);
                            noiseUnit = pointUnit(4);
                            numInputPts = typecast(uint8(rxData(offset+(pointUnitLengthInBytes-4)+1 : offset+pointUnitLengthInBytes)),'uint16');
                            numInputPointsMajor = numInputPts(1);
                            numInputPointsMinor = numInputPts(2);

                            offset = offset + pointUnitLengthInBytes;

                            numInputPoints = (valueLength - pointUnitLengthInBytes)/pointLengthInBytes;
                            if(numInputPoints > 0)    
                                % Get Point Cloud from the sensor
                                pointCloudTemp = typecast(uint8(rxData(offset+1: offset+valueLength - pointUnitLengthInBytes)),'uint8');
                                
                                %Received points in cartesian coordinates
                                pointCloudTemp = reshape(pointCloudTemp, pointLengthInBytes, numInputPoints);
                                
                                x = xyzUnit * double(typecast(reshape(pointCloudTemp(1:2,:), 2*numInputPoints, 1),'int16'));
                                y = xyzUnit * double(typecast(reshape(pointCloudTemp(3:4,:), 2*numInputPoints, 1),'int16'));
                                z = xyzUnit * double(typecast(reshape(pointCloudTemp(5:6,:), 2*numInputPoints, 1),'int16'));
                                doppler = dopplerUnit * double(typecast(reshape(pointCloudTemp(7:8,:), 2*numInputPoints, 1),'int16'));
                                snr = snrUnit * double(typecast(reshape(pointCloudTemp(9,:), numInputPoints, 1),'uint8'));
                                noise = noiseUnit * double(typecast(reshape(pointCloudTemp(10,:), numInputPoints, 1),'uint8'));
                                
                                range = double(sqrt(x.*x+y.*y+z.*z));
                                elev = real(double(asin(z./range))); % ignore the precision errors
                                azim = real(double(asin(x./(range.*cos(elev))))); % ignore the precision errors
                                
                                % Fill the point cloud
                                pointCloud = [range azim elev double(doppler) double(snr)]';
                                point3D_T = [double(x) double(y) double(z) ]';

                                % Point cloud type
                                pointCloudType = [PC_MAJOR*ones(1,numInputPointsMajor) PC_MINOR*ones(1,numInputPointsMinor)];

                                % Rotate to sensor orientation and translate to sensor position
                                point3D_W = scene.RotZ_TW*scene.RotX_TW*point3D_T;
                                point3D_W = point3D_W + scene.sensorPos.';
                            end                        
                            offset = offset + valueLength - pointUnitLengthInBytes;

                        case MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_FLOAT
                                % Get the unit scale for each point cloud dimension
                                numInputPoints = (valueLength)/pointStructXYZLengthinBytes;
                                if(numInputPoints > 0)    
                                    % Get Point Cloud from the sensor
                                    pointCloudXYZTemp_float = typecast(typecast(uint8(rxData(offset+1: offset+valueLength)),'uint8'), 'single');
                                    x = pointCloudXYZTemp_float(1:4:(numInputPoints*4));
                                    y = pointCloudXYZTemp_float(2:4:(numInputPoints*4));
                                    z = pointCloudXYZTemp_float(3:4:(numInputPoints*4));
                                    doppler = pointCloudXYZTemp_float(4:4:(numInputPoints*4));
                                    % Convert to polar 
                                    range = double(sqrt(x.*x+y.*y+z.*z));
                                    elev = double(asin(z./range));
                                    azim = double(asin(x./(range.*cos(elev))));
                                    offset = offset + valueLength;
                                end

                                %Currently we do not have information to which mode the points belong to
                                if enableMajorMotion
                                    %Major motion or both
                                    numInputPointsMajor = numInputPoints;
                                    numInputPointsMinor = 0;
                                else
                                    %Only Minor motion
                                    numInputPointsMajor = 0;
                                    numInputPointsMinor = numInputPoints;
                                end
                                % Point cloud type
                                pointCloudType = [PC_MAJOR*ones(1,numInputPointsMajor) PC_MINOR*ones(1,numInputPointsMinor)];  
                            
                        case MMWDEMO_OUTPUT_EXT_MSG_RANGE_AZIMUT_HEAT_MAP_MAJOR
                            rangeAzimuthHeatMapMajor = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'uint32'));
                            rangeAzimuthHeatMapMajor = reshape(rangeAzimuthHeatMapMajor,...
                                                                Params.dataPath.azimuthFftSize,...
                                                                Params.dataPath.numValidRangeBins);
                            offset = offset + valueLength;
                            
                        case MMWDEMO_OUTPUT_EXT_MSG_RANGE_AZIMUT_HEAT_MAP_MINOR
                            rangeAzimuthHeatMapMinor = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'uint32'));
                            rangeAzimuthHeatMapMinor = reshape(rangeAzimuthHeatMapMinor,...
                                                                Params.dataPath.azimuthFftSize,...
                                                                Params.dataPath.numValidRangeBins);
                            offset = offset + valueLength;
                            

                        case MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR
                            rngProfileMajor = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'uint32'));
                            offset = offset + valueLength;

                        case MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MINOR
                            rngProfileMinor = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'uint32'));
                            offset = offset + valueLength;

                        case MMWDEMO_OUTPUT_EXT_STATS_MSG_BSD
                            %Read timing: two uint32 values (8-Bytes)  (1LSB = 1msec)
                            msgTemp = double(typecast(uint8(rxData(offset+1: offset+8)),'uint32'));
                            sensorTimingInfo.interFrameProcessingTime_usec = msgTemp(1);
                            sensorTimingInfo.transmitOutputTime_usec = msgTemp(2);
                            offset = offset + 8;

                            %Read power: Four uint16 values (8-Bytes), 4 Power Rails: 1.8V, 3.3V, 1.2V and 1.2V RF
                            powerMeasured = double(typecast(uint8(rxData(offset+1: offset+8)),'uint16'));
                            sensorPowerInfo.meanPower = sum(powerMeasured) * 0.1; %received values are in 100uW (1LSB = 100uW)
                            offset = offset + 8;

                            %Read Temperature: Four int16 values, (1LSB = 1 deg C) temperature sensors sensors are for Rx, Tx, PM, DIG
                            temperatureMeasured = double(typecast(uint8(rxData(offset+1: offset+8)),'int16'));
                            sensorTemperatureInfo.rfeTemperature = round(mean(temperatureMeasured(1:3)));  %ToDo: We average RX, TX and PM ?
                            sensorTemperatureInfo.digitalTemperature = temperatureMeasured(4);
                            offset = offset + 8;

                            %Read sensor/car speed
                            if (valueLength - (8+8+8)) > 0
                                sensorEgoMotionInfo.Vs = double(typecast(uint8(rxData(offset+1: offset+4)),'single'));
                                offset = offset + 4;
                                sensorEgoMotionInfo.alpha = double(typecast(uint8(rxData(offset+1: offset+4)),'single'));
                                offset = offset + 4;
                            end
                            if (valueLength - (8+8+8 + 4+4)) > 0
                                    offset = offset + (valueLength - (8+8+8 + 4+4));
                            end                                
                        case MMWDEMO_OUTPUT_MSG_TEMPERATURE_STATS
                            msgTemp = (typecast(uint8(rxData(offset+1: offset+valueLength)),'int32'));
                            sensorTemperatureInfo.rfeTemperature = msgTemp(1);
                            sensorTemperatureInfo.digitalTemperature = msgTemp(2);
                            offset = offset + valueLength;
                        
                        case MMWDEMO_OUTPUT_EXT_MSG_ENHANCED_PRESENCE_INDICATION
                            % Read the number of zones
                            msgTemp = (typecast(uint8(rxData(offset+1: offset+valueLength)),'uint8'));
                            numPresenceZones = double(msgTemp(1));
                            presenceResultRaw = msgTemp(2:end);
                            offset = offset + valueLength;

                            motionStatePerZoneTarget = zeros(1,length(presenceResultRaw)*4);
                            for n = 1:length(presenceResultRaw)
                                % Get the bits and partition into 2-bit values
                                presenceBitVector = double(reshape(bitget(presenceResultRaw(n),1:8),2,[]));
                                % Convert bits to flag values
                                motionStatePerZoneTarget(4*n-3:4*n) = 2.^(0:1) * presenceBitVector;
                            end

                            % Ignore the unused zones
                            motionStatePerZoneTarget = motionStatePerZoneTarget(1:numPresenceZones);

                        case MMWDEMO_OUTPUT_EXT_MSG_ADC_SAMPLES
                            adcSamples = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'int16'));
                            adcSamples = reshape(adcSamples,[], Params.dataPath.numTxAnt*Params.dataPath.numRxAnt).';
                            offset = offset + valueLength;
                        
                        case MMWDEMO_OUTPUT_EXT_MSG_RX_CHAN_COMPENSATION_INFO
                            rcChcomp = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'single'));
                            rxChanCompText = sprintf('compRangeBiasAndRxChanPhase %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f\n', rcChcomp);
                            offset = offset + valueLength;
                        
                        case MMWDEMO_OUTPUT_EXT_MSG_TARGET_LIST_2D_BSD
                            % Target List TLV
                            numTargets = valueLength/targetLengthInBytes;                        
                            TID = zeros(1,numTargets);
                            S = zeros(sSize, numTargets);
                            EC = zeros(mSize*mSize, numTargets);
                            G = zeros(1,numTargets);  
                            Conf = zeros(1,numTargets);
                            tPos = zeros(dSize,numTargets);
                            for n=1:numTargets
                                TID(n)  = typecast(uint8(rxData(offset+1:offset+4)),'uint32');      %1x4=4bytes
                                offset = offset + 4;
                                S(:,n)  = typecast(uint8(rxData(offset+1:offset+24)),'single');     %6x4=24 bytes
                                offset = offset + 24;
                                EC(:,n) = typecast(uint8(rxData(offset+1:offset+36)),'single');     %3x3x4=36bytes
                                offset = offset + 36;
                                G(n)    = typecast(uint8(rxData(offset+1:offset+4)),'single');      %1x4=4bytes
                                offset = offset + 4;
                                Conf(n) = typecast(uint8(rxData(offset+1:offset+4)),'single');      %1x4=4bytes
                                offset = offset + 4;
                                tPos(:,n) = S(1:2,n);
                                
                            end
                        
                        case MMWDEMO_OUTPUT_EXT_MSG_TARGET_INDEX
                            % Target Index TLV
                            numIndices = valueLength/indexLengthInBytes;
                            mIndex = typecast(uint8(rxData(offset+1:offset+numIndices)),'uint8');
                            offset = offset + valueLength;
                        
                        case MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO_FLOAT
                            num_points_in_TLV = valueLength/pointStructXYZ_sideinfo_LengthinBytes;
                            if (num_points_in_TLV >0)
                                % copy the points to a structure 
                                pointCloudXYZTemp_sideinfo = typecast (typecast(uint8(rxData(offset+1: offset+valueLength)),'uint8'), 'uint16');
                                snr = single(pointCloudXYZTemp_sideinfo(1:2:(num_points_in_TLV*2)));
                                noise = single(pointCloudXYZTemp_sideinfo(2:2:(num_points_in_TLV*2)));
                            end      
                            pointCloud = [range azim elev double(doppler) double(snr)]';
                            point3D_T = [double(x) double(y) double(z) ]';

                            % Rotate to sensor orientation and translate to sensor position
                            point3D_W = scene.RotZ_TW*scene.RotX_TW*point3D_T;
                            point3D_W = point3D_W + scene.sensorPos.';
                            offset = offset + valueLength;
                        
                        otherwise
                            reason = 'TLV Type is wrong';
                            lostSync = 1;
                            break;                           
                    end
                end
                if(lostSync)
                    break;
                end
            end
            
            % Benchmark point
            if (benchmarkAnalysis == true)
                benchmarksDescrCurr = "TLVs parsed";
                benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
                fHist(frameNum).benchmarks(benchmarkCnt) = 1000*toc(frameStart);
                fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
            end
            
            if(numInputPoints == 0)
                % No point cloud: clear to zeros  
                pointCloud = single(zeros(5,0));
                point3D_T = single(zeros(3,0));
                point3D_W = single(zeros(3,0));
                pointCloudType = single(zeros(1,0));
            end
            
            if(numTargets == 0)
                TID = [];
                S = [];
                EC = [];
                G = [];
                Conf = [];
                tPos = [];
            end
            
            if (numInputPoints ~= (numInputPointsMajor+numInputPointsMinor)) 
                disp('Error: The number of points detected do not match with the point cloud');
                return;
            end
                        
            % Store Point cloud
            fHist(frameNum).numPoints = numInputPointsMajor;
            fHist(frameNum).numPointsMinor = numInputPointsMinor;
            
            fHist(frameNum).pointCloud = pointCloud(:,pointCloudType==PC_MAJOR);
            fHist(frameNum).posLocal = point3D_T(:,pointCloudType==PC_MAJOR);
            fHist(frameNum).posWorld = point3D_W(:,pointCloudType==PC_MAJOR);
            
            fHist(frameNum).pointCloudMinor = pointCloud(:,pointCloudType==PC_MINOR);
            fHist(frameNum).posLocalMinor = point3D_T(:,pointCloudType==PC_MINOR);
            fHist(frameNum).posWorldMinor = point3D_W(:,pointCloudType==PC_MINOR);
            
            % Store other data
            fHist(frameNum).rangeAzimuthHeatMap = rangeAzimuthHeatMapMajor;
            fHist(frameNum).rangeAzimuthHeatMapMinor = rangeAzimuthHeatMapMinor;
            fHist(frameNum).rngProfile = rngProfileMajor;
            fHist(frameNum).rngProfileMinor = rngProfileMinor;
            fHist(frameNum).sensorTimingInfo = sensorTimingInfo;
            fHist(frameNum).sensorTemperatureInfo = sensorTemperatureInfo;
            fHist(frameNum).sensorPowerInfo = sensorPowerInfo;
            
            % Store sensorEgoMotion estimate
            if exist('sensorEgoMotionInfo','var')
                fHist(frameNum).sensorEgoMotionInfo = sensorEgoMotionInfo;
            end
            

            % Extract the major and minor points
            if numInputPointsMajor > 0
                point3D_W_Major = point3D_W(:,1:numInputPointsMajor);
            else
                point3D_W_Major = single(zeros(1,0));
            end
            if numInputPointsMinor > 0
                point3D_W_Minor = point3D_W(:,numInputPointsMajor+1:end);
            else
                point3D_W_Minor = single(zeros(1,0));
            end
            
            % Prepare the point cloud for the tracker and the rest of the processing
            if (trackerEnabled == 1)
                pointCloudAll = pointCloud;
            end
            pointCloudMinor = pointCloud(:,pointCloudType==PC_MINOR);
            pointCloud = pointCloud(:,pointCloudType==PC_MAJOR);
            
            
        
        else
            frameStart = tic;

            % get the information from fHist file
            targetFrameNum = fHist(frameNum).targetFrameNum;
            frameHeader = fHist(frameNum).header;
            
            numInputPointsMajor = fHist(frameNum).numPoints;
            numInputPointsMinor = fHist(frameNum).numPointsMinor;

            % get the local position (major) and convert to world coordinates
            point3D_T_Major = fHist(frameNum).posLocal;
            point3D_W_Major = fHist(frameNum).posWorld;   

            % get the local position (minor) and convert to world coordinates
            point3D_T_Minor = fHist(frameNum).posLocalMinor;
            point3D_W_Minor = fHist(frameNum).posWorldMinor;           
            
            % combine all the detected points to visualize
            point3D_T = [point3D_T_Major point3D_T_Minor];
            point3D_W = [point3D_W_Major point3D_W_Minor];

            % get the point cloud information
            pointCloud = fHist(frameNum).pointCloud;
            pointCloudMinor = fHist(frameNum).pointCloudMinor;
            pointCloudAll = [pointCloud pointCloudMinor];
            
            % Point cloud type
            pointCloudType = [PC_MAJOR*ones(1,size(pointCloud,2)) PC_MINOR*ones(1,size(pointCloudMinor,2))];
            numInputPoints = single(size(pointCloud,2) + size(pointCloudMinor,2));
            
            % Extract heatmaps
            rangeAzimuthHeatMapMajor = fHist(frameNum).rangeAzimuthHeatMap;
            rangeAzimuthHeatMapMinor = fHist(frameNum).rangeAzimuthHeatMapMinor;
            
            % Extract the range profiles (empty by default)
            if isfield(fHist(frameNum),'rngProfile')
                rngProfileMajor = fHist(frameNum).rngProfile;
            end
            if isfield(fHist(frameNum),'rngProfileMinor')
                rngProfileMinor = fHist(frameNum).rngProfileMinor;
            end
            
            % Extract the sensor data (empty by default)
            if isfield(fHist(frameNum),'sensorTimingInfo')
                sensorTimingInfo = fHist(frameNum).sensorTimingInfo;
            end
            if isfield(fHist(frameNum),'sensorTemperatureInfo')
                sensorTemperatureInfo = fHist(frameNum).sensorTemperatureInfo;
            end
            if isfield(fHist(frameNum),'sensorPowerInfo')
                sensorPowerInfo = fHist(frameNum).sensorPowerInfo;
            end
            if isfield(fHist(frameNum),'sensorEgoMotionInfo')
                sensorEgoMotionInfo = fHist(frameNum).sensorEgoMotionInfo;
            end

            % Extract ADC data (debug mode)
            
            % Extract the tracker data
            if (trackerEnabled == 1) && isfield(fHist(frameNum),targetList) && ~isempty(fHist(frameNum).(targetList))
                numTargets = fHist(frameNum).(targetList).numTargets;
                TID = fHist(frameNum).(targetList).TID;
                S = fHist(frameNum).(targetList).S;
                EC = fHist(frameNum).(targetList).EC;
                G = fHist(frameNum).(targetList).G;
                Conf = fHist(frameNum).(targetList).Conf;
                tPos = fHist(frameNum).(targetList).tPos;
                mIndex = fHist(frameNum).indexArray;

             
            else
                numTargets = 0;
                TID = [];
                S = [];
                EC = [];
                G = [];
                Conf = [];
                tPos = [];
                mIndex = [];
            
            end
        end
        
        % Benchmark point
        if (benchmarkAnalysis == true)
            benchmarksDescrCurr = "Data loaded";
            benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
            fHist(frameNum).benchmarks(benchmarkCnt) = 1000*toc(frameStart);
            fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
        end

        % Pause is pressed
%         if isvalid(hRbPause) && (get(hRbPause, 'Value') == 1)
%             pause(0.1);
%             continue;
%         end
        
        % Check the figure handles, exit if any figure is closed
        if all(ishandle([hFig{:}]))

            % Video
            if(showVideo == true) && (liveRecording == false)
                videoFrameDelay = (numFramesTotal+frameNum)*videoFramePeriod/1000;
                if((videoDelay + videoFrameDelay >= 0) && (vidObjRd.Duration >= videoDelay + videoFrameDelay))
                    vidObjRd.CurrentTime = videoDelay + videoFrameDelay;
                    if hasFrame(vidObjRd)
                        vidFrame = readFrame(vidObjRd, 'native');
                        imshow(vidFrame,'InitialMagnification', 'fit','Border','tight','Parent',groundTruthAx);
                    end
                end
            end
            
            % Benchmark point
            if (benchmarkAnalysis == true)
                benchmarksDescrCurr = "Video screen updated";
                benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
                fHist(frameNum).benchmarks(benchmarkCnt) = 1000*toc(frameStart);
                fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
            end

            % Plot point cloud window (Plot both Major points and Minor (clutter) points)
            if(size(point3D_W,2)) && (get(hCbCloudEnabled, 'Value') == 1)
                % Plot points in point cloud window
                if isempty(hPlotCloudHandleAll)
                    hPlotCloudHandleAll = scatter(trackingXYAx, point3D_W(1,:), point3D_W(2,:), '.k');
                else
                    if ishandle(hPlotCloudHandleAll)
                        set(hPlotCloudHandleAll, 'XData', point3D_W(1,:),'YData', point3D_W(2,:));
                    end
                end

                % Plot points in range doppler window
                if enableMajorMotion == 1
                    if (parkingAssistDemo == 1)
                        %Plot Range-Doppler point-cloud - variable persistence
                         set(hRngDopPlot(1), 'XData', pointCloudAll(1,:), 'YData',  pointCloudAll(4,:));
                        
                    end   
                end
            else
                % Clear points
                set(hPlotCloudHandleAll, 'XData', [],'YData', []);
                if (parkingAssistDemo == 1)
                    %Plot empty Range-Doppler point-cloud - variable persistence
                    set(hRngDopPlot(1), 'XData', [], 'YData',  []);
                end
            end
            
            
            % Plot heatmaps
            caxisMinMax = [min(min([rangeAzimuthHeatMapMajor rangeAzimuthHeatMapMinor])) max(max([rangeAzimuthHeatMapMajor rangeAzimuthHeatMapMinor]))];
            if isempty(caxisMinMax) || (caxisMinMax(1)==caxisMinMax(2))
                caxisMinMax = [0 1];
            end
            if (enableHeatMapMajor == 1) && ~isempty(rangeAzimuthHeatMapMajor)
                dispHeatmap(hMapMajorAx, rangeAzimuthHeatMapMajor, caxisMinMax);
            end
            if (enableHeatMapMinor == 1) && ~isempty(rangeAzimuthHeatMapMinor)
                dispHeatmap(hMapMinorAx, rangeAzimuthHeatMapMinor, caxisMinMax);
            end
            
            

            % Plot range profiles
            if (enableRangeProfileMajor == 1) && (enableRangeProfileMinor == 1) && ...
                ~isempty(rngProfileMajor) && ~isempty(rngProfileMinor)
                rngProfileGlobalMin = min(rngProfileMajorLim(1), rngProfileMinorLim(1));
                rngProfileGlobalMax = max(rngProfileMajorLim(2), rngProfileMinorLim(2));
                rngProfileMajorLim(1) = rngProfileGlobalMin;
                rngProfileMinorLim(1) = rngProfileGlobalMin;
                rngProfileMajorLim(2) = rngProfileGlobalMax;
                rngProfileMinorLim(2) = rngProfileGlobalMax;
            end
            
            

            % Print the Rx channel compensation
            if (rxChainCompensationEnabled == 1) && ishandle(hTextRxChanComp)
%                 set(hTextRxChanComp,'Value',rxChanCompText);
            end

            % Plot Range Profile
            if (enableRangeProfileMajor == 1) && ~isempty(rngProfileMajor)
                % Convert to dB
%                 set(hPlotRrangeProfileMajor, 'Ydata', 20*log10(rngProfileMajor));
                rngProfileMajorLim = configureRangeProfileLimits(rangeProfileMajorAx, 20*log10(rngProfileMajor),rngProfileMajorLim);
            end
           
            % Plot tracker points
            if (trackerEnabled == 1)
                if(liveRecording == true)
                    % Fill the fHist content
                    fHist(frameNum).numTargets = numTargets;
                    fHist(frameNum).(targetList).numTargets = numTargets;
                    fHist(frameNum).(targetList).TID = TID;
                    fHist(frameNum).(targetList).S = S;
                    fHist(frameNum).(targetList).EC = EC;
                    fHist(frameNum).(targetList).G = G;
                    fHist(frameNum).(targetList).Conf = Conf;
                    fHist(frameNum).(targetList).tPos = tPos;
                    fHist(frameNum).indexArray = mIndex;
                end

                ind = mIndex < 200;
                numAssociatedPoints = nnz(ind);

                for n=1:numTargets
                    tid = TID(n)+1;
%                     tColor = tColors(mod(TID(n),length(tColors))+1);
                    if(tid > maxNumTracks)
                        disp('Error: TID is wrong');
                        continue;
                    end
                    
                    % Display association process
                    if ishandle(trackingHist(tid).hPlotAssociatedPoints)
%                         set(trackingHist(tid).hPlotAssociatedPoints, 'XData', [],'YData', [], 'ZData', []);
                    end
                    
                    if( (size(mIndex,1) > 0) && (size(mIndex,1) == size(point3D_W,2)) )
                        ind = (mIndex == (tid-1));
                        if nnz(ind) && (nnz(ind) <= size(point3D_W, 2))
                            if isempty(trackingHist(tid).hPlotAssociatedPoints)
%                                 trackingHist(tid).hPlotAssociatedPoints = plot3(trackingAx, point3D_W(1,ind), point3D_W(2,ind), point3D_W(3,ind),'o', 'color', tColor);
                            else
                                if ishandle(trackingHist(tid).hPlotAssociatedPoints)
%                                     set(trackingHist(tid).hPlotAssociatedPoints, 'XData', point3D_W(1,ind),'YData', point3D_W(2,ind), 'ZData', point3D_W(3,ind));
                                end
                            end
                        end
                    end

                    % Display gating function
                    g = G(n);

                    centroid = computeH(trackingStateVectorType, S(:,n));
                    if(dSize == 3)
                        doppler = centroid(4);
                    else
                        doppler = centroid(3);
                    end
                    ec = reshape(EC(:,n),mSize,mSize);

                    if exist('mupdate','var')
                        tUpdate = scene.RotX_TW*mupdate(1:3,n) + [0 0 scene.sensorPos(3)]';
                    end

                    % Handle the Label
                    if 0
                        if isempty(trackingHist(tid).hLabel)
%                             trackingHist(tid).hLabel = text(trackingAx, tPos(1,n)+labelOffset, tPos(2,n)+labelOffset, tPos(3,n)+labelOffset,['TID', num2str(tid-1),', ',num2str(Conf(n),2)],'FontSize',12);
                        else
                            if ~ishandle(trackingHist(tid).hLabel)
%                                 trackingHist(tid).hLabel = text(trackingAx, tPos(1,n)+labelOffset, tPos(2,n)+labelOffset, tPos(3,n)+labelOffset,['TID', num2str(tid-1),', ',num2str(Conf(n),2)],'FontSize',12);
                            else
%                                 set(trackingHist(tid).hLabel,'Position',[tPos(1,n)+labelOffset,  tPos(2,n)+labelOffset, tPos(3,n)+labelOffset], 'String', ['TID', num2str(tid-1),', ',num2str(Conf(n),2)],'FontSize',12);
                            end
                        end
                    end
                    
                    % Define the target size plot
                    minDim = 0.3;
                    xDim = minDim;
                    yDim = minDim;
                    zDim = minDim;
                    if( (size(mIndex,1) > 0) && (size(mIndex,1) == size(point3D_W,2)) )
                        ind = (mIndex == (tid-1));
                        if nnz(ind) && (nnz(ind) <= size(point3D_W, 2))
                            xDim = max(max(point3D_W(1,ind))-min(point3D_W(1,ind)),minDim);
                            yDim = max(max(point3D_W(2,ind))-min(point3D_W(2,ind)),minDim);
                            zDim = max(max(point3D_W(3,ind))-min(point3D_W(3,ind)),minDim);
                        end                        
                    end
%                     [x,y,z] = ellipsoid(tPos(1,n),tPos(2,n),tPos(3,n),xDim,yDim,zDim);
                    if isempty(trackingHist(tid).hMeshU)
%                         trackingHist(tid).hMeshU = mesh(trackingAx, x,y,z);
%                         trackingHist(tid).hMeshU.EdgeColor = tColor;%'none';
%                         trackingHist(tid).hMeshU.FaceColor = tColor;%[0.4 0.4 0.4];%[0.6 0.6 0.6];
%                         trackingHist(tid).hMeshU.FaceAlpha = 0.1;
                    else
                        if ~ishandle(trackingHist(tid).hMeshU)
%                             trackingHist(tid).hMeshU = mesh(trackingAx, x,y,z);
%                             trackingHist(tid).hMeshU.EdgeColor = tColor;%'none';
%                             trackingHist(tid).hMeshU.FaceColor = tColor;%[0.4 0.4 0.4];%[0.6 0.6 0.6];
%                             trackingHist(tid).hMeshU.FaceAlpha = 0.1;
                        else
%                             set(trackingHist(tid).hMeshU, 'XData', x, 'YData',y, 'ZData', z);
                        end
                    end

                    % Display Target trajectories
                    if(activeTracks(tid) == 0)
                        % New tracker allocated
                        activeTracks(tid) = 1;
                        trackingHist(tid).tid = TID(n);
                        trackingHist(tid).allocationTime = targetFrameNum;
                        trackingHist(tid).tick = 1;
                        trackingHist(tid).posIndex = 0;
                        trackingHist(tid).histIndex = 0;
                        trackingHist(tid).sHat(1,:) = S(:,n);
                        trackingHist(tid).pos(1,:) =  tPos(:,n);
                        if exist('gD','var')
                            trackingHist(tid).gD(1,:) = gD(:,n);
                        end
                        if tPos(2,n) < 0
                            tPos(2,n) = 0; 
                        end
                        range_meters = sqrt((tPos(1,n)*tPos(1,n)) + (tPos(2,n)*tPos(2,n))); 

                        trackingHist(tid).hPlotCentroid = plot(trackingXYAx, tPos(1,n), tPos(2,n), 'b');
                        trackingHist(tid).hPlotRangeDopp = plot(trackingRDAx, range_meters, doppler, 'b');
                        
                    else
                        % Existing Track
                        activeTracks(tid) = 1;
                        trackingHist(tid).tick = trackingHist(tid).tick + 1;

                        trackingHist(tid).histIndex = trackingHist(tid).histIndex + 1;
                        if(trackingHist(tid).histIndex > 1000)
                            trackingHist(tid).histIndex = 1;
                        end
                        trackingHist(tid).sHat(trackingHist(tid).histIndex,:) = S(:,n);
                        trackingHist(tid).ec(trackingHist(tid).histIndex,:) = EC(:,n);
                        trackingHist(tid).doppler(trackingHist(tid).histIndex) = doppler;
                        
                        if exist('gD','var')
                            trackingHist(tid).gD(trackingHist(tid).histIndex,:) = gD(:,n);
                        end
                        if exist('dim','var')
                            trackingHist(tid).dim(trackingHist(tid).histIndex,:) = dim(:,n);
                        end
                        if exist('mupdate','var')
                            trackingHist(tid).mupdate(trackingHist(tid).histIndex,:) = mupdate(:,n);
                        end

                        trackingHist(tid).posIndex = trackingHist(tid).posIndex + 1;
                        if(trackingHist(tid).posIndex > 1000)
                            trackingHist(tid).posIndex = 1;
                        end
                        trackingHist(tid).pos(trackingHist(tid).posIndex,:) = tPos(:,n);

                        if(trackingHist(tid).tick > 1000)
                            xdata = [trackingHist(tid).pos(trackingHist(tid).posIndex+1:end,1); trackingHist(tid).pos(1:trackingHist(tid).posIndex,1)];
                            ydata = [trackingHist(tid).pos(trackingHist(tid).posIndex+1:end,2); trackingHist(tid).pos(1:trackingHist(tid).posIndex,2)];
                            if(dSize == 3)
                                zdata = [trackingHist(tid).pos(trackingHist(tid).posIndex+1:end,3); trackingHist(tid).pos(1:trackingHist(tid).posIndex,3)];
                            else
                                zdata = [trackingHist(tid).doppler(trackingHist(tid).posIndex+1:end); trackingHist(tid).doppler(1:trackingHist(tid).posIndex)];
                            end
                        else
                            xdata = trackingHist(tid).pos(1:trackingHist(tid).posIndex,1);
                            ydata = trackingHist(tid).pos(1:trackingHist(tid).posIndex,2);
                            if(dSize == 3)
                                zdata = trackingHist(tid).pos(1:trackingHist(tid).posIndex,3);
                            else
                                zdata = trackingHist(tid).doppler(1:trackingHist(tid).posIndex);
                            end
                        end

                        if(length(xdata) > 200)
                            xdataLast = xdata(end-200+1:end);
                            ydataLast = ydata(end-200+1:end);
                            zdataLast = zdata(end-200+1:end);
                        else
                            xdataLast = xdata;
                            ydataLast = ydata;
                            zdataLast = zdata;
                        end
                        
                        x_data = diamond_x + tPos(1,n);
                        y_data = diamond_y + tPos(2,n);

                        dx_data = diamond_x  + sqrt(tPos(1,n).^2 + tPos(2,n).^2);
                        dy_data = diamond_ydoppler  + doppler;
            
                        set(trackingHist(tid).hPlotCentroid,'XData',x_data,'YData', y_data);
                        set(trackingHist(tid).hPlotRangeDopp,'XData',dx_data,'YData', dy_data);    
            	
                        end
                    end
                end

                iDelete = find(activeTracks == 2);
                for n=1:length(iDelete)
                    ind = iDelete(n);
                    delete(trackingHist(ind).hPlotTrack);
                    delete(trackingHist(ind).hPlotCentroid);
                    delete(trackingHist(ind).hPlotRangeDopp);
                    delete(trackingHist(ind).hPlotUpdate);
                    delete(trackingHist(ind).hMeshU);
                    delete(trackingHist(ind).hMeshG);
                    delete(trackingHist(ind).hPlotAssociatedPoints);
                    delete(trackingHist(ind).hLabel);
                    delete(trackingHist(ind).cLabel);
                    trackingHist(ind).hMeshU = [];
                    trackingHist(ind).hMeshG = [];
                    activeTracks(ind) = 0;
            
 				% Benchmark point
                if (benchmarkAnalysis == true)
                    benchmarksDescrCurr = "Tracker layer plots updated";
                    benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
                    fHist(frameNum).benchmarks(benchmarkCnt) = 1000*toc(frameStart);
                    fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
                end
            end           
        
            string{1} = sprintf('Frame: %d (%d)', frameNum, targetFrameNum);

            if (trackerEnabled == 1)
                if numInputPoints > numInputPointsMax
                    numInputPointsMax = numInputPoints; 
                end
                string{2} = sprintf('Detection Points: %d (%d, %d)', numInputPoints, numAssociatedPoints, numInputPointsMax);
                iReady = (activeTracks == 1);
                activeTracks(iReady) = 2;
                if numTargets > numTargetsMax
                    numTargetsMax = numTargets; 
                end
                string{3} = sprintf('Target Count: %d (%d)', numTargets, numTargetsMax);
            end
            
            
            if(liveRecording == true)
                string{4} = sprintf('Rx Buffer, bytes: %d (%d)', bytesAvailable, bytesAvailableMax);
            else
                string{4} = sprintf('Rx Buffer, bytes: - (-)');
            end
            
            if ~isempty(sensorTimingInfo)
                cpuProcessingCurrent = sensorTimingInfo.interFrameProcessingTime_usec/1000;
                if(cpuProcessingCurrent > cpuProcessingMax)
                    cpuProcessingMax = cpuProcessingCurrent;
                end
                string{5} = sprintf('CPU, ms: %.2f (%.2f)', cpuProcessingCurrent, cpuProcessingMax);
                
                uartTxCurrent = sensorTimingInfo.transmitOutputTime_usec/1000;
                if(uartTxCurrent > uartTxMax)
                    uartTxMax = uartTxCurrent;
                end
                string{6} = sprintf('UART Tx, ms: %.2f (%.2f)', uartTxCurrent, uartTxMax);
                
                processingLoadCurrent = (cpuProcessingCurrent+uartTxCurrent) / (phyProcBudgetInUsec/1000) * 100;
                if(processingLoadCurrent > processingLoadMax)
                    processingLoadMax = processingLoadCurrent;
                end
                string{7} = sprintf('Device Load, %%: %.1f (%.1f)', processingLoadCurrent, processingLoadMax);
            else
                string{5} = sprintf('CPU, ms: - (-)');
                string{6} = sprintf('UART Tx, ms: - (-)');
                string{7} = sprintf('Device Load, %%: - (-)');
            end

            if ~isempty(sensorTemperatureInfo)
                if sensorTemperatureInfo.rfeTemperature > rfeTemperatureMax
                    rfeTemperatureMax = sensorTemperatureInfo.rfeTemperature;
                end
                if sensorTemperatureInfo.digitalTemperature > digitalTemperatureMax
                    digitalTemperatureMax = sensorTemperatureInfo.digitalTemperature;
                end
                string{11} = sprintf('Temp RFE, C: %d (%d)', sensorTemperatureInfo.rfeTemperature, rfeTemperatureMax);
                string{12} = sprintf('Temp DIG, C: %d (%d)', sensorTemperatureInfo.digitalTemperature, digitalTemperatureMax);
            else
                string{11} = sprintf('Temp RFE, C: - (-)');
                string{12} = sprintf('Temp DIG, C: - (-)');
            end
           
            if (displaySensorPowerInfo == true)
                if ~isempty(sensorPowerInfo)
                    if sensorPowerInfo.meanPower > sensorPowerMax
                        sensorPowerMax = sensorPowerInfo.meanPower;
                    end
                    string{13} = sprintf('Power, mW: %.1f (%.1f)', sensorPowerInfo.meanPower, sensorPowerMax);
                else
                    string{13} = sprintf('Power, mW: - (-)');
                end
            end
                      
            if (displaySensorEgoMotionInfo == true)
                if exist('sensorEgoMotionInfo', 'var')
                    if ~isempty(sensorEgoMotionInfo)
                        string{14} = sprintf('Vs, mile/h: %.0f', sensorEgoMotionInfo.Vs);
                        string{15} = sprintf('alpha, deg: %.0f', sensorEgoMotionInfo.alpha);
                    else
                        string{14} = sprintf('Vs, mile/h: -');
                        string{15} = sprintf('alpha, deg: -');
                    end
                end
            end
                      
            if (liveRecording == true)
                uartRxCurrent = fHist(frameNum).packetRead;
                if(uartRxCurrent > uartRxMax)
                    uartRxMax = uartRxCurrent;
                end
                string{8} = sprintf('UART Rx, ms: %.2f (%.2f)', uartRxCurrent, uartRxMax);

                guiProcessingCurrent = 1000*toc(frameStart) - fHist(frameNum).start - uartRxCurrent;
                if(guiProcessingCurrent > guiProcessingMax)
                    guiProcessingMax = guiProcessingCurrent;
                end
                string{9} = sprintf('GUI, ms: %.2f (%.2f)', guiProcessingCurrent, guiProcessingMax);

                guiLoadCurrent = (guiProcessingCurrent+uartRxCurrent) / (phyProcBudgetInUsec/1000) * 100;
                if(guiLoadCurrent > guiLoadMax)
                    guiLoadMax = guiLoadCurrent;
                end
                string{10} = sprintf('Host Load, %%: %.1f (%.1f)', guiLoadCurrent, guiLoadMax);
            else
                string{8} = sprintf('UART Rx, ms: - (-)');
                string{9} = sprintf('GUI, ms: - (-)');
                string{10} = sprintf('Host Load, %%: - (-)');
            end
    
            if (trackerEnabled == 1) && (scene.numberOfTargetBoxes)
                for nBoxes = 1:scene.numberOfTargetBoxes
                    if( (hTargetBoxHandle(nBoxes) ~= 0) && (ishandle(hTargetBoxHandle(nBoxes))))
                        delete(hTargetBoxHandle(nBoxes));
                    end
                    if(numTargets>0)                      
%                         hTargetBoxHandle(nBoxes) = plotCube(trackingAx, scene.targetBox(nBoxes,:), 'r', '-', 2, 'r', 0.01);
                    end
                end
            end          
            if (frameHeader.uartOverflowFrmCntr > 0) || (frameHeader.procOverflowFrmCntr > 0)
                string{16} = sprintf('EXCEED LIMIT:  %d,%d', frameHeader.uartOverflowFrmCntr, frameHeader.procOverflowFrmCntr);
                set(hStatGlobal(16), 'Color', 'r', 'fontweight', 'bold');
            else
                string{16} = sprintf(' ');
            end

            for n=1:length(hStatGlobal)
                set(hStatGlobal(n),'String',string{n});
            end
            
            % Benchmark point
            if (benchmarkAnalysis == true)
                benchmarksDescrCurr = "Statistics visualized";
                benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
                fHist(frameNum).benchmarks(benchmarkCnt) = 1000*toc(frameStart);
                fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
            end
            
        else
            exitFiguresPressed = 1;
        end
        
        % Capture the screen in playback mode
        if(liveRecording == false) && (screenCapture == true)
            frameCaptured = getframe(figHandle);
            frameCaptured.cdata = imresize(frameCaptured.cdata,0.75);
            writeVideo(vidObjWr, frameCaptured);
        end

        % Store the process done time
        fHist(frameNum).processDone = 1000*toc(frameStart) - fHist(frameNum).start;

        % Benchmark point
        if (benchmarkAnalysis == true)
            benchmarksDescrCurr = "Screen captured";
            benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
            fHist(frameNum).benchmarks(benchmarkCnt) = 1000*toc(frameStart);
            fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
        end

        if (isvalid(hPbExit) && (getappdata(hPbExit, 'exitKeyPressed') == 1)) || frameNum == frameLim || exitFiguresPressed
            if(liveRecording == true)
                if (showVideo == true)
                    stop(vidSource);
                    delete(vidSource)
                    clear vidSource;
                end
                if (saveHistoryData)
                    if(Params.adcDataSource.isSourceFromFile && ~isempty(Params.adcDataSource.adcDataFilePath))
                        matlabFileName = [Params.adcDataSource.adcDataFilePath, '\', fhistFileName, '_', num2str(fileLoop, '%04d'), '.mat'];
                    else
                        matlabFileName = [fhistFilePath, '\', fhistFileName, '_', num2str(fileLoop, '%04d'), '.mat'];
                    end
                    if ~exist(fileparts(matlabFileName),'dir')
                        if mkdir(fileparts(matlabFileName))
                        else
                            error(strcat('cannot created folder', fileparts(matlabFileName), '!'));
                        end
                    end

                    fHist = fHist(1:frameNum);
                    save(matlabFileName,'fHist');        
                    disp(['Saving data in ', matlabFileName, ' ...']);
                    % Combine all the fHist files
                    if(fileLoop > 0)
                        combineFhistFiles(fileparts(matlabFileName), fhistFileName);
                    end
                end                
            end
            if exist('vidObjWr','var'), close(vidObjWr); clear vidObjWr; end
            if exist('vidObjRd','var'), clear vidObjRd; end
            closeAllGuiWindows();
            return;
        end
        
        frameNum = frameNum + 1;
        
        if(frameNum > fileFrameSize)
            if(liveRecording == true)
                if (saveHistoryData)
                    if(Params.adcDataSource.isSourceFromFile && ~isempty(Params.adcDataSource.adcDataFilePath))
                        matlabFileName = [Params.adcDataSource.adcDataFilePath, '\', fhistFileName, '_', num2str(fileLoop, '%04d'), '.mat'];
                    else
                        matlabFileName = [fhistFilePath, '\', fhistFileName, '_', num2str(fileLoop, '%04d'), '.mat'];
                    end
                    if ~exist(fileparts(matlabFileName),'dir')
                        if mkdir(fileparts(matlabFileName))
                        else
                            error(strcat('cannot created folder', fileparts(matlabFileName), '!'));
                        end
                    end
    
                    save(matlabFileName,'fHist');
                    disp(['Saving data in ', matlabFileName, ' ...']);
                end
                fHist = repmat(frameStatStruct, 1, fileFrameSize);                        
                numFramesTotal = numFramesTotal + fileFrameSize;
            else               
%                 matlabFileName = [fhistFilePath, '\', fhistFileName, '_', num2str(fileLoop + 1, '%04d'), '.mat'];
                if(isfile(matlabFileName))
                    load(matlabFileName,'fHist');
                    disp(['Loading data from ', matlabFileName, ' ...']);
                    numFramesTotal = numFramesTotal + fileFrameSize;
                    fileFrameSize = size(fHist,2);                    
                else
                    if exist('vidObjWr','var'), close(vidObjWr); clear vidObjWr; end
                    if exist('vidObjRd','var'), clear vidObjRd; end
                    closeAllGuiWindows();
                    return;                    
                end
            end
            frameNum = 1;
            fileLoop = fileLoop + 1;
        end

        if  Params.adcDataSource.isSourceFromFile && ((numFramesTotal+frameNum) > Params.adcDataSource.numFrames) && (liveRecording == true)
            if (saveHistoryData)
                if(~isempty(Params.adcDataSource.adcDataFilePath))
                    matlabFileName = [Params.adcDataSource.adcDataFilePath, '\', fhistFileName, '_', num2str(fileLoop, '%04d'), '.mat'];
                else
                    matlabFileName = [fhistFilePath, '\', fhistFileName, '_', num2str(fileLoop, '%04d'), '.mat'];
                end
                if ~exist(fileparts(matlabFileName),'dir')
                    if mkdir(fileparts(matlabFileName))
                    else
                        error(strcat('cannot created folder', fileparts(matlabFileName), '!'));
                    end
                end

                fHist = fHist(1:frameNum-1);
                save(matlabFileName,'fHist');        
                disp(['Saving data in ', matlabFileName, ' ...']);
    
                % Combine all the fHist files
                if(fileLoop > 0)
                    combineFhistFiles(fileparts(matlabFileName), fhistFileName);
                end
            end

            closeAllGuiWindows();
            return;
        end
        
        if(liveRecording == false) && (screenCapture == false)
            frameProcessTime = toc(frameStart);
            pause(sensor.framePeriod/1000 - frameProcessTime);
        end
    end
    
    lostSyncTime = tic;
    bytesAvailable = hDataSerialPort.NumBytesAvailable;
    disp(['Lost sync at frame ', num2str(targetFrameNum),'(', num2str(frameNum), '), Reason: ', reason, ', ', num2str(bytesAvailable), ' bytes in Rx buffer']);
    
    outOfSyncBytes = 0;
    while(lostSync)
        syncPatternFound = 1;
        for n=1:8
            [rxByte, byteCount] = readSerial(hDataSerialPort, 1, 'uint8');
            if(rxByte ~= syncPatternUINT8(n))
                syncPatternFound = 0;
                outOfSyncBytes = outOfSyncBytes + 1;
                break;
            end
        end
        if(syncPatternFound == 1)
            lostSync = 0;
            frameNum = frameNum + 1;
            
            [header, byteCount] = readSerial(hDataSerialPort, frameHeaderLengthInBytes - 8, 'uint8');
            rxHeader = [syncPatternUINT8, header];
            byteCount = byteCount + 8;
            gotHeader = 1;
        end
    end
end
disp('Done');


% Read the frame header
function [rxHeader, byteCount, outOfSyncBytes] = readFrameHeader(hDataSerialPort, frameHeaderLengthInBytes, syncPatternUINT8)
    lostSync = 1;
    outOfSyncBytes = 0;
    while(lostSync)
        syncPatternFound = 1;
        for n=1:8          
            [rxByte, byteCount] = readSerial(hDataSerialPort, 1, 'uint8');
            if(rxByte ~= syncPatternUINT8(n))
                syncPatternFound = 0;
                outOfSyncBytes = outOfSyncBytes + 1;
                break;
            end
        end
        if(syncPatternFound == 1)
            lostSync = 0;            
            [header, byteCount] = readSerial(hDataSerialPort, frameHeaderLengthInBytes - 8, 'uint8');
            rxHeader = [syncPatternUINT8, header];
            byteCount = byteCount + 8;
        end
    end
end

% Display Chirp parameters in table on screen
function h = displayChirpParams(Parent, Params, Position)

    dat =  {'Start Frequency (Ghz)',     sprintf('%.0f', Params.profileCfg.startFreq);...
            'Slope (MHz/us)',            sprintf('%.0f', Params.profileCfg.freqSlopeConst);...   
            'Samples per chirp',         sprintf('%.0f', Params.profileCfg.numAdcSamples);...
            'Chirps per frame',          sprintf('%.0f', Params.dataPath.numChirpsPerFrame);...
            'Frame duration (ms)',       sprintf('%.0f', Params.frameCfg.framePeriodicity);...
            'Sampling rate (Msps)',      sprintf('%.2f', Params.profileCfg.digOutSampleRate / 1000);...
            'Bandwidth (GHz)',           sprintf('%.3f', Params.profileCfg.freqSlopeConst * Params.profileCfg.numAdcSamples /...
                                                         Params.profileCfg.digOutSampleRate);...
            'Range resolution (m)',      sprintf('%.3f', Params.dataPath.rangeResolutionMeters);...
            'Velocity resolution (m/s)', sprintf('%.3f', Params.dataPath.dopplerResolutionMps);...
            'Number of Rx (MIMO)',       sprintf('%.0f', Params.dataPath.numRxAnt);...
            'Number of Tx (MIMO)',       sprintf('%.0f', Params.dataPath.numTxAnt);};
    columnname =   {'Chirp Parameter (Units)', 'Value'};
    columnformat = {'char', 'numeric'};
    
    h = uitable('Units','normalized', ...
            'Parent', Parent, ...
            'Position', Position, ...
            'Data', dat,... 
            'ColumnName', columnname,...
            'ColumnFormat', columnformat,...
            'ColumnWidth', 'auto',...
            'RowName',[]);
end

function [P] = parseCfg6432(cliCfg)
    P=[];
    P.adcDataSource.isSourceFromFile = 0;
    P.adcDataSource.numFrames = 0;
    numBoxes = 0;
    
    for k=1:length(cliCfg)
        C = strsplit(cliCfg{k});
        % Sensor Front-End Parameters
        if strcmp(C{1},'channelCfg')
            P.channelCfg.txChannelEn = str2double(C{3});
            P.dataPath.numTxAnt = bitand(bitshift(P.channelCfg.txChannelEn, 0),1) +...
                                      bitand(bitshift(P.channelCfg.txChannelEn,-1),1);
            P.channelCfg.rxChannelEn = str2double(C{2});
            P.dataPath.numRxAnt = bitand(bitshift(P.channelCfg.rxChannelEn,0),1) +...
                                  bitand(bitshift(P.channelCfg.rxChannelEn,-1),1) +...
                                  bitand(bitshift(P.channelCfg.rxChannelEn,-2),1);                         

        elseif strcmp(C{1},'chirpComnCfg')
            P.chirpComnCfg.digOutputSampRate  = 100 / str2double(C{2}); % in MHz
            P.chirpComnCfg.digOutputBitsSel   = str2double(C{3});
            P.chirpComnCfg.dfeFirSel          = str2double(C{4});
            P.chirpComnCfg.numAdcSamples      = str2double(C{5});
            P.chirpComnCfg.chirpTxMimoPatSel  = str2double(C{6});
            P.chirpComnCfg.chirpRampEndTime   = str2double(C{7}); % in us
            P.chirpComnCfg.chirpRxHpfSel      = str2double(C{8});

        elseif strcmp(C{1},'chirpTimingCfg')
            P.chirpTimingCfg.idleTime = str2double(C{2}); %in us
            P.chirpTimingCfg.numSkippedSamples = str2double(C{3}); %in adc samples
            P.chirpTimingCfg.ChirpTxStartTime = str2double(C{4}); %in us
            P.chirpTimingCfg.chirpSlope = str2double(C{5}); % in MHz/us
            P.chirpTimingCfg.startFreq = str2double(C{6});  % in GHz

        elseif strcmp(C{1},'frameCfg')
            P.frameCfg.numOfChirpsInBurst = str2double(C{2});
            P.frameCfg.numOfChirpsAccum = str2double(C{3});
            P.frameCfg.burstPeriodicity = str2double(C{4});
            P.frameCfg.numOfBurstsInFrame = str2double(C{5});
            P.frameCfg.framePeriodicity = str2double(C{6});
            P.frameCfg.numFrames = str2double(C{7});
            P.frameCfg.numLoops = P.frameCfg.numOfChirpsInBurst * P.frameCfg.numOfBurstsInFrame / P.dataPath.numTxAnt;
            P.frameCfg.chirpStartIdx = 0;
            P.frameCfg.chirpEndIdx = P.dataPath.numTxAnt - 1;

        
        elseif strcmp(C{1},'factoryCalibCfg')
            P.factoryCalibCfg.saveEnable = str2double(C{2});
            P.factoryCalibCfg.restoreEnable = str2double(C{3});
            P.factoryCalibCfg.rxGain = str2double(C{4});
            P.factoryCalibCfg.backoff = str2double(C{5});
            P.factoryCalibCfg.flashOffset = dec2hex(str2double(C{6}));
            
        % Detection Layer Parameters
        elseif strcmp(C{1},'sigProcChainCfg')
            P.dataPath.azimuthFftSize = str2double(C{2});
            P.dataPath.elevationFftSize = str2double(C{3});
            P.sigProcChainCfg.motDetMode = str2double(C{4});
        
        elseif strcmp(C{1},'guiMonitor')
            P.guiMonitor.pointCloud = str2double(C{2});
            P.guiMonitor.rangeProfileMask = str2double(C{3});
            P.guiMonitor.rangeProfileMajor = bitand(P.guiMonitor.rangeProfileMask,1);
            P.guiMonitor.rangeProfileMinor = bitshift(bitand(P.guiMonitor.rangeProfileMask, 2), -1);
            P.guiMonitor.heatMapMask = str2double(C{5});
            P.guiMonitor.heatMapMajor = bitand(P.guiMonitor.heatMapMask,1);
            P.guiMonitor.heatMapMinor = bitshift(bitand(P.guiMonitor.heatMapMask, 2), -1);
            P.guiMonitor.statsInfo = str2double(C{7});
            if (length(C) >= 8), P.guiMonitor.presenceDetected = str2double(C{8}); end
            if (length(C) >= 9), P.guiMonitor.adcSamples = str2double(C{9}); end
            if (length(C) >= 10), P.guiMonitor.trackerInfo = str2double(C{10}); end
            if (length(C) >= 11), P.guiMonitor.microDopplerInfo = str2double(C{11}); end
            if (length(C) >= 12), P.guiMonitor.classifierInfo = str2double(C{12}); end
            
        elseif strcmp(C{1},'adcDataSource')
            if str2double(C{2}) == 1
            	P.adcDataSource.isSourceFromFile = 1;
                [P.adcDataSource.adcDataFilePath, P.adcDataSource.adcDataFileName, adcDataFileNameExt] = fileparts(C{3});
                P.adcDataSource.adcDataFileName = [P.adcDataSource.adcDataFileName adcDataFileNameExt];
                [adcFid, errmsg] = fopen([P.adcDataSource.adcDataFilePath, '/', P.adcDataSource.adcDataFileName], 'rb');
                if ~isempty(errmsg)
                    error(errmsg);
                end
                P.adcDataSource.numAdcSample = fread(adcFid, 1, 'int32');
                P.adcDataSource.numVirtualAntennas = fread(adcFid, 1, 'int32');
                P.adcDataSource.numChirpsPerFrame = fread(adcFid, 1, 'int32');
                P.adcDataSource.numFrames = fread(adcFid, 1, 'int32');
                fclose(adcFid);
            else
                P.adcDataSource.isSourceFromFile = 0;
                P.adcDataSource.numFrames = 0;
            end
        
        % High-Level Processing Layer Parameters
        elseif strcmp(C{1},'mpdBoundaryBox')
            numBoxes = numBoxes + 1;
            P.mpdBoundaryBox.numBoxes = numBoxes;
            assert(P.mpdBoundaryBox.numBoxes == str2double(C{2}), 'Configure the boundary boxes sequentially!');
            P.mpdBoundaryBox.idx(P.mpdBoundaryBox.numBoxes)  = str2double(C{2});
            P.mpdBoundaryBox.xMin(P.mpdBoundaryBox.numBoxes) = str2double(C{3});
            P.mpdBoundaryBox.xMax(P.mpdBoundaryBox.numBoxes) = str2double(C{4});
            P.mpdBoundaryBox.yMin(P.mpdBoundaryBox.numBoxes) = str2double(C{5});
            P.mpdBoundaryBox.yMax(P.mpdBoundaryBox.numBoxes) = str2double(C{6});
            P.mpdBoundaryBox.zMin(P.mpdBoundaryBox.numBoxes) = str2double(C{7});
            P.mpdBoundaryBox.zMax(P.mpdBoundaryBox.numBoxes) = str2double(C{8}); 
        
        elseif strcmp(C{1},'sensorPosition')
            P.sensorPosition.xOffset = str2double(C{2});
            P.sensorPosition.yOffset = str2double(C{3});
            P.sensorPosition.zOffset = str2double(C{4});
            P.sensorPosition.azimuthTilt = str2double(C{5});
            P.sensorPosition.elevationTilt = str2double(C{6});
        
        elseif strcmp(C{1},'clusterCfg')
            P.clusterCfg.enabled = str2double(C{2});
            P.clusterCfg.maxDistance = str2double(C{3});
            P.clusterCfg.minPoints = str2double(C{4});
        
        elseif strcmp(C{1},'majorStateCfg')
            P.majorStateCfg.pointThre1 = str2double(C{2});
            P.majorStateCfg.pointThre2 = str2double(C{3});
            P.majorStateCfg.snrThre2 = str2double(C{4});
            P.majorStateCfg.pointHistThre1 = str2double(C{5});
            P.majorStateCfg.pointHistThre2 = str2double(C{6});
            P.majorStateCfg.snrHistThre2 = str2double(C{7});
            P.majorStateCfg.histBufferSize = str2double(C{8});
            P.majorStateCfg.major2minorThre = str2double(C{9});
        
        elseif strcmp(C{1},'minorStateCfg')
            P.minorStateCfg.pointThre1 = str2double(C{2});
            P.minorStateCfg.pointThre2 = str2double(C{3});
            P.minorStateCfg.snrThre2 = str2double(C{4});
            P.minorStateCfg.pointHistThre1 = str2double(C{5});
            P.minorStateCfg.pointHistThre2 = str2double(C{6});
            P.minorStateCfg.snrHistThre2 = str2double(C{7});
            P.minorStateCfg.histBufferSize = str2double(C{8});
            P.minorStateCfg.minor2emptyThre = str2double(C{9});
        
        % Tracker Processing Layer Parameters
        elseif strcmp(C{1},'trackingCfg')
            P.trackingCfg = str2double(C(2:8));

        elseif strcmp(C{1},'boundaryBox')
            P.boundaryBox = str2double(C(2:5));
        
        elseif strcmp(C{1},'staticBoundaryBox')
            P.staticBoundaryBox = str2double(C(2:5));
        
        elseif strcmp(C{1},'presenceBoundaryBox')
            P.presenceBoundaryBox = str2double(C(2:7));

        elseif strcmp(C{1},'gatingParam')
            P.gatingParam = str2double(C(2:5));
        
        elseif strcmp(C{1},'stateParam')
            P.stateParam = str2double(C(2:7));

        elseif strcmp(C{1},'allocationParam')
            P.allocationParam = str2double(C(2:6));

        elseif strcmp(C{1},'maxAcceleration')
            P.maxAcceleration = str2double(C(2:3));

        % Rx channel compensation
        elseif strcmp(C{1},'measureRangeBiasAndRxChanPhase')
            P.measureRangeBiasAndRxChanPhase.enabled = str2double(C{2});
        
        end
    end

    % Set profileCfg
    P.profileCfg.startFreq =  P.chirpTimingCfg.startFreq;
    if P.frameCfg.numOfBurstsInFrame > 1
        P.profileCfg.idleTime(1) =  P.frameCfg.burstPeriodicity - ...
            P.frameCfg.numOfChirpsInBurst*(P.chirpTimingCfg.idleTime + P.chirpComnCfg.chirpRampEndTime) + ...
            P.chirpTimingCfg.idleTime;
    else
        P.profileCfg.idleTime(1) =  P.chirpTimingCfg.idleTime;
    end
    P.profileCfg.idleTime(2) =  P.chirpTimingCfg.idleTime;
    P.profileCfg.rampEndTime = P.chirpComnCfg.chirpRampEndTime;
    P.profileCfg.freqSlopeConst = P.chirpTimingCfg.chirpSlope;
    P.profileCfg.numAdcSamples = P.chirpComnCfg.numAdcSamples;
    P.profileCfg.digOutSampleRate = 1000 * P.chirpComnCfg.digOutputSampRate;
    
    % Set motion mode flags
    P.sigProcChainCfg.enableMajorMotion = bitand(P.sigProcChainCfg.motDetMode, 1);
    P.sigProcChainCfg.enableMinorMotion = bitshift(bitand(P.sigProcChainCfg.motDetMode, 2), -1);

    % Set the other data path parameters
    P.dataPath.numChirpsPerFrame = (P.frameCfg.chirpEndIdx -...
                                            P.frameCfg.chirpStartIdx + 1) *...
                                            P.frameCfg.numLoops;
    P.dataPath.numDopplerChirps = P.dataPath.numChirpsPerFrame / P.dataPath.numTxAnt;
    P.dataPath.numDopplerBins = 2^ceil(log2(P.dataPath.numDopplerChirps));
    P.dataPath.numRangeBins = pow2roundup(P.profileCfg.numAdcSamples);
    P.dataPath.numValidRangeBins = P.dataPath.numRangeBins/2;  %Real ADC samples
    
    P.dataPath.rangeResolutionMeters = 3e8 * P.profileCfg.digOutSampleRate * 1e3 /...
                     (2 * abs(P.profileCfg.freqSlopeConst) * 1e12 * P.profileCfg.numAdcSamples);

    if P.profileCfg.startFreq >= 76
        CLI_FREQ_SCALE_FACTOR =(3.6);  %77GHz
    else
        CLI_FREQ_SCALE_FACTOR =(2.7); %60GHz
    end
    mmwFreqSlopeConst = fix(P.profileCfg.freqSlopeConst * (2^26) /((CLI_FREQ_SCALE_FACTOR * 1e3) * 900.0));
    P.dataPath.rangeIdxToMeters = 3e8 * P.profileCfg.digOutSampleRate * 1e3 /...
                         (2 * abs(mmwFreqSlopeConst) *  ((CLI_FREQ_SCALE_FACTOR*1e3*900)/(2^26))* 1e12 * P.dataPath.numRangeBins);
                     
    startFreqConst = fix(P.profileCfg.startFreq * (2^26) /CLI_FREQ_SCALE_FACTOR);
    P.dataPath.dopplerResolutionMps = 3e8 /...
        (2 * startFreqConst / 67108864*CLI_FREQ_SCALE_FACTOR*1e9 * ...
         ((P.profileCfg.idleTime(1) + P.profileCfg.rampEndTime)+ ...
          (P.profileCfg.idleTime(2) + P.profileCfg.rampEndTime))*1e-6 * ...
         P.dataPath.numDopplerBins);                                    
end

function exitPressFcn(hObject, ~)
    setappdata(hObject, 'exitKeyPressed', 1);
end

function sphandle = configureDataPort(comPortNum,baudrate)
    comPortsAvailable = serialportlist("available");
    comPortString = ['COM' num2str(comPortNum)];
    if any(contains(comPortsAvailable,comPortString))
        sphandle = serialport(comPortString,baudrate,'Parity','none','Timeout',10); 
        configureTerminator(sphandle,0);
        flush(sphandle);
    else
        sphandle = [];
        fprintf('Serial port is already open. Power cycle the device and re-run the application...\n');
    end
end

function sphandle = configureControlPort(comPortNum,baudrate)
    comPortsAvailable = serialportlist("available");
    comPortString = ['COM' num2str(comPortNum)];
    if any(contains(comPortsAvailable,comPortString))
        sphandle = serialport(comPortString,baudrate,'Parity','none','Timeout',10); 
        configureTerminator(sphandle,'CR/LF');
        flush(sphandle);
    else
        sphandle = [];
        fprintf('Serial port is already open. Power cycle the device and re-run the application...\n');
    end
end

function sphandle = reconfigureControlPort(sphandle)
    configureTerminator(sphandle,0);
end

function writelineslow(sphandle, cliCfg)
    configureTerminator(sphandle,0);
    for n = 1:length(cliCfg)
        if n~=length(cliCfg)
            write(sphandle,cliCfg(n),"char")
            pause(0.002);
        else
            configureTerminator(sphandle,'CR/LF');
            writeline(sphandle,cliCfg(n));
        end
    end
end

function clearCloudPressFcn(hObject, ~)
    ax = getappdata(hObject, 'ax');
    cla(ax);
end

function setSensorAxesFigure(ax, sensor, scene, color)
    if nargin<4, color = 'none'; end

    % Invert the elevation tilt angle
    elevationTilt = -1 * scene.elevationTilt;

    % Boresight Line
    boresightLineEnd = rotateAndTranslatePoint([0;sensor.rangeMax;0], scene.azimuthTilt, elevationTilt);
    line(ax,[0 boresightLineEnd(1)]+scene.sensorPos(1),...
            [0 boresightLineEnd(2)]+scene.sensorPos(2),...
            [0 boresightLineEnd(3)]+scene.sensorPos(3),'Marker','o','Color',color,'LineStyle','--');

    % Azimuth FOV Lines
    azimFovLineLeftEnd  = rotateAndTranslatePoint([0;sensor.rangeMax;0], (sensor.azim(1)+scene.azimuthTilt), elevationTilt);
    azimFovLineRightEnd = rotateAndTranslatePoint([0;sensor.rangeMax;0], (sensor.azim(end)+scene.azimuthTilt), elevationTilt);
    line(ax,[0 azimFovLineLeftEnd(1)]+scene.sensorPos(1), ...
            [0 azimFovLineLeftEnd(2)]+scene.sensorPos(2), ...
            [0 azimFovLineLeftEnd(3)]+scene.sensorPos(3), 'Color',color,'LineStyle','--');
    line(ax,[0 azimFovLineRightEnd(1)]+scene.sensorPos(1), ...
            [0 azimFovLineRightEnd(2)]+scene.sensorPos(2), ...
            [0 azimFovLineRightEnd(3)]+scene.sensorPos(3), 'Color',color,'LineStyle','--');
  
    % Elevation FOV Lines
    elevFovLineUpEnd   = rotateAndTranslatePoint([0;sensor.rangeMax;0], scene.azimuthTilt, (sensor.elev(end)+elevationTilt));
    elevFovLineDownEnd = rotateAndTranslatePoint([0;sensor.rangeMax;0], scene.azimuthTilt, (sensor.elev(1)+elevationTilt));
    line(ax,[0 elevFovLineUpEnd(1)]+scene.sensorPos(1), ...
            [0 elevFovLineUpEnd(2)]+scene.sensorPos(2), ...
            [0 elevFovLineUpEnd(3)]+scene.sensorPos(3), 'Color',color,'LineStyle','--');
    line(ax,[0 elevFovLineDownEnd(1)]+scene.sensorPos(1), ...
            [0 elevFovLineDownEnd(2)]+scene.sensorPos(2), ...
            [0 elevFovLineDownEnd(3)]+scene.sensorPos(3), 'Color',color,'LineStyle','--');
    
    % Range Limit Line
    azimFovExtend = sensor.azim+scene.azimuthTilt;
    rangeLimit    = sensor.rangeMax;
    xunit = rangeLimit*sin(azimFovExtend)+scene.sensorPos(1);
    yunit = rangeLimit*cos(azimFovExtend)+scene.sensorPos(2);
    zunit = scene.sensorPos(3) * ones(1,length(xunit));
%     plot3(ax, xunit, yunit, zunit, 'Color',color,'LineStyle','--');
end

function posRT = rotateAndTranslatePoint(pos,azim,elev)
    RotZ = [cos(azim) sin(azim) 0; -sin(azim) cos(azim) 0; 0 0 1];
    RotX = [1 0 0; 0 cos(elev) -sin(elev); 0 sin(elev) cos(elev)];
    posRT = RotZ*RotX*pos;
end

function config = readCfg(filename)
    config = cell(1,100);
    fid = fopen(filename, 'r');
    if fid == -1
        fprintf('File %s not found!\n', filename);
        return;
    else
        fprintf('Opening configuration file %s ...\n', filename);
    end
    tline = fgetl(fid);
    k=1;
    while ischar(tline)
        config{k} = tline;
        tline = fgetl(fid);
        k = k + 1;
    end
    config = config(1:k-1);
    fclose(fid);
end

function length = lengthFromStruct(S)
    fieldName = fieldnames(S);
    length = 0;
    for n = 1:numel(fieldName)
        [~, fieldLength] = S.(fieldName{n});
        length = length + fieldLength;
    end
end

function [R] = readToStruct(S, ByteArray)
    fieldName = fieldnames(S);
    offset = 0;
    for n = 1:numel(fieldName)
        [fieldType, fieldLength] = S.(fieldName{n});
        R.(fieldName{n}) = typecast(uint8(ByteArray(offset+1:offset+fieldLength)), fieldType);
        offset = offset + fieldLength;
    end
end

function [y] = pow2roundup (x)
    y = 1;
    while x > y
        y = y * 2;
    end
end

function handle = plotCube(ax, limits, edgecolor, linestyle, linewidth, facecolor, facealpha)
    if nargin<5, linewidth = 0.5; end
    if nargin<6, facecolor = 'none'; end
    if nargin<7, facealpha = 0.5; end

    origin = [limits(1), limits(3)];
    dim = [limits(2)-limits(1), limits(4)-limits(3)];

    % Define the vertexes of the unit cubic
    ver = [0 0; 0 1; 1 0; 1 1];
    %  Define the faces of the unit cubic
    fac = [1 2; 2 3; 1 4; 4 3];

    cube = [ver(:,1)*dim(1)+origin(1),ver(:,2)*dim(2)+origin(2),ver(:,3)*dim(3)+origin(3)];
    handle = patch(ax, 'Faces',fac,'Vertices',cube,'EdgeColor',edgecolor,'LineStyle',linestyle,'LineWidth',linewidth,'FaceColor',facecolor,'FaceAlpha',facealpha);
end

function [heatMapHandle] = createHeatmapFigure(hax, azimuthFftSize, numValidRangeBins, rangeIdxToMeters,xMax, yMax)    
    hold on;
    
    theta = asind((-azimuthFftSize/2+1 : azimuthFftSize/2-1)'*(2/azimuthFftSize));
    range = (0:numValidRangeBins-1) * rangeIdxToMeters;
    posX = range' * sind(theta');
    posY = range' * cosd(theta');
    xlin=linspace(-xMax,xMax,200);
    ylin=linspace(0,yMax,200);
    
    [X,Y]=meshgrid(xlin,ylin);
    warning off
    QQ = zeros(numValidRangeBins, azimuthFftSize -1);
    Z=griddata(posX,posY,QQ,X,Y,'linear');
    warning on
    hplot = surf(hax, xlin,ylin,Z);
    shading interp
    colormap jet
    view(hax, [0,90])
    set(hax, 'Color',[0 0 0.5]);
    axis(hax, 'equal')
    axis(hax, [-xMax xMax 0 yMax])
    xlabel(hax, 'X, m');                  
    ylabel(hax, 'Y, m'); 
    heatMapHandle.hax = hax;
    heatMapHandle.hplot = hplot;
    heatMapHandle.posX = posX;
    heatMapHandle.posY = posY;
    heatMapHandle.X = X;
    heatMapHandle.Y = Y;
end

function [] = dispHeatmap(h, rangeAzimHeatMap, caxisMinMax)
    QQ = rangeAzimHeatMap;
    QQ=QQ.';
    QQ=QQ(:, 2:end); %remove (-N/2)

    warning off
    Z = griddata(h.posX, h.posY, QQ, h.X, h.Y,'linear');
    %Z = 20 * log10(Z);
    %caxisMinMax = 20*log10(caxisMinMax)
    warning on
%     set(h.hplot, 'Zdata', Z);
    %clim(h.hax, caxisMinMax);
end

function [H] = computeH(type, s)
switch(type)
    case '2DA'
        % 2DV = 0 or 2DA = 1;
        % In 2D configurations we plot 3D bubble around range,azimuth and doppler
        posx = s(1); posy = s(2); velx = s(3); vely = s(4);
        range = sqrt(posx^2+posy^2);
        if posy == 0
            azimuth = pi/2;
        elseif posy > 0
            azimuth = atan(posx/posy);
        else
            azimuth = atan(posx/posy) + pi;
        end
        doppler = (posx*velx+posy*vely)/range;
        H = [range azimuth doppler]';
        
    case '3DA'
        % 3DV = 2 or 3DA = 3;
        % In 3D configurations we plot bubble around range, azimuth and
        % elevation
        posx = s(1); posy = s(2); posz = s(3);
        velx = s(4); vely = s(5); velz = s(6);
        
        range = sqrt(posx.^2 + posy.^2 + posz.^2);
        if posy == 0
            azimuth = pi/2;
        elseif posy > 0
            azimuth = atan(posx/posy);
        else
            azimuth = atan(posx/posy) + pi;
        end
        elev = atan(posz/sqrt(posx.^2 + posy.^2));
        doppler = (posx*velx+posy*vely+posz*velz)/range;
        
        H = [range azimuth elev doppler]';
end
end

% A wrapper function to read data from serial
function [dataRead, countRead] = readSerial(device, count, datatype)
    dataRead = read(device, count, datatype);
    dataRead = cast(dataRead,datatype);
    countRead = length(dataRead);
end

% Configures the disabled windows
function configureDisabledWindow(ax)
    set(ax,'XColor','none','YColor','none');
    xPos = 0; yPos = 0.5;
    set(ax,'Color',0.7*[1 1 1])
    text(ax,xPos,yPos,'Disabled in the cfg file!','FontSize',18,'Color','w');
end

function hPlot = meshLocal(varargin)
    hPlot = mesh(varargin{:},'FaceColor','interp','LineStyle','none');
    colormap jet
end

% Configure the range profile limits
function rngProfileLim = configureRangeProfileLimits(ax, rngProfile, rngProfileLim)
    rngProfileMin = min(rngProfile);
    rngProfileMax = max(rngProfile);
    
    if ~isinf(rngProfileMin) && ~isnan(rngProfileMin) && ~isempty(rngProfileMin)
        if rngProfileLim(1) == 0
            rngProfileLim(1) = rngProfileMin;
        else
            rngProfileLim(1) = min(rngProfileLim(1), rngProfileMin);
        end
    end
    if ~isinf(rngProfileMax) && ~isnan(rngProfileMax) && ~isempty(rngProfileMax)
        if rngProfileLim(2) == 1
            rngProfileLim(2) = rngProfileMax;
        else
            rngProfileLim(2) = max(rngProfileLim(2), rngProfileMax);
        end
    end

    ylim(ax,rngProfileLim);
end

% Returns the folder where the compiled executable actually resides.
function executableFolder = preparePath()
try
    if isdeployed
        % User is running an executable in standalone mode.
        [~, result] = system('set PATH');
        executableFolder = char(regexpi(result, 'Path=(.*?);', 'tokens', 'once'));
    else
        % User is running an m-file from the MATLAB integrated development environment (regular MATLAB).
        executableFolder = pwd;

        % Add Paths
        addpath(genpath([executableFolder '\classificationLayer']));
        addpath(genpath([executableFolder '\motionTrackLayer']));
        addpath(genpath([executableFolder '\utilityFiles']));
        addpath(genpath([executableFolder '\vitalSignsLayer']));
        addpath(genpath(strrep(executableFolder,'demoTarget6432\gui','matlab\gtrack')));
    end
catch ME
    errorMessage = fprintf('Error in function %s() at line %d.\n\nError Message:\n%s', ...
        ME.stack(1).name, ME.stack(1).line, ME.message);
    uiwait(warndlg(errorMessage));
end
end

% Close the GUI
function closeAllGuiWindows()
    disp('Exiting');
    figs = findall(0,'type','figure');
    delete(figs);
    disp('Done');
end

% Callback function: Copy rx channel compensation coefficients to clipboard 
function rxChCompCopyToClipboard(hTextRxChanComp)
    rxChanCompText = get(hTextRxChanComp,'Value');
    clipboard('copy', char(rxChanCompText));
end

% Combine all the fHist files in the save folder
function combineFhistFiles(dataFolderName, dataPrefix)
    % Create data store
    fds = fileDatastore(dataFolderName, 'ReadFcn', @readFcn, 'IncludeSubfolders', true, 'FileExtensions', '.mat');
    
    % Statistics
    numFiles = 0;
    numFrames = 0;
    isFirstFile = 1;
    
    % Read and process all the files
    while hasdata(fds)
        % Get the next file
        inputFileName = read(fds);
    
        % Parse the file name
        [~,fileName,~] = fileparts(inputFileName);
        
        % Process data if starts with the desired pattern
        nameStrPattern = string(dataPrefix) + "_" + digitsPattern(4);
        fileName = extract(fileName,nameStrPattern);
        if isempty(fileName)
            continue;
        end
    
        % Update the file statistics
        numFiles = numFiles + 1;
    
        % Load the data
        dataPerFile = load(inputFileName);
        dataFields = fields(dataPerFile);
    
        % Analyze the fields
        combineFieldIdx = zeros(1,length(dataFields));
        frameIdx = zeros(1,length(dataFields));
        numFramesPerField = zeros(1,length(dataFields));
        for idx = 1:length(dataFields)
            fieldName = dataFields{idx};
            dataPerField = dataPerFile.(fieldName);
            if size(dataPerField,ndims(dataPerField)) > 1
                combineFieldIdx(idx) = 1;
                frameIdx(idx) = ndims(dataPerField);
                numFramesPerField(idx) = size(dataPerField,ndims(dataPerField));
            else
                combineFieldIdx(idx) = 0;
            end
        end
    
        % Update the frame statistics
        numFramesInFields = unique(numFramesPerField);
        if (length(numFramesInFields)<=2)
            numFrames = numFrames + numFramesInFields(numFramesInFields~=0);
        end
    
        % Combine data
        if isFirstFile
            dataCombined = dataPerFile;
            isFirstFile = 0;
        else
            for idx = 1:length(dataFields)
                fieldName = dataFields{idx};
                if (combineFieldIdx(idx) == 1)
                    dataCombined.(fieldName) = cat(frameIdx(idx),dataCombined.(fieldName),dataPerFile.(fieldName));
                end
            end
        end
    
        % Delete the complete fHist file
        delete(inputFileName);

        % Status screen
        statusText = ['Combined ' '''' num2str(numFiles) '''' ' files with total ' '''' num2str(numFrames) '''' ' frames...'];
        disp(statusText)
    end
    
    % Save the data
    fileNameSave = strcat(dataFolderName, '\', dataPrefix, '_0000', '.mat');
    disp(['Saving data to ', fileNameSave, ' ...']);
    save(fileNameSave,'-struct','dataCombined')
    
    % Datastore read function
    function data = readFcn(filename)
        data = filename;
    end
end