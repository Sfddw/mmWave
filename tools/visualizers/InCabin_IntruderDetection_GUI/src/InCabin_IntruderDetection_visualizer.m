%
% Copyright (c) 2020 Texas Instruments Incorporated
%
% All rights reserved not granted herein.
% Limited License.
%
% Texas Instruments Incorporated grants a world-wide, royalty-free,
% non-exclusive license under copyrights and patents it now or hereafter
% owns or controls to make, have made, use, import, offer to sell and sell ("Utilize")
% this software subject to the terms herein.  With respect to the foregoing patent
% license, such license is granted  solely to the extent that any such patent is necessary
% to Utilize the software alone.  The patent license shall not apply to any combinations which
% include this software, other than combinations with devices manufactured by or for TI ("TI Devices").
% No hardware patent is licensed hereunder.
%
% Redistributions must preserve existing copyright notices and reproduce this license (including the
% above copyright notice and the disclaimer and (if applicable) source code license limitations below)
% in the documentation and/or other materials provided with the distribution
%
% Redistribution and use in binary form, without modification, are permitted provided that the following
% conditions are met:
%
%             * No reverse engineering, decompilation, or disassembly of this software is permitted with respect to any
%               software provided in binary form.
%             * any redistribution and use are licensed by TI for use only with TI Devices.
%             * Nothing shall obligate TI to provide you with source code for the software licensed and provided to you in object code.
%
% If software source code is provided to you, modification and redistribution of the source code are permitted
% provided that the following conditions are met:
%
%   * any redistribution and use of the source code, including any resulting derivative works, are licensed by
%     TI for use only with TI Devices.
%   * any redistribution and use of any object code compiled from the source code and any resulting derivative
%     works, are licensed by TI for use only with TI Devices.
%
% Neither the name of Texas Instruments Incorporated nor the names of its suppliers may be used to endorse or
% promote products derived from this software without specific prior written permission.
%
% DISCLAIMER.
%
% THIS SOFTWARE IS PROVIDED BY TI AND TI'S LICENSORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING,
% BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED.
% IN NO EVENT SHALL TI AND TI'S LICENSORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
% CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA,
% OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
% OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
% POSSIBILITY OF SUCH DAMAGE.

clear, clc, close all;

global car_bg;
global person;
global person2;
global empty1;
global empty2;
global bg_row;
global bg_col;
global totNumRows;
global topButtonNewValue;
global botButtonNewValue;
%global topbt;
global botbt;

% Define TLV types 
% Defined TLV's
% TLV types
MMWDEMO_OUTPUT_EXT_MSG_DETECTED_POINTS          = 301;
MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR              = 302;
MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MINOR              = 303;
MMWDEMO_OUTPUT_EXT_MSG_RANGE_AZIMUT_HEAT_MAP_MAJOR      = 304;
MMWDEMO_OUTPUT_EXT_MSG_RANGE_AZIMUT_HEAT_MAP_MINOR      = 305;
MMWDEMO_OUTPUT_EXT_MSG_STATS                            = 306;
MMWDEMO_OUTPUT_EXT_MSG_PRESENCE_INFO                    = 307;
MMWDEMO_OUTPUT_EXT_MSG_TARGET_LIST                      = 308;
MMWDEMO_OUTPUT_EXT_MSG_TARGET_INDEX                     = 309;
MMWDEMO_OUTPUT_EXT_MSG_MICRO_DOPPLER_RAW_DATA           = 310;
MMWDEMO_OUTPUT_EXT_MSG_MICRO_DOPPLER_FEATURES           = 311;
MMWDEMO_OUTPUT_EXT_MSG_RADAR_CUBE_MAJOR                 = 312;
MMWDEMO_OUTPUT_EXT_MSG_RADAR_CUBE_MINOR                 = 313;
MMWDEMO_OUTPUT_EXT_MSG_POINT_CLOUD_INDICES              = 314;
MMWDEMO_OUTPUT_EXT_MSG_ENHANCED_PRESENCE_INDICATION     = 315;
MMWDEMO_OUTPUT_EXT_MSG_ADC_SAMPLES                      = 316;
MMWDEMO_OUTPUT_EXT_MSG_CLASSIFIER_INFO                  = 317;
MMWDEMO_OUTPUT_EXT_MSG_RX_CHAN_COMPENSATION_INFO        = 318;
MMWDEMO_OUTPUT_EXT_MSG_NEAR_RNG_XTALK_MITIGATION_INFO   = 319;
MMWDEMO_OUTPUT_EXT_MSG_NEAR_RNG_XTALK_MITIGATION_MAGNITUDE_INFO   = 320;

MMWDEMO_OUTPUT_EXT_MSG_VITALSPC                         = 1041;
    
MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_FLOAT                = 1;
MMWDEMO_OUTPUT_MSG_RANGE_PROFILE                        = 2;
MMWDEMO_OUTPUT_MSG_NOISE_PROFILE                        = 3;
MMWDEMO_OUTPUT_MSG_AZIMUT_STATIC_HEAT_MAP               = 4;
MMWDEMO_OUTPUT_MSG_RANGE_DOPPLER_HEAT_MAP               = 5;
MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO_FLOAT      = 7;
MMWDEMO_OUTPUT_MSG_AZIMUT_ELEVATION_STATIC_HEAT_MAP     = 8;
MMWDEMO_OUTPUT_MSG_TEMPERATURE_STATS                    = 9;

uartPortBaudrate    = 115200;

% Benchmark Analysis: {true | 'false};
benchmarkAnalysis = true;

% Classifier Debug Mode: {true | 'false}; Available only if the classifier runs in the target
classifierDebugMode = false;

%% Configuration Parameters
[controlSerialPort, dataSerialPort, chirpConfigurationFileName, liveDemoFlag, fileLoop] = configDialog();

%% Read Chirp Configuration file
cliCfg = readCfg(chirpConfigurationFileName);
Params = parseCfg(cliCfg);

%% Calculate car2rowFlag, and VOD State Machine initialization
tracker = Params.tracker;

totNumRows = Params.totNumRows; 
for idx = 1:Params.numZones
    tracker(idx).state = 0;
    tracker(idx).freeze = 0;
    tracker(idx).numEntryCount = 0;
    tracker(idx).freezeSourceFlag = 0;
    tracker(idx).detect2freeCount = 0;
end


%% obtain sensor parameters
sensor.rangeMax = Params.dataPath.rangeResolutionMeters*Params.dataPath.numRangeBins;
sensor.rangeMin = 1;
sensor.azimFoV = Params.sensorPosition.azimuthFov * 2 * pi/180;
sensor.elevFoV = Params.sensorPosition.elevationFov * 2 * pi/180;
sensor.yzRot = Params.sensorPosition.yzRot;
sensor.xyRot = Params.sensorPosition.xyRot;
sensor.xzRot = Params.sensorPosition.xzRot;
sensor.framePeriod = Params.frameCfg.framePeriodicity; %in ms
sensor.rangeResolution = Params.dataPath.rangeResolutionMeters;
sensor.maxRadialVelocity = Params.dataPath.dopplerResolutionMps*Params.frameCfg.numLoops/2;
sensor.radialVelocityResolution = Params.dataPath.dopplerResolutionMps;
sensor.azim = linspace(-sensor.azimFoV/2, sensor.azimFoV/2, 128);
sensor.elev = linspace(-sensor.elevFoV/2, sensor.elevFoV/2, 128);
sensor.height = Params.sensorPosition.zOffset;

% Set the display (scene) size to bound the defined cuboids and sensor height
[Params, scene] = calcZoneAndSceneBoundary(Params);

% Desktop setup

figHandle = figure('Name', 'Visualizer','tag','mainFigure');
clf(figHandle);
set(figHandle, 'WindowStyle','normal');
set(figHandle,'Name','Texas Instruments - Overhead 3D VOD V1.0','NumberTitle','off')    
set(figHandle,'currentchar',' ')         % set a dummy character
%warning off MATLAB:HandleGraphics:ObsoletedProperty:JavaFrame
%jframe=get(figHandle,'javaframe');
set(figHandle, 'MenuBar', 'none');
set(figHandle, 'Color', [0 0 0]);

scrSize = get (0, 'ScreenSize');
figx = scrSize(3) * 0.50;
figy = scrSize(4) - 80;

pause(0.1);
%set(jframe,'Maximized',1); 
set(gcf,'Position', [0 80 figx figy]);
pause(0.1);

countPause = 0;
countState = 0;
countFrames = 0;
zCount = zeros(1, Params.numZones);

figureTitles = {'Statistics', 'Occupancy', 'Point Cloud', 'Chirp Configuration', 'Control'};
figureGroup = [1, 2, 3, 4, 5];
numFigures = size(figureTitles, 2);
hFigure = zeros(1,numFigures);

% Setup tab dimensions
% |1| |2| |3|
% |4| | | | |
% |5| | | | |

% Tab 1: Statistics and Chirp Configuration, [left, bottom, width, height]
hTabGroup(1) = uitabgroup(figHandle, 'Position', [0.0 0.66 0.34 0.34]);
% Tab 2: Left Pane
%hTabGroup(2) = uitabgroup(figHandle, 'Position', [0.2 0.0 0.4 1]);
hTabGroup(2) = uitabgroup(figHandle, 'Position', [0.34 0.5 0.66 0.5]);
% Tab 3: Right Pane
%hTabGroup(3) = uitabgroup(figHandle, 'Position', [0.6 0.0 0.4 1]);
hTabGroup(3) = uitabgroup(figHandle, 'Position', [0.34 0.0 0.66 0.5]);
% Tab 4: Chirp Configuration
hTabGroup(4) = uitabgroup(figHandle, 'Position', [0.0 0.33 0.34 0.33]);
% Tab 5: Control
hTabGroup(5) = uitabgroup(figHandle, 'Position', [0.0 0.0 0.34 0.33]);

hStatGlobal = [];

for iFig = 1:numFigures
    hFigure(iFig) = uitab(hTabGroup(figureGroup(iFig)), 'Title', figureTitles{iFig});
    ax = axes('parent', hFigure(iFig));
    gca = ax;  

    if(strcmp(figureTitles{iFig},'Chirp Configuration'))
        set(gca, 'visible', 'off');
        pause(0.1);
        tablePosition = [0.1 0.05 0.9 0.9];
        h = displayChirpParams(Params, tablePosition,  hFigure(iFig));
        h.InnerPosition = [h.InnerPosition(1:2) h.Extent(3:4)];
    end
    
    if(strcmp(figureTitles{iFig},'Statistics'))     
        set(gca, 'visible', 'off');
        hStatGlobal(1) = text(0, 0.90, 'Frame #0', 'FontSize',11);
        hStatGlobal(2) = text(0, 0.75, 'Power (mW):', 'FontSize',11);
        hStatGlobal(3) = text(0, 0.50, 'Zone:  State:  Freeze:  Points:  SNR:', 'FontSize',11);      
        for idx = 1:Params.numZones
            hStatGlobal(3+idx) = text(0, 0.50 - idx * 0.08, '        ','FontSize',11);
        end        
    end
    
    if(strcmp(figureTitles{iFig},'Control'))
        set(gca, 'visible', 'off');
        
        cFig = iFig;
        hRbRecord = uicontrol(hFigure(cFig),'Style','radio','String','Record','FontSize', 10,...
            'Units', 'normalized', 'Position',[0.1 0.1 0.3 0.1],'Value',0);
        hRbCount = uicontrol(hFigure(cFig),'Style','radio','String','Count','FontSize', 10,...
            'Units', 'normalized', 'Position',[0.4 0.20 0.3 0.1],'Value',0);
        hRbPause = uicontrol(hFigure(cFig),'Style','radio','String','Pause Count','FontSize', 10,...
            'Units', 'normalized', 'Position',[0.4 0.1 0.3 0.1],'Value',0);
        hPbExit = uicontrol(hFigure(cFig),'Style', 'pushbutton', 'String', 'Exit','FontSize', 10,...
            'Units', 'normalized','Position', [0.7 0.1 0.2 0.1],'Callback', @exitPressFcn);
        setappdata(hPbExit, 'exitKeyPressed', 0);

        % Create radio buttons in the right button group.
        bg_bottom = uibuttongroup(hFigure(cFig), 'Visible','on',... 
                           'Title', "Point Cloud Pane", 'Position', [0.1 0.4 .7 .6],...
                           'SelectionChangedFcn', @bg_bottom_selection);

        botbt(1) = uicontrol(bg_bottom,'Style','radiobutton',...
                           'String','Pause Display',...
                           'Position',[15 100 150 20],...
                           'HandleVisibility','on');

        botbt(2) = uicontrol(bg_bottom,'Style','radiobutton',...
                           'String','2D Point Cloud',...
                           'Position',[15 80 150 20],...
                           'HandleVisibility','on');

        botbt(3) = uicontrol(bg_bottom,'Style','radiobutton',...
                           'String','3D Zones Row 1',...
                           'Position',[15 60 150 20],...
                           'HandleVisibility','on');

        botbt(4) = uicontrol(bg_bottom,'Style','radiobutton',...
                           'String','3D Zones Row 2',...
                           'Position',[15 40 150 20],...
                           'HandleVisibility','on');
       
       if (totNumRows < 3)
           botbt(5) = uicontrol(bg_bottom,'Style','radiobutton',...
                           'String','Avg Zone SNR',...
                           'Position',[15 20 150 20],...
                           'HandleVisibility','on');
       else
           
           botbt(5) = uicontrol(bg_bottom,'Style','radiobutton',...
                           'String','3D Zones Row 3',...
                           'Position',[15 20 150 20],...
                           'HandleVisibility','on');
           botbt(6) = uicontrol(bg_bottom,'Style','radiobutton',...
                           'String','Avg Zone SNR',...
                           'Position',[15 0 150 20],...
                           'HandleVisibility','on');
           
       end

       set(bg_bottom,'SelectedObject',botbt(2));  % Set the default value
    end
end


car_xscale = 0.5;
xstart = (1.0 - car_xscale) / 2;
%seat_pos(1,:) = [(0.23*car_xscale)+xstart 0.54 0.13*car_xscale 0.17]; %front row seat positions in the graphic
%seat_pos(2,:) = [(0.66*car_xscale)+xstart 0.54 0.13*car_xscale 0.17];
%seat_pos(3,:) = [(0.20*car_xscale)+xstart 0.25 0.13*car_xscale 0.17]; %second row seat positions in the graphic
%seat_pos(4,:) = [(0.45*car_xscale)+xstart 0.25 0.13*car_xscale 0.17];
%seat_pos(5,:) = [(0.70*car_xscale)+xstart 0.25 0.13*car_xscale 0.17];
%seat_pos(6,:) = [(0.20*car_xscale)+xstart 0.05 0.13*car_xscale 0.17]; %third row seat positions in the graphic
%seat_pos(7,:) = [(0.45*car_xscale)+xstart 0.05 0.13*car_xscale 0.17];
%seat_pos(8,:) = [(0.70*car_xscale)+xstart 0.05 0.13*car_xscale 0.17];
zone_pos(1,:) = [(0.2*car_xscale)+xstart  0.22 0.6*car_xscale 0.55];
zone_pos(2,:) = [(0.83*car_xscale)+xstart 0.4 0.18*car_xscale 0.17];
zone_pos(3,:) = [(0.00*car_xscale)+xstart 0.4 0.18*car_xscale 0.17];

initialize_occupancy_display(hFigure(2), Params, car_xscale);

topButtonOldValue = 2;
topButtonNewValue = 2;
botButtonOldValue = 2;
botButtonNewValue = 2;

if benchmarkAnalysis == true
    benchmarksDescrList = [ "interFrameTime read", ...
        "uartTime read", ...
        "Header read", ...
        "Packet read", ...
        "TLVs parsed", ...
        "Heatmaps visualized", ...
        "Point cloud stored", ...
        "Motion tracker run", ...
        "Video screen updated", ...
        "Point cloud screen updated", ...
        "Tracker association points visualized", ...
        "Trackers visualized", ...
        "Tracker trajectory visualized", ...
        "Micro-Doppler maps visualized", ...
        "Micro-Doppler features visualized", ...
        "Micro-Doppler features processed and stored", ...
        "Micro-Doppler features prepared", ...
        "Classifier run", ...
        "Classifier labels visualized", ...
        "Motion status screen updated", ...
        "Motion association points visualized", ...
        "Statistics screen updated"];
    benchmarkCnt = 1;
    numBenchmarkPts = length(benchmarksDescrList);
end

fileFrameSize = 1000;

frameStatStruct = struct('targetFrameNum', [], 'bytes', [], 'numInputPoints', 0, 'numOutputPoints', 0, 'timestamp', 0, 'start', 0, 'benchmarks', zeros(10,1), 'done', 0, ...
    'pointCloud', [], 'targetList', [], 'indexArray', []);
if benchmarkAnalysis == true
    frameStatStruct.benchmarks = zeros(numBenchmarkPts,1);
    frameStatStruct.benchmarksDescr = strings(numBenchmarkPts,1);
end
fHist = repmat(frameStatStruct, 1, fileFrameSize);

if(liveDemoFlag == true)
    % Open COM port and send configuration 
    uartPortBaudrate = sendconfiguration(controlSerialPort, cliCfg, chirpConfigurationFileName, uartPortBaudrate);
    %Configure data UART port with input buffer to hold 100+ frames
    % KNS - reopen the config port to capture data 
    hDataSerialPort = configureControlPort(dataSerialPort, uartPortBaudrate);

    syncPatternUINT64 = typecast(uint16([hex2dec('0102'),hex2dec('0304'),hex2dec('0506'),hex2dec('0708')]),'uint64');
    syncPatternUINT8 = typecast(uint16([hex2dec('0102'),hex2dec('0304'),hex2dec('0506'),hex2dec('0708')]),'uint8');
    
    frameHeaderStructType = struct(...
        'sync',             {'uint64', 8}, ... % See syncPatternUINT64 below
        'version',          {'uint32', 4}, ... % 
        'packetLength',     {'uint32', 4}, ... % In bytes, including header
        'platform',         {'uint32', 4}, ... %
        'frameNumber',      {'uint32', 4}, ... % Starting from 1
        'timeinCPUcycles',  {'uint32', 4}, ... % Not used
        'numDetectObject',  {'uint32', 4}, ... % 
        'numTLVs' ,         {'uint32', 4}, ... % Number of TLVs in this frame
        'subframe',         {'uint32', 4});    % Header checksum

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

    
    % KNS - 60Low Point struct for TLV -MMWDEMO_OUTPUT_MSG_DETECTED_POINTS 
    % 4 bytes each - x, y, z and Doppler 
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
    indexLengthInBytes = 1;
end %end of if(liveDemoFlag == true)

exitRequest = 0;
lostSync = 0;
gotHeader = 0;
outOfSyncBytes = 0;
runningSlow = 0;
bytesAvailableMax = 0;
dspLoadMax = 0;
uartTxMax = 0;

hPlotCloudHandleAll = [];
hPlotPoints3D = [];

skipProcessing = 0;
frameNum = 1;
targetFrameNum = 1;
frameNumLogged = 1;
recordingEnabled = 0;
ZoneCountOccupied = 0;

pointCloud = single(zeros(5,0));
point3D = single(zeros(3,0));
count1 = 0;
count2 = 0;

if(liveDemoFlag == false)
    matlabFileName = ['fHistRT_', num2str(fileLoop, '%04d'), '.mat'];
    if(isfile(matlabFileName))
        load(matlabFileName,'fHist');
        disp(['Loading data from ', matlabFileName, ' ...']);            
    else
        disp('Exiting');
        return;
    end
end

while(1)
    while (lostSync == 0)
        prevRecord = recordingEnabled;
        recordingEnabled = get(hRbRecord, 'Value');
        if (prevRecord == 0) && (recordingEnabled == 1) %user just enabled recording
            frameNum = 1;
        end

        if (liveDemoFlag == true)
            frameStart = tic;
            fHist(frameNum).timestamp = frameStart;

            if(gotHeader == 0)
                % Read the header first
                [rxHeader, byteCount, outOfSyncBytes, rxOutOfSyncBytes] = readFrameHeader(hDataSerialPort, frameHeaderLengthInBytes, syncPatternUINT8);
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
                        disp(char(rxOutOfSyncBytes(1:outOfSyncBytes))');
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
                    disp(['TLV type ', num2str(tlvType),' TLV Length ', num2str(tlvLength)]);
                    if (tlvLength + offset > dataLength)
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
                                pointCloud = [x'; y'; z'; doppler'; snr'];
                                point3D = transformation_xyz(pointCloud, Params.sensorPosition);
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
                                end 
                                offset = offset + valueLength;
                            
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
                            
                        case MMWDEMO_OUTPUT_MSG_RANGE_DOPPLER_HEAT_MAP
                            rangeDopplerHeat = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'uint32'));
                            rangeDopplerHeat = reshape(rangeDopplerHeat,...
                                                                Params.dataPath.numDopplerBins,...
                                                                Params.dataPath.numValidRangeBins);
                            offset = offset + valueLength;
                            
                            if ~exist('myFigRngDopHeatmap','var')
                                
                                myFigRngDopHeatmap = figure;
                                myFigRngDopHeatmapPlot = surf((0:Params.dataPath.numValidRangeBins-1)*Params.dataPath.rangeResolutionMeters,...
                                                              (-Params.dataPath.numDopplerBins/2:Params.dataPath.numDopplerBins/2-1)*Params.dataPath.dopplerResolutionMps,...
                                                              ones(Params.dataPath.numDopplerBins, Params.dataPath.numValidRangeBins));
                                ylabel('Doppler (m/s)')
                                xlabel('Range (m)')
                                view(2);
                                shading interp;
                            end
                            %plot Range-Doppler Heatmap
                            %rangeDopplerHeat(1,1)=1;
                            rangeDopplerHeat = max(rangeDopplerHeat, ones(size(rangeDopplerHeat)));
                            rangeDopplerHeat1 = 20*log10(rangeDopplerHeat);
                            set(myFigRngDopHeatmapPlot, 'zData', fftshift(rangeDopplerHeat1,1));

                        case MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MAJOR
                            rngProfileMajor = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'uint32'));
                            rngProfileMajor(rngProfileMajor==0) = 1;
                            offset = offset + valueLength;
                        case MMWDEMO_OUTPUT_EXT_MSG_RANGE_PROFILE_MINOR
                            rngProfileMinor = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'uint32'));
                            offset = offset + valueLength;

                        case MMWDEMO_OUTPUT_EXT_MSG_STATS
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

                            if (benchmarkAnalysis == true)
                                benchmarksDescrCurr = "interFrameTime read";
                                benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
                                fHist(frameNum).benchmarks(benchmarkCnt) = sensorTimingInfo.interFrameProcessingTime_usec;
                                fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
                                benchmarksDescrCurr = "uartTime read";
                                benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
                                fHist(frameNum).benchmarks(benchmarkCnt) = sensorTimingInfo.transmitOutputTime_usec;
                                fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;                                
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



                        case MMWDEMO_OUTPUT_EXT_MSG_CLASSIFIER_INFO
                            targetPredictions = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'uint8'));
                            targetPredictions = reshape(targetPredictions,2,[]).'; %Row: [prediction[0] prediction[1]]
                            targetPredictions = targetPredictions(:,1:2)/128; %Predictions received in Q7 format
                            offset = offset + valueLength;
                            
                            for n=1:size(targetPredictions,1)
                                % Track IDs are aligned with the tracker
                                tid = TID(n)+1;
                                predictionHist(tid).targetPredictionsBuf = circshift(predictionHist(tid).targetPredictionsBuf, -1, 1);
                                predictionHist(tid).targetPredictionsBuf(end,:) = targetPredictions(n,:);
                            end

                        case MMWDEMO_OUTPUT_EXT_MSG_RX_CHAN_COMPENSATION_INFO
                            rcChcomp = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'single'));
                            rxChanCompText = sprintf('compRangeBiasAndRxChanPhase %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f\n', rcChcomp);
                            offset = offset + valueLength;
                        
                        case MMWDEMO_OUTPUT_EXT_MSG_NEAR_RNG_XTALK_MITIGATION_INFO
                            nearRngXtalkBins = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'int32'));
                            nearRngXtalkBins = reshape(nearRngXtalkBins,...
                                                       2,...
                                                       (Params.calibDcRangeSig.numNearEndRngBins + Params.calibDcRangeSig.numTransitionRngBins),...
                                                       Params.dataPath.numTxAnt * Params.dataPath.numRxAnt);
                            for kk = 1:(Params.calibDcRangeSig.numNearEndRngBins + Params.calibDcRangeSig.numTransitionRngBins)
                                fprintf('nearRngSig %d  %d %d %d %d %d %d %d %d %d %d %d %d \n', kk-1, nearRngXtalkBins(:,kk,:));
                            end
                            offset = offset + valueLength;

                        case MMWDEMO_OUTPUT_EXT_MSG_NEAR_RNG_XTALK_MITIGATION_MAGNITUDE_INFO
                            nearRngXtalkMagnitudeBins = double(typecast(uint8(rxData(offset+1: offset+valueLength)),'single'));
                            for kk = 1:(Params.calibDcRangeSig.numNearEndRngBins + Params.calibDcRangeSig.numTransitionRngBins)
                                fprintf('nearRngMagSig %d %.5f\n', kk-1, nearRngXtalkMagnitudeBins(kk));
                            end
                            offset = offset + valueLength;

                        case MMWDEMO_OUTPUT_EXT_MSG_TARGET_LIST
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
                                S(:,n)  = typecast(uint8(rxData(offset+1:offset+36)),'single');     %9x4=36bytes
                                offset = offset + 36;
                                EC(:,n) = typecast(uint8(rxData(offset+1:offset+64)),'single');     %4x4x4=64bytes
                                offset = offset + 64;
                                G(n)    = typecast(uint8(rxData(offset+1:offset+4)),'single');      %1x4=4bytes
                                offset = offset + 4;
                                Conf(n) = typecast(uint8(rxData(offset+1:offset+4)),'single');      %1x4=4bytes
                                offset = offset + 4;
                                tPos(:,n) = scene.RotZ_TW*scene.RotX_TW*S(1:3,n);
                                tPos(3,n) = tPos(3,n) + scene.sensorPos(3);
                            end
                        
                        case MMWDEMO_OUTPUT_EXT_MSG_TARGET_INDEX
                            % Target Index TLV
                            numIndices = valueLength/indexLengthInBytes;
                            mIndex = typecast(uint8(rxData(offset+1:offset+numIndices)),'uint8');
                            offset = offset + valueLength;
                        
                        case MMWDEMO_OUTPUT_EXT_MSG_MICRO_DOPPLER_RAW_DATA
                            microDopplerBuf = typecast(uint8(rxData(offset+1:offset+valueLength)),'single');
                            offset = offset + valueLength;
                            microDopplerBuf = reshape(microDopplerBuf, Params.dataPath.numDopplerBins, numTargets);
                            
                            for n = 1:numTargets
                                % Track IDs are aligned with the tracker
                                tid = TID(n)+1;

                                % Circularly shift the buffer
                                microDopplerHeatmap(:,:,tid) = circshift(microDopplerHeatmap(:,:,tid),-1,2);

                                % Fill the buffer with the new data
                                microDopplerHeatmap(:,end,tid) = microDopplerBuf(:,n);
                            end
                            
                        case MMWDEMO_OUTPUT_EXT_MSG_MICRO_DOPPLER_FEATURES
                            microDopplerFeaturesBuf = typecast(uint8(rxData(offset+1:offset+valueLength)),'single');
                            offset = offset + valueLength;
                            microDopplerFeaturesBuf = reshape(microDopplerFeaturesBuf, numFeaturesPerTarget, numTargets);
                            
                            for n = 1:numTargets
                                % Track IDs are aligned with the tracker
                                tid = TID(n)+1;

                                % Circularly shift the buffer
                                microDopplerFreqLow(:,tid)    = circshift(microDopplerFreqLow(:,tid),-1,1);
                                microDopplerFreqUp(:,tid)     = circshift(microDopplerFreqUp(:,tid),-1,1);
                                microDopplerFreqMean(:,tid)   = circshift(microDopplerFreqMean(:,tid),-1,1);
                                microDopplerFreqMedian(:,tid) = circshift(microDopplerFreqMedian(:,tid),-1,1);
                                microDopplerBwPwr(:,tid)      = circshift(microDopplerBwPwr(:,tid),-1,1);
                                microDopplerEntropy(:,tid)    = circshift(microDopplerEntropy(:,tid),-1,1);
                                
                                % Fill the buffer with the new data
                                microDopplerFreqLow(end,tid)    = microDopplerFeaturesBuf(1,n);
                                microDopplerFreqUp(end,tid)     = microDopplerFeaturesBuf(2,n);
                                microDopplerFreqMean(end,tid)   = microDopplerFeaturesBuf(4,n);
                                microDopplerFreqMedian(end,tid) = microDopplerFeaturesBuf(5,n);
                                microDopplerBwPwr(end,tid)      = microDopplerFeaturesBuf(3,n);
                                microDopplerEntropy(end,tid)    = microDopplerFeaturesBuf(6,n);
                            end
                            
                        case MMWDEMO_OUTPUT_MSG_DETECTED_POINTS_SIDE_INFO_FLOAT
                            num_points_in_TLV = valueLength/pointStructXYZ_sideinfo_LengthinBytes;
                            if (num_points_in_TLV >0)
                                % copy the points to a structure 
                                pointCloudXYZTemp_sideinfo = typecast (typecast(uint8(rxData(offset+1: offset+valueLength)),'uint8'), 'uint16');
                                snr = 0.1 * single(pointCloudXYZTemp_sideinfo(1:2:(num_points_in_TLV*2)));
                                noise = single(pointCloudXYZTemp_sideinfo(2:2:(num_points_in_TLV*2)));
                            end                                  
                            pointCloud = [x; y; z; doppler; snr];
                            point3D = transformation_xyz(pointCloud, Params.sensorPosition);
                            offset = offset + valueLength;
                        
                        case MMWDEMO_OUTPUT_EXT_MSG_VITALSPC
                            pDataInVitals = typecast(uint8(rxData(offset+1:offset+valueLength)),'int16');
                            offset = offset + valueLength;
                            
                            % Update the real-imaginary sequence
                            pDataInVitals = single(pDataInVitals);
                            pDataInVitals = reshape(pDataInVitals,2,[]);
                            pDataInVitals = flip(pDataInVitals,1);
                            pDataInVitals = reshape(pDataInVitals,1,[]);

                            % Circularly shift the buffer and fill the buffer with the new data
                            pDataInVitalsBuf = circshift(pDataInVitalsBuf,-1,2);
                            pDataInVitalsBuf(:,end) = pDataInVitals;
                            vitalsBufCounter = vitalsBufCounter + 1;
                            if vitalsBufCounter>VS_TOTAL_FRAME
                                vitalsBufAvailable = 1;
                            end

                        otherwise
                            reason = 'TLV Type is wrong';
                            lostSync = 1;
                            break;
                    end
                end
            end
            % Benchmark point
            if (benchmarkAnalysis == true)
                benchmarksDescrCurr = "TLVs parsed";
                benchmarkCnt = find(strcmp(benchmarksDescrList,benchmarksDescrCurr));
                fHist(frameNum).benchmarks(benchmarkCnt) = 1000*toc(frameStart);
                fHist(frameNum).benchmarksDescr(benchmarkCnt) = benchmarksDescrCurr;
            end

            if (numInputPoints == 0)
                pointCloud = single(zeros(5,0));
                point3D = single(zeros(4,0));
            end

            numOutputPoints = size(pointCloud,2);

            % Store Point cloud
            if (recordingEnabled == 1)
                fHist(frameNum).numInputPoints = numInputPoints;
                fHist(frameNum).numOutputPoints = numOutputPoints;    
                fHist(frameNum).pointCloud = pointCloud;
                fHist(frameNum).indexArray = mIndex;
            end

        else
            % liveDemoFlag = false
            if (frameNum == 100)
                disp(frameNum);
            end
            
            targetFrameNum = fHist(frameNum).targetFrameNum;
            frameHeader = fHist(frameNum).header;

            bytesAvailable = fHist(frameNum).bytesAvailable;
            numOutputPoints = fHist(frameNum).numOutputPoints;

            pointCloud = fHist(frameNum).pointCloud;
            point3D = transformation_xyz(pointCloud, Params.sensorPosition);            
        end

        if (get(hRbCount, 'Value') == 1)
            if (countState == 0) %init counts for counting
                countFrames = 0;
                countState = 1;
                zCount = zeros(1, Params.numZones);
            end

            countPause = get(hRbPause, 'Value');
        else
            countState = 0;
            countPause = 0;
        end        


        %-------------------------------------------------------
        % Process and Plot pointCloud data
        %-------------------------------------------------------

        % Assign (map) detected points to the defined zone cuboids
        [zoneMap, xLoc, yLoc, zLoc] = zone_assign(numOutputPoints, point3D, Params.numZones, Params.zone);
        inZonePointInd = (sum(zoneMap, 2) > 0);

        % Run the VOD state machine to yield occupancy status
        [ZoneCountOccupied, tracker] = occupancyDetection(Params.numZones, tracker, point3D, zoneMap, Params.stateMach);
        
        % Display the top display panel
        if (topButtonNewValue == 2)
            car_display(hFigure(2), tracker, totNumRows, car_xscale, zone_pos, frameNum);
        end
                  
        % Display the bottom display panel
        if totNumRows < 3
            switch botButtonNewValue
                case 2, incabin_detectionDisplay(hFigure(3), xLoc, yLoc, zLoc, inZonePointInd, tracker, Params.zone, Params.intBound);
                case 3, zone_display(hFigure(3), Params.zone, xLoc, yLoc, zLoc, 1);
                case 4, zone_display(hFigure(3), Params.zone, xLoc, yLoc, zLoc, 2);
                case 5, snr_display(hFigure(3), tracker, Params.numZones, Params.stateMach{1}.overloadThreshold);
                otherwise
            end
        else 
            switch botButtonNewValue            
                case 2, incabin_detectionDisplay(hFigure(3), xLoc, yLoc, zLoc, inZonePointInd, tracker, Params.zone, Params.intBound);
                case 3, zone_display(hFigure(3), Params.zone, xLoc, yLoc, zLoc, 1);
                case 4, zone_display(hFigure(3), Params.zone, xLoc, yLoc, zLoc, 2);
                case 5, zone_display(hFigure(3), Params.zone, xLoc, yLoc, zLoc, 3);
                case 6, snr_display(hFigure(3), tracker, Params.numZones, Params.stateMach{1}.overloadThreshold);
                otherwise
            end
        end
        if (countState == 1) %update zone counts if counting
            countFrames = countFrames + 1;
            for idx = 1:Params.numZones
                zCount(idx) = zCount(idx) + tracker(idx).state;
            end
        end

        if (liveDemoFlag == true)
            fHist(frameNum).benchmarks(4) = 1000*toc(frameStart);        
        end

        %ind = mIndex < 200;

        string{1} = sprintf('Frame #%d, (%d)', frameNum, targetFrameNum);
        string{2} = sprintf('Power (mW): %4.1f', sensorPowerInfo.meanPower);

        if (countState == 1)
            if (countPause == 0)
                string{3} = sprintf('Zone:  Occupied:   Frames:   Count:');
                for idx = 1:Params.numZones
                   string{3+idx} = sprintf('     %d          %d          %d          %d', idx, tracker(idx).state, countFrames, zCount(idx));
                end                 
            end
        else
            string{3} = sprintf('Zone:  Occupied:   Points:   SNR:');
            for idx = 1:Params.numZones
               string{3+idx} = sprintf('    %d          %d           %2d        %4.1f', idx, tracker(idx).state, tracker(idx).numPoints, tracker(idx).avgSnr);
            end                 
        end

        set(hStatGlobal(1),'String',string{1});
        set(hStatGlobal(2),'String',string{2});
        set(hStatGlobal(3),'String',string{3});

        for idx = 1:Params.numZones
            if (tracker(idx).freeze == 0)
                set(hStatGlobal(3+idx),'String',string{3+idx}, 'Color', 'Black');
            else
                set(hStatGlobal(3+idx),'String',string{3+idx}, 'Color', 'Red');
            end
        end

        if (getappdata(hPbExit, 'exitKeyPressed') == 1) 
            if (recordingEnabled)
                matlabFileName = ['fHistRT_', num2str(fileLoop, '%04d'), '.mat'];
                fHist = fHist(1:frameNum);
                save(matlabFileName,'fHist');        
                disp(['Saving data in ', matlabFileName, ' ...']);
            end
            disp('Exiting');
            close all;
            return;
        end
        
        frameNum = frameNum + 1;

        if (frameNum > fileFrameSize)
            if (liveDemoFlag == true)               
                if (recordingEnabled == 1)
                    matlabFileName = ['fHistRT_', num2str(fileLoop, '%04d'), '.mat'];
                    save(matlabFileName,'fHist');
                    disp(['Saving data in ', matlabFileName, ' ...']);
                    fHist = repmat(frameStatStruct, 1, fileFrameSize);
                end
            else
                matlabFileName = ['fHistRT_', num2str(fileLoop + 1, '%04d'), '.mat'];
                if(isfile(matlabFileName))
                    load(matlabFileName,'fHist');
                    disp(['Loading data from ', matlabFileName, ' ...']);
                else
                    disp('Exiting');
                    return;                    
                end
            end
            frameNum = 1;
            fileLoop = fileLoop + 1;
        end       
        
        if ((liveDemoFlag == false) && (frameNum == length(fHist)))
            return;
        end
       
        if(bytesAvailable > 32000)
            runningSlow  = 1;
        elseif(bytesAvailable < 1000)
            runningSlow = 0;
        end
        
        if(runningSlow)
            % Don't pause, we are slow
        else
            pause(0.02);
        end
    end
    
    lostSyncTime = tic;
    bytesAvailable = hDataSerialPort.BytesAvailable;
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
clear hDataSerialPort;


%Display Chirp parameters in table on screen
function h = displayChirpParams(Params, Position, Parent)

    dat =  {'Start Frequency (Ghz)', Params.profileCfg.startFreq;...
            'Slope (MHz/us)', Params.profileCfg.freqSlopeConst;...   
            'Samples per chirp', Params.profileCfg.numAdcSamples;...
            'Chirps per frame',  Params.dataPath.numChirpsPerFrame;...
            'Frame duration (ms)',  Params.frameCfg.framePeriodicity;...
            'Sampling rate (Msps)', Params.profileCfg.digOutSampleRate / 1000;...
            'Bandwidth (GHz)', Params.profileCfg.freqSlopeConst * Params.profileCfg.numAdcSamples /...
                               Params.profileCfg.digOutSampleRate;...
            'Range resolution (m)', Params.dataPath.rangeResolutionMeters;...
            'Velocity resolution (m/s)', Params.dataPath.dopplerResolutionMps;...
            'Number of Rx (MIMO)', Params.dataPath.numRxAnt; ...
            'Number of Tx (MIMO)', Params.dataPath.numTxAnt;};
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

function [] = dispError()
    disp('Serial Port Error!');
end

function exitPressFcn(hObject, ~)
    setappdata(hObject, 'exitKeyPressed', 1);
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
function CS = validateChecksum(header)
    h = typecast(uint8(header),'uint16');
    a = uint32(sum(h));
    b = uint16(sum(typecast(a,'uint16')));
    CS = uint16(bitcmp(b));
    %KNS - hack make CS =0 
    CS = 0;
end

function [y] = pow2roundup (x)
    y = 1;
    while x > y
        y = y * 2;
    end
end


function clear_display(figureTab)

    axes('parent', figureTab);
    cla reset;
%    clf;
end


function initialize_occupancy_display(figureTab, Params, xscale)
    global car_bg;
    global person;
    global person2;
    global empty1;
    global empty2;
    global bg_row;
    global bg_col;
    global intruder;

    if (Params.totNumRows == 3)
        car_bg = imread('car_3row.png');
    else
        car_bg = imread('car_w_proximityzones.jpg');
    end
    empty1 = imread('empty1.png');
    empty2 = imread('empty2.png');
    person = imread('person.png');
    person2 = imread('person_wht.png');
    intruder = imread('intruder_alarm.jpg');

    [bg_row, bg_col, bg_numClr] = size(car_bg);

    xstart = (1 - xscale) / 2;

    % This creates the 'background' axes
    ax = axes('parent', figureTab, 'units', 'normalized', 'position',[xstart 0 xscale 1]);

    % Move the background axes to the bottom
    uistack(ax,'bottom');
    % Load in a background image and display it using the correct colors
    hi = imagesc(car_bg);
    % Turn the handlevisibility off so that we don't inadvertently plot into the axes again
    % Also, make the axes invisible
    set(ax,'handlevisibility','off', 'visible','off');
    set(ax,'visible', 'off', 'YTick',[],'XTick',[]);
    set(ax,'Color','none');
end

function bg_bottom_selection(source, event)
    global topButtonNewValue;
    global botButtonNewValue;
    global botbt;
    global totNumRows;

    oldValue = botButtonNewValue;

    if totNumRows < 3
        switch event.NewValue.String
            case 'Pause Display',   botButtonNewValue = 1;
            case '2D Point Cloud',  botButtonNewValue = 2;
            case '3D Zones Row 1',  botButtonNewValue = 3;
            case '3D Zones Row 2',  botButtonNewValue = 4;
            case 'Avg Zone SNR',    botButtonNewValue = 5;
            otherwise, botButtonNewValue = 1;
        end
    else
        switch event.NewValue.String
            case 'Pause Display',   botButtonNewValue = 1;
            case '2D Point Cloud',  botButtonNewValue = 2;
            case '3D Zones Row 1',  botButtonNewValue = 3;
            case '3D Zones Row 2',  botButtonNewValue = 4;
            case '3D Zones Row 3',  botButtonNewValue = 5;
            case 'Avg Zone SNR',    botButtonNewValue = 6;
            otherwise, botButtonNewValue = 1;
        end
    end
end


function point3D = transformation(pointCloud, sensorPosition)

        range = pointCloud(1,:);
        azim  = pointCloud(2,:);
        elev  = pointCloud(3,:);    
        snr   = pointCloud(5,:);

        % Transformation from spherical to
        % cartesian for front mounted sensor
        x = range.*cos(elev).*sin(azim);
        y = range.*cos(elev).*cos(azim);
        z = range.*sin(elev);
        %% rotate back into front mounting position.
        yzRot = sensorPosition.yzRot;
        xyRot = sensorPosition.xyRot;
        xzRot = sensorPosition.xzRot;
        % rotation in yz plane
        y_ = [ cosd(yzRot), sind(yzRot)] * [y; z];
        z_ = [ -sind(yzRot), cosd(yzRot)] * [y; z];
        % rotation in xy plane
        x_ = [ cosd(xyRot), sind(xyRot)] * [x; y_];
        y_ = [ -sind(xyRot), cosd(xyRot)] * [x; y_];
        % rotation in xz plane
        x_ = [ cosd(xzRot), sind(xzRot)] * [x_; z_];
        z_ = [ -sind(xzRot), cosd(xzRot)] * [x_; z_];

        % sensor mounting position adjustment                               
        x_ = x_ + sensorPosition.xOffset;  % offset in left and right
        y_ = y_ + sensorPosition.yOffset;  % offset in front and back
        z_ = z_ + sensorPosition.zOffset;  % Height of the sensor above the floorboard

        point3D = [x_; y_; z_; snr];
end

function [Params, scene] = calcZoneAndSceneBoundary(Params)
scene.minZ = 0; %floor
scene.maxZ = 1.4; % vehicle ceiling
scene.minX = 999.9;
scene.maxX =-999.9;
scene.minY = 999.9;
scene.maxY =-999.9;

for idx = 1:Params.numZones
    zoneMinX =  999.9;
    zoneMaxX = -999.9;
    zoneMinY =  999.9;
    zoneMaxY = -999.9;

    for cIdx = 1:Params.zone(idx).numCuboids
        % First, sanity check the cuboid
        if (Params.zone(idx).cuboid(cIdx).x(1)) > (Params.zone(idx).cuboid(cIdx).x(2))
            temp = Params.zone(idx).cuboid(cIdx).x(1);
            Params.zone(idx).cuboid(cIdx).x(1) = Params.zone(idx).cuboid(cIdx).x(2);
            Params.zone(idx).cuboid(cIdx).x(2) = temp;
        end
        if (Params.zone(idx).cuboid(cIdx).y(1)) > (Params.zone(idx).cuboid(cIdx).y(2))
            temp = Params.zone(idx).cuboid(cIdx).y(1);
            Params.zone(idx).cuboid(cIdx).y(1) = Params.zone(idx).cuboid(cIdx).y(2);
            Params.zone(idx).cuboid(cIdx).y(2) = temp;
        end
        if (Params.zone(idx).cuboid(cIdx).z(1)) > (Params.zone(idx).cuboid(cIdx).z(2))
            temp = Params.zone(idx).cuboid(cIdx).z(1);
            Params.zone(idx).cuboid(cIdx).z(1) = Params.zone(idx).cuboid(cIdx).z(2);
            Params.zone(idx).cuboid(cIdx).z(2) = temp;
        end
        % zg: now it is rotated to the front mount, so z value can be
        % higher than the sensor mounting height. And it is possible to
        % check close to footwell area
        %if (Params.zone(idx).cuboid(cIdx).z(1) < 0.0)  || (Params.zone(idx).cuboid(cIdx).z(2) > sensor.height)
        %    fprintf('Error in zone %d cuboid %d definition\n', idx, cIdx);
        %    return;
        %end
        if (scene.minX > Params.zone(idx).cuboid(cIdx).x(1))
            scene.minX = Params.zone(idx).cuboid(cIdx).x(1);
        end
        if (scene.maxX < Params.zone(idx).cuboid(cIdx).x(2))
            scene.maxX = Params.zone(idx).cuboid(cIdx).x(2);
        end
        if (scene.minY > Params.zone(idx).cuboid(cIdx).y(1))
            scene.minY = Params.zone(idx).cuboid(cIdx).y(1);
        end
        if (scene.maxY < Params.zone(idx).cuboid(cIdx).y(2))
            scene.maxY = Params.zone(idx).cuboid(cIdx).y(2);
        end

        if (zoneMinX > Params.zone(idx).cuboid(cIdx).x(1))
            zoneMinX = Params.zone(idx).cuboid(cIdx).x(1);
        end
        if (zoneMaxX < Params.zone(idx).cuboid(cIdx).x(2))
            zoneMaxX = Params.zone(idx).cuboid(cIdx).x(2);
        end
        if (zoneMinY > Params.zone(idx).cuboid(cIdx).y(1))
            zoneMinY = Params.zone(idx).cuboid(cIdx).y(1);
        end
        if (zoneMaxY < Params.zone(idx).cuboid(cIdx).y(2))
            zoneMaxY = Params.zone(idx).cuboid(cIdx).y(2);
        end
    end

    Params.zone(idx).x_start = zoneMinX;
    Params.zone(idx).x_len = zoneMaxX - zoneMinX;
    Params.zone(idx).y_start = zoneMinY;
    Params.zone(idx).y_len = zoneMaxY - zoneMinY;
end
end

function point3D = transformation_xyz(pointCloud, sensorPosition)

        x = pointCloud(1,:);
        y  = pointCloud(2,:);
        z  = pointCloud(3,:);    
        snr   = pointCloud(5,:);

%         % Transformation from spherical to
%         % cartesian for front mounted sensor
%         x = range.*cos(elev).*sin(azim);
%         y = range.*cos(elev).*cos(azim);
%         z = range.*sin(elev);
        %% rotate back into front mounting position.
        yzRot = sensorPosition.yzRot;
        xyRot = sensorPosition.xyRot;
        xzRot = sensorPosition.xzRot;
        % rotation in yz plane
        y_ = [ cosd(yzRot), sind(yzRot)] * [y; z];
        z_ = [ -sind(yzRot), cosd(yzRot)] * [y; z];
        % rotation in xy plane
        x_ = [ cosd(xyRot), sind(xyRot)] * [x; y_];
        y_ = [ -sind(xyRot), cosd(xyRot)] * [x; y_];
        % rotation in xz plane
        x_ = [ cosd(xzRot), sind(xzRot)] * [x_; z_];
        z_ = [ -sind(xzRot), cosd(xzRot)] * [x_; z_];

        % sensor mounting position adjustment                               
        x_ = x_ + sensorPosition.xOffset;  % offset in left and right
        y_ = y_ + sensorPosition.yOffset;  % offset in front and back
        z_ = z_ + sensorPosition.zOffset;  % Height of the sensor above the floorboard

        point3D = [x_; y_; z_; snr];
end

% A wrapper function to read data from serial
function [dataRead, countRead] = readSerial(device, count, datatype)
    dataRead = read(device, count, datatype);
    dataRead = cast(dataRead,datatype);
    countRead = length(dataRead);
end

% Read the frame header
function [rxHeader, byteCount, outOfSyncBytes, rxOutOfSyncBytes] = readFrameHeader(hDataSerialPort, frameHeaderLengthInBytes, syncPatternUINT8)
    lostSync = 1;
    outOfSyncBytes = 0;
    rxOutOfSyncBytes = uint8(zeros(500,1));
    while(lostSync)
        syncPatternFound = 1;
        for n=1:8          
            [rxByte, byteCount] = readSerial(hDataSerialPort, 1, 'uint8');
            if(rxByte ~= syncPatternUINT8(n))
                syncPatternFound = 0;
                outOfSyncBytes = outOfSyncBytes + 1;
                rxOutOfSyncBytes(outOfSyncBytes+1) = rxByte;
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