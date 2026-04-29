function [controlPort, dataPort, configFileName, loadConfig, showVideoChoice, videoSourceId] = configDialog(settingsFileName, showVideoFlag, guiPath)
if nargin<1, settingsFileName = ''; end
if nargin<2, showVideoFlag = false; end
if nargin<3, guiPath = ''; end

% Prepare the default settings
showVideoChoice = showVideoFlag;
videoSourceId = 0;

comPortsOptions = 1:100;
comPortChoice = arrayfun(@(c) sprintf('COM%d',c), comPortsOptions, 'UniformOutput', false);
comPortDefaults = comPortsOptions(1:2);

if exist(settingsFileName, 'file')
    [configPathName, configFileName, controlPortNum, dataPortNum] = readSettings(settingsFileName);
else   
    configPathName = [guiPath '\chirpConfigs'];
    configFileName = 'test.cfg';
    controlPortNum = comPortDefaults(1);
    dataPortNum = comPortDefaults(2);
end

% Update the relative path
if strcmp(configPathName(1:2),'.\') || strcmp(configPathName(1:2),'./')
    configPathName = [guiPath '\' configPathName(3:end)];
end
if strcmp(configPathName(1),'\') || strcmp(configPathName(1),'/')
    configPathName = [guiPath '\' configPathName(2:end)];
end

% Update the COM port numbers if needed
if ~isnumeric(controlPortNum) || ~isnumeric(dataPortNum)
    [controlPortNum, dataPortNum] = findDemoComPorts();
    if isempty(controlPortNum) || isempty(dataPortNum)
        controlPortNum = comPortDefaults(1);
        dataPortNum = comPortDefaults(2);
    end
end
    
% Control port selection
hDialog = dialog('Position',[300 300 420 260],'Name','Configuration');
uicontrol('Parent',hDialog,...
    'Style','text',...
    'Position',[20 210 100 40],...
    'HorizontalAlignment','left',...
    'String','Select control port:');

popup_control = uicontrol('Parent',hDialog,...
    'Style','popupmenu',...
    'Position',[20 200 100 30],...
    'String',comPortChoice,...
    'Value', controlPortNum);

% Data port selection
uicontrol('Parent',hDialog,...
    'Style','text',...
    'Position',[140 210 100 40],...
    'HorizontalAlignment','left',...
    'String','Select data port:');

popup_data = uicontrol('Parent',hDialog,...
    'Style','popupmenu',...
    'Position',[140 200 100 30],...
    'String', comPortChoice,...
    'Value', dataPortNum);

% Webcam selection
if (showVideoFlag == true)
    uicontrol('Parent',hDialog,...
        'Style','text',...
        'Position',[20 150 180 40],...
        'HorizontalAlignment','left',...
        'String','Select webcam:');

    availableWebCams = webcamlist;
    popup_camera = uicontrol('Parent',hDialog,...
        'Style','popupmenu',...
        'Position',[20 140 180 30],...
        'String',availableWebCams,...
        'Value',1);

    hWebcamConfig = uicontrol('Parent',hDialog,...
        'Style','checkbox',...
        'String','Enable Webcam',...
        'Position',[220 150 100 20],...
        'Value',0);
else
    uicontrol('Parent',hDialog,...
        'Style','text',...
        'Position',[20 150 200 40],...
        'HorizontalAlignment','left',...
        'String','Video preview disabled!');
end

% Chirp configuration selection
uicontrol('Parent',hDialog,...
    'Style','text',...
    'Position',[20 80 200 40],...
    'HorizontalAlignment','left',...
    'String','Select chirp configuration file:');

hFileName = uicontrol('Parent', hDialog,...
    'Style','text',...
    'Position',[20 60 320 40],...
    'HorizontalAlignment','left',...
    'String', configFileName);

hFileSelect = uicontrol('Parent',hDialog,...
    'Style', 'pushbutton',...
    'Position',[340 85 60 20],...
    'String','Browse',...
    'Callback',@configFileSelect_callback);

setappdata(hFileSelect,'configFileName', [configPathName, '\', configFileName]);

% Load configuration selection
hLoadConfig = uicontrol('Parent',hDialog,...
    'Style','Radio',...
    'String','Load Configuration',...
    'Position',[20 20 160 20],...
    'Value',0);

% Extract the outputs
uicontrol('Parent',hDialog,...
    'Position',[200 20 60 20],...
    'String','Done',...
    'Callback',@done_callback);

% Wait for d to close before running to completion
uiwait(hDialog);

    function [pathname, filename] = configFileSelect_callback (source, ~)
    [filename, pathname] = uigetfile({'*.cfg'},...
        'Select Chirp configuration File', ...
        getappdata(source, 'configFileName'));
    hFileName.String = filename;
    setappdata(source, 'configFileName', [pathname, filename]);
    end
    
    function done_callback (~, ~)
        controlPort = popup_control.Value;
        dataPort = popup_data.Value;
        loadConfig = hLoadConfig.Value;
        configFileName = getappdata(hFileSelect, 'configFileName');
        if (showVideoFlag == true)
            showVideoChoice = hWebcamConfig.Value;
            videoSourceId = popup_camera.Value;
        end
        delete(gcf);
    end
end

%Find COM port numbers for control and data serial ports
function [controlPortNum, dataPortNum] = findDemoComPorts()
    comPortsAvailable = serialportlist("available");
    numPortsAvailable = length(comPortsAvailable);
    
    if numPortsAvailable>=2
        % Assuming the first available port is Control and the second
        % available port is Data. The user can switch if needed
        controlPortNum  = str2double(strtok(comPortsAvailable(1),'COM'));
        dataPortNum     = str2double(strtok(comPortsAvailable(2),'COM'));
    else
        controlPortNum = [];
        dataPortNum = [];
    end
  
end

%Find COM port numbers for control and data serial ports
function [controlPortNum, dataPortNum] = findDemoComPorts2()
    key = 'HKEY_LOCAL_MACHINE\SYSTEM\CurrentControlSet\Enum\USB\';
    [~, vals] = dos(['REG QUERY ' key ' /s /f "FriendlyName" /t "REG_SZ"']);

    offsName = strfind(vals, 'XDS110 Class Application');
    if ~isempty(offsName)
        offsCom = strfind(vals(offsName:end), 'COM');
        offsComNum = offsName + offsCom(1) - 1 + size('COM',2);
        if ~isempty(offsCom) && (offsComNum <= size(vals,2))
            controlPortNum = str2double(vals(offsComNum));
        else
            controlPortNum = [];
        end
    else
        controlPortNum = [];
    end
        

    offsName = strfind(vals, 'XDS110 Class Auxiliary');
    if ~isempty(offsName)
        offsCom = strfind(vals(offsName:end), 'COM');
        offsComNum = offsName + offsCom(1) - 1 + size('COM',2);
        if ~isempty(offsCom) && (offsComNum <= size(vals,2))
            dataPortNum = str2double(vals(offsComNum));
        else
            dataPortNum = [];
        end
    else
        dataPortNum = [];
    end
    
end

