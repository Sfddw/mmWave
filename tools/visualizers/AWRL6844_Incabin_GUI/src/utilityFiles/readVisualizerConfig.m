function P = readVisualizerConfig(filePath)
% readVisualizerConfig reads a TI In-Cabin Radar configuration file (.cfg)
% and extracts sensor position, zone definitions, and feature extraction
% parameters into a structured format.
%
% INPUT:
%   filePath - A string containing the full path to the .cfg file.
%
% OUTPUT:
%   P - A struct with the fields:
%       P.sensorPosition (struct): Contains x/y/z offsets and rotations.
%       P.totNumZone (scalar): The total number of defined zones.
%       P.totNumRow (scalar): The number of rows of seats.
%       P.numCuboids (scalar): The number of cuboids defined per zone.
%       P.zoneDef (array of structs): Detailed cuboid definitions for each zone.
%       P.blockLength (scalar): Parameter from featExtrCfg.
%       P.xyOffsetFlag (scalar): Parameter from featExtrCfg.
%       P.dbScanFlag (scalar): Parameter from featExtrCfg.
%       P.dbScan_epsilon (scalar): Parameter from featExtrCfg.
%       P.dbScan_minpts (scalar): Parameter from featExtrCfg.

    % --- 1. Input Validation ---
    if ~exist(filePath, 'file')
        error('readVisualizerConfig:FileNotFound', 'Configuration file not found:\n%s', filePath);
    end

    % --- 2. Initialization ---
    P = struct();
    P.sensorPosition = struct();
    
    % Initialize feature extraction parameters with default NaN values
    P.blockLength = NaN;
    P.xyOffsetFlag = NaN;
    P.dbScanFlag = NaN;
    P.dbScan_epsilon = NaN;
    P.dbScan_minpts = NaN;
    
    % Set fixed parameters based on the new requirements
    P.totNumZone = 5;
    P.totNumRow  = 2;
    P.numCuboids = 3;

    % Pre-allocate the zone definition structure for efficiency
    P.zoneDef = repmat(struct('numCuboids', P.numCuboids, 'cuboid', []), 1, P.totNumZone);
    for i = 1:P.totNumZone
        P.zoneDef(i).cuboid = repmat(struct('def', []), 1, P.numCuboids);
    end

    % --- 3. File Reading and Parsing ---
    fid = fopen(filePath, 'r');
    cleanupObj = onCleanup(@() fclose(fid)); % Ensures file is closed even if an error occurs

    while ~feof(fid)
        line = strtrim(fgetl(fid));

        % Skip empty lines or comment lines
        if isempty(line) || startsWith(line, '%')
            continue;
        end
        
        % Split the line into tokens (command and its values)
        tokens = strsplit(line);
        command = tokens{1};
        
        % Process only the commands we care about
        switch command
            case 'sensorPosition'
                if numel(tokens) >= 6
                    P.sensorPosition.xOffset = str2double(tokens{2});
                    P.sensorPosition.yOffset = str2double(tokens{3});
                    P.sensorPosition.zOffset = str2double(tokens{4});
                    P.sensorPosition.xyRot = str2double(tokens{5}); % azimuthTilt
                    P.sensorPosition.yzRot = str2double(tokens{6}); % elevationTilt
                    P.sensorPosition.xzRot = 0; % Default value
                else
                    warning('Malformed "sensorPosition" line in config file. Skipping.');
                end
                
            case 'cuboidDef'
                if numel(tokens) >= 9
                    zoneIdx = str2double(tokens{2}) + 1; % Convert to 1-based index
                    cuboidIdx = str2double(tokens{3}) + 1; % Convert to 1-based index
                    
                    if zoneIdx <= P.totNumZone && cuboidIdx <= P.numCuboids
                        defData = cellfun(@str2double, tokens(4:9));
                        P.zoneDef(zoneIdx).cuboid(cuboidIdx).def = defData(:)';
                    else
                        warning('Cuboid definition for zone %d, cuboid %d is out of bounds. Skipping.', zoneIdx-1, cuboidIdx-1);
                    end
                else
                    warning('Malformed "cuboidDef" line in config file. Skipping.');
                end
                
            case 'featExtrCfg'
                % <ignore> <blockLength> <xyOffsetFlag> <dbScanFlag> <epsilon> <minpts>
                if numel(tokens) >= 7
                    % Token 2 is ignored as per requirement
                    P.blockLength     = str2double(tokens{3});
                    P.xyOffsetFlag    = str2double(tokens{4});
                    P.dbScanFlag      = str2double(tokens{5});
                    P.dbScan_epsilon  = str2double(tokens{6});
                    P.dbScan_minpts   = str2double(tokens{7});
                else
                    warning('Malformed "featExtrCfg" line in config file. Skipping.');
                end

            case 'macroDopplerCfg'
            if numel(tokens) >= 2
                % <ignore> <ignore> <ignore> <delayLineLen> <ignore>
                % <ignore> <ignore> <ignore>
                P.MDoppDelayLineLen = str2double(tokens{2});
            else
                warning('Malformed "macroDopplerCfg" line in config file. Skipping.');
            end

        end
    end
    
    % --- 4. Post-Processing for Compatibility ---
    % A. Populate the individual x, y, z fields from the 'def' vector
    for zIdx = 1:P.totNumZone
        for cIdx = 1:P.zoneDef(zIdx).numCuboids
            def = P.zoneDef(zIdx).cuboid(cIdx).def;
            if ~isempty(def) && numel(def) == 6
                P.zoneDef(zIdx).cuboid(cIdx).x = def(1:2);
                P.zoneDef(zIdx).cuboid(cIdx).y = def(3:4);
                P.zoneDef(zIdx).cuboid(cIdx).z = def(5:6);
            else
                warning('Definition for zone %d, cuboid %d is missing or invalid.', zIdx, cIdx);
                P.zoneDef(zIdx).cuboid(cIdx).x = [NaN NaN];
                P.zoneDef(zIdx).cuboid(cIdx).y = [NaN NaN];
                P.zoneDef(zIdx).cuboid(cIdx).z = [NaN NaN];
            end
        end
    end
    
    % % B. Call the helper function to calculate overall zone boundaries
    % if exist('calcZoneAndSceneBoundary', 'file')
    %     P.zoneDef = calcZoneAndSceneBoundary(P.zoneDef);
    % else
    %     warning('calcZoneAndSceneBoundary.m not found. Zone boundary calculations will be skipped.');
    % end
end