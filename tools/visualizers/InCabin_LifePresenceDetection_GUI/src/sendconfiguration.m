function finalUartPortBaudrate = sendconfiguration(controlSerialPort, cliCfg, chirpConfigurationFileName, uartPortBaudrate)
    %mmwDemoCliPrompt = char('vodDemo:/>');
    unsupported_commands = {'dynamicRACfarCfg' ...
                            'staticRACfarCfg' ...
                            'dynamicRangeAngleCfg' ...
                            'dynamic2DAngleCfg' ...
                            'staticRangeAngleCfg' ...
                            'antGeometry0' ...
                            'antGeometry1' ...
                            'antPhaseRot' ...
                            'fovCfg' ...
                            'numZones' ...
                            'totNumRows' ...
                            'sensorPosition' ...
                            'occStateMach' ...
                            'interiorBounds' ...
                            'cuboidDef' ...
                            'zoneNeighDef' ...
                            '%'};
    finalUartPortBaudrate = uartPortBaudrate;
    %Send Configuration Parameters to AWR68xx    
    hControlSerialPort = configureControlPort(controlSerialPort, uartPortBaudrate);
    %hDataSerialPort = hControlSerialPort;
    set(hControlSerialPort,'Timeout',10);
    %Send CLI configuration to AWRL6432
    fprintf('Sending configuration from %s file to AWRL6432 ...\n', chirpConfigurationFileName);
    for k=1:length(cliCfg)
        if (length(cliCfg{k}) > 1)

           % check if this commad is in the unsupported list of commands 
           C = strsplit(cliCfg{k});
           if (find(strcmp(unsupported_commands,C{1})))
            % string present in unsupported list. do not send to receiver 
                continue; 
           end
           %fprintf(hControlSerialPort, cliCfg{k});
           writelineslow(hControlSerialPort, cliCfg{k});
           fprintf('%s\n', cliCfg{k});
           %echo = fgetl(hControlSerialPort); % Get an echo of a command
           if (find(strcmp('baudRate', C{1})))
               %delete(hControlSerialPort);
               %hControlSerialPort = configureControlPort(controlSerialPort, str2double(C{2}));
               finalUartPortBaudrate = str2double(C{2});
               set(hControlSerialPort, 'BaudRate', finalUartPortBaudrate);
               pause(.5);  
               continue;
           end           
           %done = fgetl(hControlSerialPort); % Get "Done"
           %prompt = fread(hControlSerialPort, size(mmwDemoCliPrompt,2)); % Get the prompt back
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
    end
    % KNS - Close the serial port after the configuration is sent to receiver. 
    % Reconfigure control UART port as data UART port
    clear hControlSerialPort;    
end

% function writelineslow(sphandle, cliCfg)
%     %configureTerminator(sphandle,0);
%     for n = 1:length(cliCfg)
%         if n~=length(cliCfg)
%             %write(sphandle,cliCfg(n),"char")
%             writebinblock(sphandle,cliCfg(n),'char')
%             pause(0.002);
%         else
%             %configureTerminator(sphandle,'CR/LF');
%             writeline(sphandle,cliCfg(n));
%         end
%     end
% end

function writelineslow(sphandle, cliCfg)
    configureTerminator(sphandle,0);
    for n = 1:length(cliCfg)
        if n~=length(cliCfg)
            write(sphandle,cliCfg(n),"char")
            pause(0.001);
        else
            configureTerminator(sphandle,'CR/LF');
            writeline(sphandle,cliCfg(n));
        end
    end
end
