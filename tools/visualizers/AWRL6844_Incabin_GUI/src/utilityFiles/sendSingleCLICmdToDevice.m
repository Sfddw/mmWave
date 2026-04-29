function hControlSerialPort = sendSingleCLICmdToDevice(hControlSerialPort, cmdname, values)

cliCfg = cmdname;
for i = 1:length(values)
    cliCfg = [cliCfg,' ',num2str(values(i))];
end

% if ~startsWith(cliCfg,'macroDopMapScaleCfg')
%     warning('MDopp CLI not written')
%     return;
% end

notWritten = true;
while notWritten
    writeLineSerial(hControlSerialPort, cliCfg);
    % fprintf('%s\n', cliCfg);
    
    for kk = 1:3
        cc = readline(hControlSerialPort);
        if contains(cc, 'Done')
            % fprintf('%s\n',cc);
            notWritten = false;
            break;
        elseif contains(cc, 'not recognized as a CLI command')
            notWritten = true;
            fprintf('%s\n',cc);
        elseif contains(cc, 'Debug:')
            notWritten = true;
            fprintf('%s\n',cc);
        elseif contains(cc, 'Error')
            notWritten = true;
            fprintf('%s\n',cc);
            return;
        end
    end
end
