 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
 %
 %      (C) Copyright 2018-2021 Texas Instruments, Inc.
 %
 %  Redistribution and use in source and binary forms, with or without
 %  modification, are permitted provided that the following conditions
 %  are met:
 %
 %    Redistributions of source code must retain the above copyright
 %    notice, this list of conditions and the following disclaimer.
 %
 %    Redistributions in binary form must reproduce the above copyright
 %    notice, this list of conditions and the following disclaimer in the
 %    documentation and/or other materials provided with the
 %    distribution.
 %
 %    Neither the name of Texas Instruments Incorporated nor the names of
 %    its contributors may be used to endorse or promote products derived
 %    from this software without specific prior written permission.
 %
 %  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 %  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 %  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 %  A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 %  OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 %  SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 %  LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 %  DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 %  THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 %  (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 %  OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 %
 %%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

 function [result] = load_config(comportCliNum, filename_cfg, maintainConnection)

result = 1;
fprintf('Starting UI for mmWave Demo ....\n');

cfg  = fopen(filename_cfg);
cliCfg = {};
i = 1;
while( ~feof(cfg) )
    line = fgetl(cfg);
    if numel(line) 
    if(line(1)~='%')
        cliCfg{i} = line;
        i = i+1;
    end
    end
end


spCliHandle = configureCliPort(comportCliNum);

warning off; %MATLAB:serial:fread:unsuccessfulRead
timeOut = get(spCliHandle,'Timeout');
set(spCliHandle,'Timeout',1);
tStart = tic; numTick = 0;
while 1
    numTick = numTick + 1;
    fprintf(spCliHandle, [char(10) char(13)]);
    cc=fread(spCliHandle,100);
    cc = strrep(strrep(cc,char(10),''),char(13),'');
    if ~isempty(cc)
            break;
    elseif numTick == 10
            clear spCliHandle;
            fprintf(['Cannot connect to port ' num2str(comportCliNum) '....\n']);
            result = -1;
            return;
    end
    pause(0.1);
    toc(tStart);
end
set(spCliHandle,'Timeout', timeOut);
warning on;
%Send CLI configuration to AM273x
fprintf('Sending configuration to AM273x ...\n');
for k=1:length(cliCfg)
    fprintf(spCliHandle, cliCfg{k});
    % send newline along with CLI command string
    fprintf(spCliHandle, [char(10) char(13)]);

    if isempty(strrep(strrep(cliCfg{k},char(9),''),char(32),''))
        continue;
    end
    if strcmp(cliCfg{k}(1),'%')
        continue;
    end
    fprintf('%s\n', cliCfg{k});
    for kk = 1:7 %TODO refine this number later
        cc = fgetl(spCliHandle);
        if contains(cc,'Done')
            fprintf('%s\n',cc);
            break;
        elseif ~isempty(strfind(cc, 'not recognized as a CLI command'))
            fprintf('%s\n',cc);
            result = 1;
            break;
        else
            fprintf('%s\n',cc);
        end
    end


end
if maintainConnection == 1
    numTries = 14; 
    while(numTries > 0); 
        cc = fgetl(spCliHandle);
        fprintf('%s\n',cc);
        pause(0.5);
        numTries = numTries - 1;
    end
end
clear spCliHandle;
end


function [sphandle] = configureCliPort(comportPnum)
    comportnum_str = ['COM' num2str(comportPnum)];
    sphandle = serialport(comportnum_str,115200);
    set(sphandle,'Parity','none')
    configureTerminator(sphandle,'LF')
return
end
