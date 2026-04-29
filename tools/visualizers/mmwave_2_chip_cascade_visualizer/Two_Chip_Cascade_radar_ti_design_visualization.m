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
 function Two_Chip_Cascade_radar_ti_design_visualization(data_port, user_port, load_cfg, filename_cfg)

global y_max_dist x_max_dist z_max_dist vel_max;
global rangeStep dopplerStep

if contains(filename_cfg,'short')
    rangeStep = 0.0879;  % meters
    dopplerStep = 0.0373;
    y_max_dist =  15;
    x_max_dist = 15;
    z_max_dist = 3;
    vel_max = 10;
elseif contains(filename_cfg, 'verylong')
    rangeStep = 1.4938;  % meters
    dopplerStep = 0.1522;
    y_max_dist =  258;
    x_max_dist = 70;
    z_max_dist = 20;
    vel_max = 19.48;  %meters/sec
elseif contains(filename_cfg, 'long')
    rangeStep = 0.879;  % meters
    dopplerStep = 0.1409;
    y_max_dist =  151;
    x_max_dist = 30;
    z_max_dist = 20;
    vel_max = 36.75; %meters/sec
end


dimensions.max_dist_y = y_max_dist; % meters
dimensions.max_dist_x = x_max_dist; % meters
dimensions.max_dist_z = z_max_dist; % meters
dimensions.max_vel = vel_max; % meters/sec

record_options.replay = 0; 
record_options.filename_rec = '';
record_options.filename_rep = '';
record_options.record = 0; 

if isstring(data_port),     data_port = str2double(data_port); end
if isstring(user_port),     user_port = str2double(user_port); end
if isstring(load_cfg),     load_cfg = str2double(load_cfg); end

% reinitialize COM port connections
if load_cfg
    result = load_config(user_port, filename_cfg, 0);
    if result ~= 1
        if result == -1
           errordlg([{['Could not open port ' num2str(user_port) '. Please note down'], 'the User/Data port from the Device', 'Manager'}]);
        elseif result == -2
           errordlg('Incorrect demo. Make sure you have flashed the Two Chip Cascade TI Reference Design demo on the AM273x Device.', 'Invalid Command');
        end
        return;
    end 
end


if record_options.replay == 0
    read_serial_port_and_plot_object_location(data_port, dimensions, record_options);
else
    read_dat_file_and_plot(record_options.filename_rep, dimensions);
end
end

