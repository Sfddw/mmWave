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

function guiMonitor = gui_initializer(dim)
    global  load_pointcloud;
	global  load_trackers;
    global load_ransac_filtered_pointclouds;

    %% Setup the main figure
    guiMonitor.detectedObjects = 1; 
    guiMonitor.stats = 0;
    figHnd = figure(1);
    clf(figHnd);
    set(figHnd,'Name','Texas Instruments - Two Chip Cascade Radar Demo','NumberTitle','off','GraphicsSmoothing','off')

    warning off MATLAB:HandleGraphics:ObsoletedProperty:JavaFrame
    jframe=get(figHnd,'javaframe');
    jIcon=javax.swing.ImageIcon('texas_instruments.gif');
    jframe.setFigureIcon(jIcon);
    % set(figHnd, 'MenuBar', 'none');
    set(figHnd, 'Color', [0.8 0.8 0.8]);
    set(figHnd, 'KeyPressFcn', @myKeyPressFcn);
    set(figHnd, 'CloseRequestFcn', @myCloseRequestFcn);


    pause(0.00001);
    set(jframe,'Maximized',1); 
    pause(0.00001);

    guiMonitor.figHnd = figHnd;
    guiMonitor.figHnd.GraphicsSmoothing = 'off'; % disable anti aliasing.

    %% Initalize figures
    % X, Y plot
    guiMonitor.detectedObjectsFigHnd = subplot('Position',[0.08 0.1 0.50 0.8]);
    hold on
    axis equal                    
    axis([-dim.max_dist_x dim.max_dist_x 0 dim.max_dist_y])
    xlabel('Distance along lateral axis (meters)');                  
    ylabel('Distance along longitudinal axis (meters)');
    
    % Populate the plots. 
    guiMonitor.detectedObjectsPlotHndA = plot(inf,inf,'c.', 'Marker', '.','MarkerSize',15); hold on;
    guiMonitor.detectedObjectsPlotHndB = plot(inf,inf,'g.', 'Marker', '.','MarkerSize',10);
    guiMonitor.trackedObjPlotHnd = plot(inf,inf,'c.', 'Marker', 'd','MarkerSize',12, 'LineWidth',2 ); 
    t = linspace(pi/6,5*pi/6,128);
    plotSemiCircularGrid(dim.max_dist_y);
    title('X-Y Scatter Plot')
    set(gca,'Color',[0 0 0.5]);

    %% R, Rd plot
    guiMonitor.detectedObjectsRngDopFigHnd = subplot('Position',[0.618 0.6875 0.375 0.225]);
    hold off
    hold on
    set(gca,'Color',[0 0 0.5]);
    axis([0 dim.max_dist_y -dim.max_vel dim.max_vel])
    xlabel('Range (meters)');
    ylabel('Doppler (m/s)');
    title('Doppler-Range Plot');
    set(gca,'Xcolor',[0.5 0.5 0.5]);
    set(gca,'Ycolor',[0.5 0.5 0.5]);
    guiMonitor.detectedObjectsRngDopPlotHndA = plot(inf,inf,'c.', 'Marker', '.','MarkerSize',15); hold on;
    guiMonitor.detectedObjectsRngDopPlotHndB = plot(inf,inf,'g.', 'Marker', '.','MarkerSize',10);
    guiMonitor.trackedObjRngDop = plot(inf,inf,'c.', 'Marker', 'd','MarkerSize',12, 'LineWidth',2); hold on;
    guiMonitor.legend = legend('Moving Obj', 'Stationary Obj', 'Tracked Obj', 'AutoUpdate', 'off');
    guiMonitor.legend.Color = [1 1 1];
    title(guiMonitor.legend, "Legend");
    guiMonitor.legend.Position = [0.8945 0.215, 0.0904 0.0741];
    plotRectGrid(dim.max_dist_y, dim.max_vel);
    
    %% Y, Z plot
    guiMonitor.detectedObjectsYZFigHnd = subplot('Position',[0.618 0.3625 0.375 0.225]); hold on;
    hold off
    hold on
    set(gca,'Color',[0 0 0.5]);
    %axis equal                    
    axis([0 dim.max_dist_y -dim.max_dist_z/4 dim.max_dist_z]) 
    xlabel('Y (meters) ');
    ylabel('Z (meters) ');
    title('Y-Z Plot');
    set(gca,'Xcolor',[0.5 0.5 0.5]);
    set(gca,'Ycolor',[0.5 0.5 0.5]);
    guiMonitor.detectedObjectsPlotYZHndA = plot(inf,inf,'c.', 'Marker', '.','MarkerSize',15); hold on;
    guiMonitor.detectedObjectsPlotYZHndB = plot(inf,inf,'g.', 'Marker', '.','MarkerSize',10);
    guiMonitor.trackedObjPlotHndYZ = plot(inf,inf,'c.', 'Marker', 'd','MarkerSize',12, 'LineWidth',2 ); 
    plotRectGrid(dim.max_dist_y, dim.max_dist_z);

    %% GUI filtering options
    step = 0.15; offset = 0.05; halfStep = 0.2; height = 0.075; 
    thickness = 0.35; h_thickness = 0.5; width = step; chkbxwidth = step/5;
    halfStepNew = 0.13;
	stepNew = 0.1;
    offsetNew = 0.03;
    
    h_ui = uipanel('Parent',figHnd,'Title','Plot Options.','FontSize',12, 'Units', 'normalized', 'Position',[0.618 0.05 0.374 0.1], 'BackgroundColor', [0.8 0.8 0.8]);
    uicontrol('Parent',h_ui,'Units', 'normalized', 'Style','text','Position',[offset (height+h_thickness) width thickness],'String', 'Stat Obj', 'BackgroundColor', [0.8 0.8 0.8]);
    uicontrol('Parent',h_ui,'Units', 'normalized','Style','checkbox','Position',[(halfStepNew + offset) (height+h_thickness+0.03) chkbxwidth thickness],'Value',load_pointcloud,'Callback',@select_pointcloud,'BackgroundColor', [0.8 0.8 0.8]);
    uicontrol('Parent',h_ui,'Units', 'normalized', 'Style','text','Position',[(2*stepNew + offset) (height+h_thickness) width thickness],'String', 'Moving Obj', 'BackgroundColor', [0.8 0.8 0.8]);
    uicontrol('Parent',h_ui,'Units', 'normalized','Style','checkbox','Position',[(2*stepNew + halfStepNew + offset+0.03) (height+h_thickness+0.002) chkbxwidth thickness],'Value',load_trackers,'Callback',@select_ransac_filtered_pointcloud,'BackgroundColor', [0.8 0.8 0.8]);
    uicontrol('Parent',h_ui,'Units', 'normalized', 'Style','text','Position',[(4*stepNew + offset) (height+h_thickness) width thickness],'String', 'Trackers', 'BackgroundColor', [0.8 0.8 0.8]);
    uicontrol('Parent',h_ui,'Units', 'normalized','Style','checkbox','Position',[(4*stepNew + halfStepNew + offset+0.03) (height+h_thickness+0.002) chkbxwidth thickness],'Value',load_trackers,'Callback',@select_trackers,'BackgroundColor', [0.8 0.8 0.8]);

    guiMonitor.stats = 1;
    if (guiMonitor.stats == 1)
         h_ui = uipanel('Parent',figHnd,'Title','Stats','FontSize',12, 'Units', 'normalized', 'Position',[0.618 0.2 0.260 0.1], 'BackgroundColor', [0.8 0.8 0.8]);
         guiMonitor.FramestatsHnd = h_ui;
         
         FrameNumStr = 'FrameNum';
         ObjNumStr = 'ObjectNum';
         TrackerNumStr = 'TrackerNum';
         FramestatsString1 = sprintf('%s\n%s\n%s\n', FrameNumStr, ObjNumStr, TrackerNumStr);
         maxObjNumStr = 'maxObjectNum';
         maxTrackerNumStr = 'maxNumTracks';
         
         FramestatsString2 = sprintf('%s\n%s\n%s\n', maxObjNumStr, maxTrackerNumStr);
         guiMonitor.FramestatsString1 = uicontrol('Parent',h_ui,'Units', 'normalized', 'Style','text','Position',[0.1 0 0.5 1],'String', FramestatsString1, 'BackgroundColor', [0.8 0.8 0.8], 'HorizontalAlignment','left');
         guiMonitor.FramestatsString2 = uicontrol('Parent',h_ui,'Units', 'normalized', 'Style','text','Position',[0.5 0 0.5 1],'String', FramestatsString2, 'BackgroundColor', [0.8 0.8 0.8], 'HorizontalAlignment','left');
         
    end

return



function select_pointcloud(popup,event)
global load_pointcloud;
    load_pointcloud = (popup.Value); 
return

function select_trackers(popup,event)
global load_trackers;
    load_trackers = (popup.Value); 
return

function select_ransac_filtered_pointcloud(popup,event)
global load_ransac_filtered_pointclouds;
    load_ransac_filtered_pointclouds = (popup.Value); 
return


function myKeyPressFcn(hObject, event)
    global EXIT_KEY_PRESSED PAUSE_KEY_PRESSED RECORD_KEY_PRESSED;
    if lower(event.Key) == 'q'
        EXIT_KEY_PRESSED  = 1;
%     elseif lower(event.Key) == 'p'
%         PAUSE_KEY_PRESSED  = 1;
%     elseif lower(event.Key) == 'r'
%         RECORD_KEY_PRESSED = 1;
    end
return

function myCloseRequestFcn(hObject, event)
    global EXIT_KEY_PRESSED
    EXIT_KEY_PRESSED  = 1;  
return
