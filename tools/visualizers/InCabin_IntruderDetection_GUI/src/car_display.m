% Display cartoon images of occupants in various zone positions
function car_display(figureTab, tracker, numRows, xscale, zone_pos, frameIdx)

    global car_bg;
    global person;
    global intruder;

    xstart = (1.0 - xscale) / 2;

    ha = axes('parent', figureTab, 'units', 'normalized', 'position', [xstart 0 xscale 1]);
%    subplot(1, 1, 1);

    frameFlag = bitand(frameIdx, 3);

    if (0)
        % This creates the 'background' axes
        ha = axes('units','normalized', 'position',[0 0 1 1]);
        % Move the background axes to the bottom
        uistack(ha,'bottom');
        % Load in a background image and display it using the correct colors
        hi = imagesc(car_bg);

        %colormap gray
        % Turn the handlevisibility off so that we don't inadvertently plot into the axes again
        % Also, make the axes invisible
        set(ha,'handlevisibility','off', 'visible','off');
        hold on;
    end

hold on;
    proximity = 0;
    interior = 0;
    if (frameFlag == 1)
        %Front row
        % For intruder detection, index through the interior and either
        % side of the vehicle
        for i = 1:3        
            subplot('Position', zone_pos(i,:));
            cla(subplot('Position', zone_pos(i,:)));
            set(gca,'visible', 'off', 'YTick',[],'XTick',[]);
            set(gca,'Color','none');

            xlabel('');
            ylabel('');

            if length(tracker) == 3 % checking default of 3 zones
                if (tracker(i).state)
                   if(i==1) % first one is interior cuboid? or interior in general?
                       %imshow(intruder, 'Border','tight', 'InitialMagnification', 'fit');
                        interior = 1;
                   else
                       imshow(person, 'Border', 'tight');
                       proximity = 1;
                    end
                end
            else % assuming only 4 zones
                % Check if rendering interior
                if (i == 1)
                    % For interior split (front = zone 1, rear = zone 4)
                    if ((tracker(1).state) || (tracker(4).state))
                        imshow(intruder, 'Border','tight', 'InitialMagnification', 'fit');
                    end
                % Otherwise, check sides of vehicle
                elseif (tracker(i).state)
                    imshow(person, 'Border', 'tight');   
                end
            end
        end 
        % outside of the loop
        if (proximity == 1 && interior == 1)
            subplot('Position', zone_pos(1,:));
            cla(subplot('Position', zone_pos(1,:)));
            set(gca,'visible', 'off', 'YTick',[],'XTick',[]);
            set(gca,'Color','none');
            imshow(intruder, 'Border','tight', 'InitialMagnification', 'fit');
        end

    elseif ((frameFlag == 2) && (numRows > 1))
        % second row if exist
        for i = 1:3        
            subplot('Position', zone_pos(i,:));
            cla(subplot('Position', zone_pos(i,:)));
            set(gca,'visible', 'off', 'YTick',[],'XTick',[]);
            set(gca,'Color','none');

            xlabel('');
            ylabel('');

            if (tracker(i).state)
               imshow(intruder, 'Border','tight', 'InitialMagnification', 'fit');
            end
        end 

    elseif ((frameFlag == 3) && (numRows > 2))
        % third row if exist
        for i = 6:8        
            subplot('Position', zone_pos(i,:));
            cla(subplot('Position', zone_pos(i,:)));
            set(gca,'visible', 'off', 'YTick',[],'XTick',[]);
            set(gca,'Color','none');

            xlabel('');
            ylabel('');

            if (tracker(i).state)
               imshow(person, 'Border','tight');
            end
        end         
    else
        subplot('Position', zone_pos(1,:)); 
    end
hold off;
return
    