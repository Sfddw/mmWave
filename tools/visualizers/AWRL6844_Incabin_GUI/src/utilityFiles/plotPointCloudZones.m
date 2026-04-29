function hPlotCloud = plotPointCloudZones(ax, pointCloudZones, hPlotCloud)

colorbank = ["#0072BD", "#D95319", 	"#EDB120", "#7E2F8E", "#77AC30", "#4DBEEE", "#A2142F"];

numPts = zeros(size(pointCloudZones,2));
for i = 1:size(pointCloudZones,2)

    pointCloud = [pointCloudZones{:,i}];
    % pointCloud = [pointCloudZones{1:20,i}];

    if (size(pointCloud,2))
    
        % Plot points
        if isempty(hPlotCloud{i})
            hPlotCloud{i} = scatter3(ax, pointCloud(1,:), pointCloud(2,:), pointCloud(3,:),'filled','o','MarkerEdgeColor','k','MarkerFaceColor',colorbank(i));
        else
            if ~ishandle(hPlotCloud{i})
                hPlotCloud{i} = scatter3(ax, pointCloud(1,:), pointCloud(2,:), pointCloud(3,:),'filled','o','MarkerEdgeColor','k','MarkerFaceColor',colorbank(i));
            else
                set(hPlotCloud{i}, 'XData', pointCloud(1,:),'YData', pointCloud(2,:), 'ZData', pointCloud(3,:));
            end
        end

    numPts(i) = size(pointCloud,2);
        
    else
        % Clear points
        if ~isempty(hPlotCloud{i})
            if ishandle(hPlotCloud{i})
                set(hPlotCloud{i}, 'XData', [],'YData', [], 'ZData', []);
            end
        end
    end


end

end