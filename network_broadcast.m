function [droneCoverageMaps, globalCoverageMap] = network_broadcast(numDrones, droneStatus, dronePos, droneCoverageMaps, globalCoverageMap, homeBase, commRange, baseCommLines)
    for i = 1:numDrones
        % If drone is alive and within range of the Base Station
        if norm(dronePos(i,1:2) - homeBase(1:2)) < commRange && droneStatus(i) == 1
            % Sync data
            globalCoverageMap = globalCoverageMap | droneCoverageMaps(:,:,i);
            droneCoverageMaps(:,:,i) = globalCoverageMap;
            
            % ONLY draw if passed in actual graphic objects 
            if ~isempty(baseCommLines)
                set(baseCommLines(i), 'XData', [dronePos(i,1) homeBase(1)], ...
                                      'YData', [dronePos(i,2) homeBase(2)], ...
                                      'ZData', [-dronePos(i,3) -homeBase(3)], 'Visible', 'on');
            end
        end
    end
end