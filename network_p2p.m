function droneCoverageMaps = network_p2p(numDrones, droneStatus, dronePos, droneCoverageMaps, commRange, commLines)
    for i = 1:numDrones
        for j = i+1:numDrones
            % If both drones are alive and close to each other
            if droneStatus(i) == 1 && droneStatus(j) == 1 && norm(dronePos(i,:) - dronePos(j,:)) < commRange
                
                % Merge maps
                merged = droneCoverageMaps(:,:,i) | droneCoverageMaps(:,:,j);
                droneCoverageMaps(:,:,i) = merged;
                droneCoverageMaps(:,:,j) = merged;
                
                % draw if we passed in actual graphic objects 
                if ~isempty(commLines)
                    set(commLines(i,j), 'XData', [dronePos(i,1) dronePos(j,1)], ...
                                        'YData', [dronePos(i,2) dronePos(j,2)], ...
                                        'ZData', [-dronePos(i,3) -dronePos(j,3)], ...
                                        'Color', [0 1 0], 'Visible', 'on');
                end
            end
        end
    end
end