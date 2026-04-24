function droneCoverageMaps = network_perfect_global(numDrones, droneCoverageMaps)
    % Merge all maps into one master map
    masterMap = any(droneCoverageMaps, 3);
    
    % Instantly copy it back to every drone
    for i = 1:numDrones
        droneCoverageMaps(:,:,i) = masterMap;
    end
end