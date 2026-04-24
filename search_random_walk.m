function droneWPs = search_random_walk(numDrones, homeBase)
    disp('Initializing Random Walk Algorithm...');
    droneWPs = cell(1, numDrones);
    for i = 1:numDrones
        numWaypoints = 12; 
        waypoints = homeBase; 
        for w = 1:numWaypoints
            % Bounded strictly inside safe zone to prevent wall stalemates
            waypoints = [waypoints; -360 + 720*rand, -360 + 720*rand, -60];
        end
        droneWPs{i} = waypoints;
    end
end