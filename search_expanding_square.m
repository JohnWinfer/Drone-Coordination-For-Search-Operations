function droneWPs = search_expanding_square(numDrones, homeBase)
    disp('Initializing Expanding Square Algorithm...');
    droneWPs = cell(1, numDrones);
    cX = [-200, 0, 200, -200, 0, 200, -100, 100];
    cY = [200, 200, 200, -200, -200, -200, 0, 0];
    
    for i = 1:numDrones
        numLegs = 16; legLength = 30; expansionFactor = 15; 
        waypoints = [homeBase; cX(i), cY(i), -60];
        
        dirs = [0 1; -1 0; 0 -1; 1 0]; dirIdx = 1; currPos = [cX(i), cY(i)];
        for w = 1:numLegs
            currPos = currPos + (dirs(dirIdx, :) * legLength);
            % Bounded inside safe zone
            waypoints = [waypoints; max(-360, min(360, currPos(1))), max(-360, min(360, currPos(2))), -60];
            dirIdx = dirIdx + 1; if dirIdx > 4, dirIdx = 1; end
            if mod(w, 2) == 0, legLength = legLength + expansionFactor; end
        end
        droneWPs{i} = waypoints;
    end
end