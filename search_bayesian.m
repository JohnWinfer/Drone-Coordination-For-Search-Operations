function droneWPs = search_bayesian(numDrones, homeBase, mapData)
    disp('Initializing Bayesian Search Algorithm...');
    droneWPs = cell(1, numDrones);
    
    [gridX, gridY] = meshgrid(-360:20:360, -360:20:360);
    P = zeros(size(gridX));
    
    lakeX = mapData.lakeStartX;
    r_off = mapData.riverParams(1);
    r_amp = mapData.riverParams(2);
    r_freq = mapData.riverParams(3);
    f_centers = mapData.forestCenters;
    peaks = mapData.peaks;
    
    for idx = 1:numel(gridX)
        px = gridX(idx); py = gridY(idx);
        inLake = px > lakeX;
        rY = r_off + r_amp * sin(px / r_freq);
        distRiver = abs(py - rY);
        isWaterEdge = (distRiver < 60 && distRiver > 25) || (abs(px - lakeX) < 40);
        distForest = min(vecnorm(f_centers - [px, py], 2, 2));
        isForestEdge = distForest > 150 && distForest < 220;
        
        isMountain = false;
        for p = 1:size(peaks,1)
            if norm([px,py] - peaks(p,1:2)) < peaks(p,4), isMountain = true; break; end
        end
        
        if isMountain || inLake, P(idx) = 0.01; 
        elseif isWaterEdge,      P(idx) = 0.90; 
        elseif isForestEdge,     P(idx) = 0.60; 
        else,                    P(idx) = 0.30; 
        end
    end
    P = P .* (0.8 + 0.4*rand(size(P))); 
    
    P_temp = P;
    for i = 1:numDrones
        [~, maxIdx] = max(P_temp(:));
        [r_center, c_center] = ind2sub(size(P_temp), maxIdx);
        
        window = 6; 
        r_min = max(1, r_center - window); r_max = min(size(P,1), r_center + window);
        c_min = max(1, c_center - window); c_max = min(size(P,2), c_center + window);
        P_temp(r_min:r_max, c_min:c_max) = 0; 
        
        probThreshold = P(r_center, c_center) * 0.55; 
        validX = []; validY = [];
        for r = r_min:r_max
            for c = c_min:c_max
                if P(r,c) >= probThreshold
                    validX = [validX; gridX(r,c)];
                    validY = [validY; gridY(r,c)];
                end
            end
        end
        
        localWPs = [];
        currX = homeBase(1); currY = homeBase(2); 
        
        while ~isempty(validX)
            dists = sqrt((validX - currX).^2 + (validY - currY).^2);
            [~, bestIdx] = min(dists);
            nX = validX(bestIdx); nY = validY(bestIdx);
            localWPs = [localWPs; nX, nY, -60];
            currX = nX; currY = nY;
            validX(bestIdx) = []; validY(bestIdx) = []; 
        end
        
        if size(localWPs, 1) < 2
            hx = gridX(r_center, c_center); hy = gridY(r_center, c_center);
            localWPs = [hx, hy, -60; hx+5, hy, -60]; 
        end
        droneWPs{i} = [homeBase; localWPs];
    end
end