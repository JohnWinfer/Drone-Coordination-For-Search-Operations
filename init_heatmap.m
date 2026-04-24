function [zoneRGB, coverageMap, fogAlpha] = init_heatmap(mapData, res, gridDim)
    % Create base arrays
    zoneRGB = zeros(gridDim, gridDim, 3);
    coverageMap = zeros(gridDim, gridDim);
    fogAlpha = ones(gridDim, gridDim) * 0.75;
    
    [Xgrid, Ygrid] = meshgrid(linspace(-400, 400, gridDim), linspace(-400, 400, gridDim));
    
    lakeX = mapData.lakeStartX;
    r_off = mapData.riverParams(1);
    r_amp = mapData.riverParams(2);
    r_freq = mapData.riverParams(3);
    f_centers = mapData.forestCenters;
    peaks = mapData.peaks;
    
    for r = 1:gridDim
        for c = 1:gridDim
            % Calculate Zone Colors
            px = Xgrid(r,c); py = Ygrid(r,c);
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
            
            if inLake || isMountain
                zoneRGB(r,c,:) = [0.15 0.15 0.15]; 
            elseif isWaterEdge
                zoneRGB(r,c,:) = [0.0 0.8 1.0];    
            elseif isForestEdge
                zoneRGB(r,c,:) = [0.2 0.7 0.3];    
            else
                zoneRGB(r,c,:) = [0.8 0.8 0.3];    
            end
            
            % --- PRE-CLEAR EXCLUSION ZONES (Walls & Mountains) ---
            wx = c * res - 400; wy = r * res - 400;
            if wx < -365 || wx > 365 || wy < -365 || wy > 365
                coverageMap(r, c) = 1; 
                fogAlpha(r, c) = 0.0;
            end
            
            for p = 1:size(peaks, 1)
                if peaks(p,3) > 55 && norm([wx, wy] - peaks(p, 1:2)) < peaks(p,4) * 1.1 
                    coverageMap(r, c) = 1; 
                    fogAlpha(r, c) = 0.0;
                end
            end
        end
    end
end