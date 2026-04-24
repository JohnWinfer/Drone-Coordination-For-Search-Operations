function [scene, mapData] = generate_terrain()
    scene = uavScenario("UpdateRate", 50, "ReferenceLocation", [0 0 0]);

    % --- 1. GROUND ---
    addMesh(scene, "Polygon", {[-400 -400; 400 -400; 400 400; -400 400], [0 1]}, [0.5 0.7 0.4]);

    % --- 2. RANDOMIZED LAKE ---
    lakeColor = [0.2 0.5 0.9]; shoreColor = [0.8 0.7 0.3]; 
    lakeStartX = 200 + 120 * rand; 

    addMesh(scene, "Polygon", {[lakeStartX -400; lakeStartX+20 -400; lakeStartX+20 400; lakeStartX 400], [0 1.2]}, shoreColor); 
    addMesh(scene, "Polygon", {[lakeStartX+20 -400; 400 -400; 400 400; lakeStartX+20 400], [0 1.2]}, lakeColor); 

    % --- 3. RANDOMIZED RIVER ---
    r_offset = -250 + 500 * rand; 
    r_amp = 30 + 80 * rand;       
    r_freq = 80 + 100 * rand;     
    
    riverX = linspace(-400, lakeStartX + 25, 70); 
    riverY = r_offset + r_amp * sin(riverX / r_freq); 

    bankWidth = 55; waterWidth = 35;
    bankX = [riverX, fliplr(riverX)]; bankY = [riverY + bankWidth/2, fliplr(riverY - bankWidth/2)];
    waterX = [riverX, fliplr(riverX)]; waterY = [riverY + waterWidth/2, fliplr(riverY - waterWidth/2)];
    
    addMesh(scene, "Polygon", {[bankX', bankY'], [0 1.25]}, shoreColor); 
    addMesh(scene, "Polygon", {[waterX', waterY'], [0 1.3]}, lakeColor);

    % --- 4. RANDOMIZED MOUNTAINS ---
    numPeaks = randi([1, 4]); 
    peaks = zeros(numPeaks, 4); 
    
    for p = 1:numPeaks
        validPlacement = false;
        attempts = 0;
        
        while ~validPlacement && attempts < 100
            px = -300 + 500 * rand; 
            py = -350 + 700 * rand; 
            ph = 70 + 80 * rand;    
            pr = 80 + 70 * rand;    
            
            inLake = (px + pr) > (lakeStartX - 20);
            rY_at_PX = r_offset + r_amp * sin(px / r_freq);
            inRiver = abs(py - rY_at_PX) < (pr + bankWidth/2 + 10); 
            
            if ~inLake && ~inRiver
                validPlacement = true; 
                peaks(p,:) = [px, py, ph, pr];
            end
            attempts = attempts + 1; 
        end
        
        numLayers = 25;       
        for k = 1:numLayers
            progress = (k-1) / numLayers;
            h_bot = (k-1) * (peaks(p,3)/numLayers);
            h_top = k * (peaks(p,3)/numLayers);
            
            if k < 8, col = [0.25 0.45 0.25]; elseif k < 18, col = [0.55 0.45 0.3]; else, col = [0.95 0.95 0.98]; end
            
            if (k * (peaks(p,3)/numLayers)) <= peaks(p,3)
                r = (peaks(p,4) * (1 - progress)^0.85) + (rand-0.5)*5; 
                th = linspace(0, 2*pi, 24)'; th(end)=[];
                x = peaks(p,1) + r .* cos(th); y = peaks(p,2) + r .* sin(th);
                addMesh(scene, "Polygon", {[x, y], [h_bot, h_top]}, col);
            end
        end
    end

    % --- 5. ROCKS & TREES ---
    rng('shuffle'); 
    
    for k = 1:120
        rx = -380 + 760*rand; ry = -380 + 760*rand;
        rY_at_RX = r_offset + r_amp * sin(rx / r_freq);
        inRiver = abs(ry - rY_at_RX) < 40; 
        inLake = (rx > lakeStartX);
        
        nearMountain = false;
        for p = 1:numPeaks
            d = norm([rx, ry] - peaks(p, 1:2));
            if d > (peaks(p,4)*0.6) && d < (peaks(p,4)*1.2) 
                nearMountain = true; break;
            end
        end
        if ~inRiver && ~inLake && nearMountain
            rockSize = 3 + rand*5; 
            rockBase = [rx-rockSize, ry-rockSize; rx+rockSize, ry-rockSize; rx+rockSize, ry+rockSize; rx-rockSize, ry+rockSize];
            addMesh(scene, "Polygon", {rockBase, [0 rockSize]}, [0.5 0.5 0.55]); 
        end
    end

    totalTrees = 4000; 
    numForests = randi([2, 5]); 
    forestCenters = -350 + 700 * rand(numForests, 2);
    
    for k = 1:totalTrees
        tx = -390 + 780*rand; ty = -390 + 780*rand;
        prob = 0.03; 
        for f = 1:numForests
            dF = norm([tx, ty] - forestCenters(f, :));
            if dF < 200, prob = max(prob, 1 - (dF/200)); end
        end
        if rand < prob
            rY_at_TX = r_offset + r_amp * sin(tx / r_freq);
            inRiver = abs(ty - rY_at_TX) < 40; 
            inLake = (tx > lakeStartX - 5); 
            onMountain = false;
            for p = 1:numPeaks
                if norm([tx, ty] - peaks(p, 1:2)) < (peaks(p,4) * 0.7), onMountain = true; break; end
            end
            if ~inRiver && ~inLake && ~onMountain
                treeW = 2 + 3*rand; treeH = 8 + 15*rand; treeCol = [0.05 0.3 0.05] + [0 0.15*rand 0]; 
                v = [tx-treeW ty-treeW 0; tx+treeW ty-treeW 0; tx+treeW ty+treeW 0; tx-treeW ty+treeW 0; tx ty treeH];
                f = [1 2 5; 2 3 5; 3 4 5; 4 1 5; 1 2 3; 1 3 4]; 
                addMesh(scene, "Custom", {v, f}, treeCol);
            end
        end
    end

    % --- 6. TARGET (BAYESIAN WEIGHTED SPAWN) ---
    [tx_grid, ty_grid] = meshgrid(-360:20:360, -360:20:360);
    prob_grid = zeros(size(tx_grid));

    for idx = 1:numel(tx_grid)
        px = tx_grid(idx); py = ty_grid(idx);

        inLake = px > lakeStartX;
        rY = r_offset + r_amp * sin(px / r_freq);
        distRiver = abs(py - rY);
        isWaterEdge = (distRiver < 60 && distRiver > 25) || (abs(px - lakeStartX) < 40);
        distForest = min(vecnorm(forestCenters - [px, py], 2, 2));
        isForestEdge = distForest > 150 && distForest < 220;

        isMountain = false;
        for p = 1:numPeaks
            if norm([px,py] - peaks(p,1:2)) < peaks(p,4), isMountain = true; break; end
        end

        % Assign probabilities
        if isMountain || inLake, prob_grid(idx) = 0.001; % Almost 0
        elseif isWaterEdge,      prob_grid(idx) = 0.90;
        elseif isForestEdge,     prob_grid(idx) = 0.60;
        else,                    prob_grid(idx) = 0.30;
        end
    end

    % Roulette Wheel Selection (Weighted Random)
    prob_flat = prob_grid(:);
    cdf = cumsum(prob_flat) / sum(prob_flat);
    spawn_idx = find(cdf >= rand(), 1);
    targetPos = [tx_grid(spawn_idx), ty_grid(spawn_idx)];

    % Draw the Target (Bright Red Box)
    addMesh(scene, "Polygon", {[targetPos(1)-5 targetPos(2)-5; targetPos(1)+5 targetPos(2)-5; targetPos(1)+5 targetPos(2)+5; targetPos(1)-5 targetPos(2)+5], [0 4]}, [1 0 0]); 

    % --- PACK DATA FOR SIMULATION ---
    mapData.peaks = peaks; 
    mapData.targetPos = targetPos;
    mapData.homeBase = [380, 0, -60]; 
    mapData.lakeStartX = lakeStartX;
    mapData.riverParams = [r_offset, r_amp, r_freq];
    mapData.forestCenters = forestCenters;
end