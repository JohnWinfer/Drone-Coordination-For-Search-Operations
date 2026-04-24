clear; clc; close all;

%% 1. USER MENUS & BATCH SETUP
sweepChoice = menu('Simulation Mode:', ...
              '1. Single Configuration 1 Algorithm & 1 Network)', ...
              '2. Full Sweep (Test all Algorithms across all Networks)');

if sweepChoice == 0, disp('Simulation cancelled.'); return; end

if sweepChoice == 1
    searchChoice = menu('Select Swarm Search Algorithm:', ...
                  '1. Brownain', ...
                  '2. Expanding Square', ...
                  '3. Bayesian Probability');
    if searchChoice == 0, disp('Simulation cancelled.'); return; end

    netChoice = menu('Select Swarm Network Model:', ...
                  '1. Perfect Global', ...
                  '2. Broadcast', ...
                  '3. Peer-to-Peer', ...
                  '4. Mesh Network');
    if netChoice == 0, disp('Simulation cancelled.'); return; end
else
    searchChoice = 1:3; 
    netChoice = 1:4;    
end

speedChoice = menu('Select Simulation Speed:', ...
              '1. Real-Time', ...
              '2. Headless');

if speedChoice == 0, disp('Simulation cancelled.'); return; end

numRunsStr = inputdlg('Enter number of runs PER combination:', 'Batch Setup', [1 50], {'5'});
if isempty(numRunsStr), disp('Simulation cancelled.'); return; end
numRuns = str2double(numRunsStr{1});

% --- BUILD THE JOB QUEUE ---
% Create a massive list of every single simulation we need to run
jobList = [];
for s = searchChoice
    for n = netChoice
        for r = 1:numRuns
            jobList = [jobList; s, n, r]; % Format: [Algorithm, Network, RunNumber]
        end
    end
end
totalJobs = size(jobList, 1);

% Blank arrays to store our data at the very end
record_search   = strings(totalJobs, 1);
record_net      = strings(totalJobs, 1);
record_run      = zeros(totalJobs, 1);
record_status   = strings(totalJobs, 1);
record_times    = zeros(totalJobs, 1);
record_coverage = zeros(totalJobs, 1); 

% --- GLOBAL SIMULATION SETTINGS ---
numDrones = 8;         % Size of the swarm
droneSpeed = 25;       % Max flight speed (m/s)
commRange = 180;       % Radio range for networking (meters)
maxSimTime = 1800;     % HARD LIMIT: 30 Minutes max per run to prevent freezing

searchNamesStr = {'RandomWalk', 'ExpandingSquare', 'Bayesian'};
netNamesStr = {'Global', 'Broadcast', 'P2P', 'Mesh'};

disp(['=== BATCH QUEUE CREATED: ', num2str(totalJobs), ' TOTAL SIMULATIONS ===']);

%% 2. MASTER BATCH LOOP
if speedChoice == 2
    % =====================================================================
    % HEADLESS MODE
    % =====================================================================
    disp('Initializing Multi-Core Parallel Pool...');
    
    % Reset the progress tracker 
    clear print_parallel_progress; 
    dq = parallel.pool.DataQueue;
    afterEach(dq, @(~) print_parallel_progress(totalJobs));
    disp('Simulating in parallel...');
    
    parfor jobIdx = 1:totalJobs
        % Read the current job from the queue
        currentSearch = jobList(jobIdx, 1);
        currentNet    = jobList(jobIdx, 2);
        currentRun    = jobList(jobIdx, 3);
        
        % 1. Generate the random environment (Mountains, Rivers, Base)
        [~, mapData] = generate_terrain();
        peaks = mapData.peaks; targetPos = mapData.targetPos; homeBase = mapData.homeBase;
    
        % 2. Initialize the chosen search algorithm
        switch currentSearch
            case 1, droneWPs = search_random_walk(numDrones, homeBase);
            case 2, droneWPs = search_expanding_square(numDrones, homeBase);
            case 3, droneWPs = search_bayesian(numDrones, homeBase, mapData);
        end
    
        % 3. Setup the discrete grid for map coverage tracking
        mapSize = 800; res = 8; gridDim = mapSize/res;
        [~, initialCoverageMap, ~] = init_heatmap(mapData, res, gridDim);
        droneCoverageMaps = repmat(initialCoverageMap, 1, 1, numDrones);
        globalCoverageMap = initialCoverageMap; 
    
        % 4. Setup physics variables
        dt = 0.1; currentTime = 0;
        droneStatus = ones(1, numDrones); % 1 = Alive, 0 = Crashed
        dronePos = repmat(homeBase, numDrones, 1); 
        currentWPIdx = ones(1, numDrones); 
        stuckFrames = zeros(1, numDrones); 
        runOutcome = "Incomplete";
        
        % --- THE PHYSICS ENGINE LOOP ---
        while currentTime <= maxSimTime 
            currentTime = currentTime + dt; % Move time forward
            
            % Failsafe Checks
            if all(droneStatus == 0)
                runOutcome = "Failed (All Crashed)"; break;
            end
            if sum(droneCoverageMaps(:) == 0) == 0
                runOutcome = "Failed (Target Not Found)"; break;
            end
            if currentTime >= maxSimTime
                runOutcome = "Failed (Timeout)"; break;
            end
            
            % Execute the Communication Network (Syncing memory arrays)
            % Passing [] tells the network not to draw any graphical laser lines
            switch currentNet
                case 1, droneCoverageMaps = network_perfect_global(numDrones, droneCoverageMaps);
                case 2, [droneCoverageMaps, globalCoverageMap] = network_broadcast(numDrones, droneStatus, dronePos, droneCoverageMaps, globalCoverageMap, homeBase, commRange, []);
                case 3, droneCoverageMaps = network_p2p(numDrones, droneStatus, dronePos, droneCoverageMaps, commRange, []);
                case 4, droneCoverageMaps = network_mesh(numDrones, droneStatus, dronePos, droneCoverageMaps, commRange, []);
            end
            
            % Move each drone
            for i = 1:numDrones
                if droneStatus(i) == 0, continue; end % Skip dead drones
                
                pos = dronePos(i,:); 
                myMap = droneCoverageMaps(:,:,i); 
                
                % If drone has finished its task, find the nearest unsearched pixel (Terminal Cleanup Phase)
                if currentWPIdx(i) > size(droneWPs{i}, 1)
                    [unsearchedR, unsearchedC] = find(myMap == 0);
                    if ~isempty(unsearchedR)
                        dists = sqrt((unsearchedC*res-400 - pos(1)).^2 + (unsearchedR*res-400 - pos(2)).^2);
                        [~, bestIdx] = min(dists); 
                        tR = unsearchedR(bestIdx); tC = unsearchedC(bestIdx);
                        droneWPs{i} = [droneWPs{i}; unsearchedC(bestIdx)*res-400, unsearchedR(bestIdx)*res-400, -60];
                        
                        % Mark area around the target as searched to prevent infinite loops
                        r_min = max(1, tR-1); r_max = min(gridDim, tR+1); c_min = max(1, tC-1); c_max = min(gridDim, tC+1);
                        droneCoverageMaps(r_min:r_max, c_min:c_max, i) = 1; 
                    else
                        droneWPs{i} = [droneWPs{i}; pos]; % Hover in place if map is done
                    end
                end
                
                target = droneWPs{i}(currentWPIdx(i), :);
                dir = target - pos; 
                distToTarget = norm(dir(1:2));
                
                % ARTIFICIAL POTENTIAL FIELD KINEMATICS
                if distToTarget < 5
                    % Arrived at target, move to the next one
                    currentWPIdx(i) = currentWPIdx(i) + 1; stuckFrames(i) = 0; newPos = pos; 
                else
                    % 1. Attractive Force (Pull toward the target)
                    v_attractive = (dir / distToTarget) * droneSpeed; 
                    v_repulsive = [0 0 0];
                    
                    % 2. Repulsive Force: Map Boundaries 
                    wb = 20; repW = 500; 
                    if pos(1) > 380 - wb, v_repulsive(1) = v_repulsive(1) - repW / max(1, 380 - pos(1)); end
                    if pos(1) < -380 + wb, v_repulsive(1) = v_repulsive(1) + repW / max(1, pos(1) - (-380)); end
                    if pos(2) > 380 - wb, v_repulsive(2) = v_repulsive(2) - repW / max(1, 380 - pos(2)); end
                    if pos(2) < -380 + wb, v_repulsive(2) = v_repulsive(2) + repW / max(1, pos(2) - (-380)); end
                    
                    % 3. Repulsive Force: Mountains 
                    for p = 1:size(peaks, 1)
                        if peaks(p,3) > 55 
                            vecToPeak = pos(1:2) - peaks(p, 1:2); dPeak = norm(vecToPeak); dangerRadius = peaks(p,4) * 0.95; 
                            if dPeak < dangerRadius + 40 
                                repMag = min(droneSpeed * 2.5, 2000 / max(1, (dPeak - dangerRadius)^2));
                                v_repulsive(1:2) = v_repulsive(1:2) + (vecToPeak / dPeak) * repMag;
                            end
                        end
                    end
                    
                    % Calculate final speed vector
                    v_total = v_attractive + v_repulsive; v_total(3) = 0; speedScale = norm(v_total(1:2));
                    
                    % Local Minima Failsafe: If drone gets trapped, give up on this waypoint
                    if speedScale < 6, stuckFrames(i) = stuckFrames(i) + 1; else, stuckFrames(i) = 0; end
                    
                    if stuckFrames(i) > 15 
                        currentWPIdx(i) = currentWPIdx(i) + 1; stuckFrames(i) = 0;
                        % Blacklist the unreachable coordinate so it isn't targeted again
                        cTarg = max(1, min(gridDim, round((target(1) + 400) / res))); rTarg = max(1, min(gridDim, round((target(2) + 400) / res)));
                        droneCoverageMaps(max(1, rTarg-2):min(gridDim, rTarg+2), max(1, cTarg-2):min(gridDim, cTarg+2), i) = 1; 
                        continue; 
                    end
                    
                    % Limit max speed and update physical position
                    if speedScale > droneSpeed, v_total = (v_total / speedScale) * droneSpeed; end
                    newPos = pos + v_total * dt;
                    newPos(1) = max(-380, min(380, newPos(1))); newPos(2) = max(-380, min(380, newPos(2)));
                end
    
                % Crash Detection: Check if drone hit the terrain
                terrainHeight = 0;
                for p = 1:size(peaks, 1)
                    distToPeak = norm(newPos(1:2) - peaks(p, 1:2));
                    terrainHeight = max(terrainHeight, peaks(p,3) * max(0, 1 - (distToPeak / peaks(p,4))^0.85));
                end
                if -newPos(3) < terrainHeight
                    droneStatus(i) = 0; continue; % Drone crashed!
                end
                
                % Update Drone Memory Map (Fog of War)
                dronePos(i,:) = newPos;
                c = max(1, min(gridDim, round((newPos(1) + 400) / res))); 
                r = max(1, min(gridDim, round((newPos(2) + 400) / res))); 
                for dr = -1:1
                    for dc = -1:1
                        droneCoverageMaps(max(1, min(gridDim, r + dr)), max(1, min(gridDim, c + dc)), i) = 1; 
                    end
                end
                
                % Success Check:
                if norm(newPos(1:2) - targetPos) < 20 
                    runOutcome = "Success";
                end
            end
            
            % End simulation early if target is found or all crashed
            if runOutcome ~= "Incomplete"
                break;
            end
        end
        
        % --- CALCULATE FINAL METRICS ---
        % Merge all 8 drone memory maps to see the area searched
        finalSwarmMap = any(droneCoverageMaps, 3);
        finalCoveragePercent = (sum(finalSwarmMap(:) == 1) / numel(finalSwarmMap)) * 100;
        
        % Save stats to the Job List array
        record_search(jobIdx)   = searchNamesStr{currentSearch};
        record_net(jobIdx)      = netNamesStr{currentNet};
        record_run(jobIdx)      = currentRun;
        record_status(jobIdx)   = runOutcome;
        record_times(jobIdx)    = currentTime;
        record_coverage(jobIdx) = finalCoveragePercent;
        
        send(dq, 1); % Update the progress bar
    end

else
    % =====================================================================
    % REAL-TIME MODE
    % =====================================================================
    
    f = figure('Units', 'normalized', 'Position', [0.1 0.1 0.8 0.6], 'Name', 'Batch Swarm Simulation');

    for jobIdx = 1:totalJobs
        clf(f); % Clear previous screen
        
        currentSearch = jobList(jobIdx, 1);
        currentNet    = jobList(jobIdx, 2);
        currentRun    = jobList(jobIdx, 3);
        
        disp(['=== JOB ', num2str(jobIdx), '/', num2str(totalJobs), ' | ', searchNamesStr{currentSearch}, ' + ', netNamesStr{currentNet}, ' (Run ', num2str(currentRun), ') ===']);
    
        [scene, mapData] = generate_terrain();
        peaks = mapData.peaks; targetPos = mapData.targetPos; homeBase = mapData.homeBase;
    
        switch currentSearch
            case 1, droneWPs = search_random_walk(numDrones, homeBase);
            case 2, droneWPs = search_expanding_square(numDrones, homeBase);
            case 3, droneWPs = search_bayesian(numDrones, homeBase, mapData);
        end
    
        mapSize = 800; res = 8; gridDim = mapSize/res;
        [zoneRGB, initialCoverageMap, fogAlpha] = init_heatmap(mapData, res, gridDim);
        droneCoverageMaps = repmat(initialCoverageMap, 1, 1, numDrones);
        globalCoverageMap = initialCoverageMap; 
    
        % Setup 3D Graphics
        ax1 = subplot(1,2,1, 'Parent', f); 
        show3D(scene); hold(ax1, 'on'); set(ax1, 'Clipping', 'off'); view(ax1, [-35, 25]); axis(ax1, [-400 400 -400 400 0 150]); 
        title(ax1, [searchNamesStr{currentSearch}, ' | ', netNamesStr{currentNet}, ' | Run ', num2str(currentRun)]);
        
        droneGraphics = gobjects(1, numDrones);
        for i = 1:numDrones, droneGraphics(i) = plot3(ax1, 0, 0, 0, 'rh', 'MarkerSize', 6, 'MarkerFaceColor', 'r'); end
        
        % Setup Communication Laser lines
        commLines = gobjects(numDrones, numDrones); 
        for i = 1:numDrones
            for j = i+1:numDrones, commLines(i,j) = plot3(ax1, [0 0], [0 0], [0 0], 'g-', 'LineWidth', 1.5, 'Visible', 'off'); end
        end
        baseCommLines = gobjects(1, numDrones);
        for i = 1:numDrones, baseCommLines(i) = plot3(ax1, [0 0], [0 0], [0 0], 'm--', 'LineWidth', 1.5, 'Visible', 'off'); end
        detectLine = plot3(ax1, [0 0], [0 0], [0 0], 'c-', 'LineWidth', 3, 'Visible', 'off');
        plot3(ax1, homeBase(1), homeBase(2), -homeBase(3), 'bp', 'MarkerSize', 12, 'MarkerFaceColor', 'b'); 
    
        % Setup 2D Heatmap / Fog of War graphic
        ax2 = subplot(1,2,2, 'Parent', f);
        imagesc(ax2, [-400 400], [-400 400], zoneRGB); set(ax2, 'YDir', 'normal'); hold(ax2, 'on'); 
        hFog = imagesc(ax2, [-400 400], [-400 400], zeros(gridDim, gridDim, 3)); set(hFog, 'AlphaData', fogAlpha);
        plot(ax2, targetPos(1), targetPos(2), 'rp', 'MarkerSize', 14, 'MarkerFaceColor', 'r');
        routeLines = gobjects(1, numDrones); routeColors = lines(numDrones); 
        for i = 1:numDrones, routeLines(i) = animatedline(ax2, 'Color', routeColors(i,:), 'LineWidth', 1.5); end
        xlabel(ax2, 'East'); ylabel(ax2, 'North'); axis(ax2, 'square');
    
        setup(scene);
        counter = 0; dt = 1 / scene.UpdateRate; 
        droneStatus = ones(1, numDrones); dronePos = repmat(homeBase, numDrones, 1); 
        currentWPIdx = ones(1, numDrones); stuckFrames = zeros(1, numDrones); 
        runOutcome = "Incomplete";
    
        while scene.CurrentTime <= maxSimTime 
            advance(scene);
            counter = counter + 1;
            
            if all(droneStatus == 0)
                title(ax1, 'MISSION FAILED: SWARM DESTROYED'); runOutcome = "Failed (All Crashed)"; break;
            end
            if sum(droneCoverageMaps(:) == 0) == 0
                title(ax1, 'MAP FULLY SEARCHED: NO TARGET'); runOutcome = "Failed (Target Not Found)"; break;
            end
            if scene.CurrentTime >= maxSimTime
                title(ax1, 'MISSION FAILED: TIMEOUT'); runOutcome = "Failed (Timeout)"; break;
            end
            
            % Reset communication laser graphics every frame
            for i=1:numDrones, set(baseCommLines(i), 'Visible', 'off'); end
            for i=1:numDrones, for j=1:numDrones, if isgraphics(commLines(i,j)), set(commLines(i,j), 'Visible', 'off'); end; end; end
            
            switch currentNet
                case 1, droneCoverageMaps = network_perfect_global(numDrones, droneCoverageMaps);
                case 2, [droneCoverageMaps, globalCoverageMap] = network_broadcast(numDrones, droneStatus, dronePos, droneCoverageMaps, globalCoverageMap, homeBase, commRange, baseCommLines);
                case 3, droneCoverageMaps = network_p2p(numDrones, droneStatus, dronePos, droneCoverageMaps, commRange, commLines);
                case 4, droneCoverageMaps = network_mesh(numDrones, droneStatus, dronePos, droneCoverageMaps, commRange, commLines);
            end
            
            for i = 1:numDrones
                if droneStatus(i) == 0, continue; end
                pos = dronePos(i,:); myMap = droneCoverageMaps(:,:,i); 
                
                if currentWPIdx(i) > size(droneWPs{i}, 1)
                    [unsearchedR, unsearchedC] = find(myMap == 0);
                    if ~isempty(unsearchedR)
                        dists = sqrt((unsearchedC*res-400 - pos(1)).^2 + (unsearchedR*res-400 - pos(2)).^2);
                        [~, bestIdx] = min(dists); tR = unsearchedR(bestIdx); tC = unsearchedC(bestIdx);
                        droneWPs{i} = [droneWPs{i}; unsearchedC(bestIdx)*res-400, unsearchedR(bestIdx)*res-400, -60];
                        r_min = max(1, tR-1); r_max = min(gridDim, tR+1); c_min = max(1, tC-1); c_max = min(gridDim, tC+1);
                        droneCoverageMaps(r_min:r_max, c_min:c_max, i) = 1; 
                    else
                        droneWPs{i} = [droneWPs{i}; pos]; 
                    end
                end
                
                target = droneWPs{i}(currentWPIdx(i), :);
                dir = target - pos; distToTarget = norm(dir(1:2));
                
                if distToTarget < 5
                    currentWPIdx(i) = currentWPIdx(i) + 1; stuckFrames(i) = 0; newPos = pos; 
                else
                    v_attractive = (dir / distToTarget) * droneSpeed; v_repulsive = [0 0 0];
                    wb = 20; repW = 500; 
                    if pos(1) > 380 - wb, v_repulsive(1) = v_repulsive(1) - repW / max(1, 380 - pos(1)); end
                    if pos(1) < -380 + wb, v_repulsive(1) = v_repulsive(1) + repW / max(1, pos(1) - (-380)); end
                    if pos(2) > 380 - wb, v_repulsive(2) = v_repulsive(2) - repW / max(1, 380 - pos(2)); end
                    if pos(2) < -380 + wb, v_repulsive(2) = v_repulsive(2) + repW / max(1, pos(2) - (-380)); end
                    
                    for p = 1:size(peaks, 1)
                        if peaks(p,3) > 55 
                            vecToPeak = pos(1:2) - peaks(p, 1:2); dPeak = norm(vecToPeak); dangerRadius = peaks(p,4) * 0.95; 
                            if dPeak < dangerRadius + 40 
                                repMag = min(droneSpeed * 2.5, 2000 / max(1, (dPeak - dangerRadius)^2));
                                v_repulsive(1:2) = v_repulsive(1:2) + (vecToPeak / dPeak) * repMag;
                            end
                        end
                    end
                    
                    v_total = v_attractive + v_repulsive; v_total(3) = 0; speedScale = norm(v_total(1:2));
                    if speedScale < 6, stuckFrames(i) = stuckFrames(i) + 1; else, stuckFrames(i) = 0; end
                    
                    if stuckFrames(i) > 15 
                        currentWPIdx(i) = currentWPIdx(i) + 1; stuckFrames(i) = 0;
                        cTarg = max(1, min(gridDim, round((target(1) + 400) / res))); rTarg = max(1, min(gridDim, round((target(2) + 400) / res)));
                        droneCoverageMaps(max(1, rTarg-2):min(gridDim, rTarg+2), max(1, cTarg-2):min(gridDim, cTarg+2), i) = 1; 
                        continue; 
                    end
                    
                    if speedScale > droneSpeed, v_total = (v_total / speedScale) * droneSpeed; end
                    newPos = pos + v_total * dt;
                    newPos(1) = max(-380, min(380, newPos(1))); newPos(2) = max(-380, min(380, newPos(2)));
                end
    
                terrainHeight = 0;
                for p = 1:size(peaks, 1)
                    distToPeak = norm(newPos(1:2) - peaks(p, 1:2));
                    terrainHeight = max(terrainHeight, peaks(p,3) * max(0, 1 - (distToPeak / peaks(p,4))^0.85));
                end
                if -newPos(3) < terrainHeight
                    droneStatus(i) = 0; set(droneGraphics(i), 'MarkerFaceColor', 'k', 'Marker', 'x'); continue; 
                end
                
                dronePos(i,:) = newPos;
                
                % Update graphical drone position and path line
                set(droneGraphics(i), 'XData', newPos(1), 'YData', newPos(2), 'ZData', -newPos(3));
                addpoints(routeLines(i), newPos(1), newPos(2));
                
                [droneCoverageMaps(:,:,i), fogAlpha] = update_heatmap(newPos, res, gridDim, droneCoverageMaps(:,:,i), fogAlpha);
                
                if norm(newPos(1:2) - targetPos) < 20 
                    set(detectLine, 'XData', [newPos(1) targetPos(1)], 'YData', [newPos(2) targetPos(2)], 'ZData', [-newPos(3) 0], 'Visible', 'on');
                    title(ax1, ['TARGET LOCATED by Drone ' num2str(i) '!']);
                    runOutcome = "Success";
                end
            end
            
            % Update 2D Fog of War Graphics
            if runOutcome == "Incomplete"
                set(hFog, 'AlphaData', fogAlpha);
                title(ax2, {['Network: ' netNamesStr{currentNet}], ['Time: ' num2str(scene.CurrentTime, '%.1f') 's']});
                drawnow limitrate; 
            else
                set(hFog, 'AlphaData', fogAlpha);
                title(ax2, {['Network: ' netNamesStr{currentNet}], ['Time: ' num2str(scene.CurrentTime, '%.1f') 's']});
                drawnow; pause(1.5); break; 
            end
        end
        
        % Merge arrays to calculate coverage %
        finalSwarmMap = any(droneCoverageMaps, 3);
        finalCoveragePercent = (sum(finalSwarmMap(:) == 1) / numel(finalSwarmMap)) * 100;
        
        record_search(jobIdx)   = searchNamesStr{currentSearch};
        record_net(jobIdx)      = netNamesStr{currentNet};
        record_run(jobIdx)      = currentRun;
        record_status(jobIdx)   = runOutcome;
        record_times(jobIdx)    = scene.CurrentTime;
        record_coverage(jobIdx) = finalCoveragePercent;
        
        disp(['> Job ', num2str(jobIdx), '/', num2str(totalJobs), ' finished. Outcome: ', char(runOutcome), ' | Time: ', num2str(scene.CurrentTime), 's | Coverage: ', num2str(finalCoveragePercent, '%.1f'), '%']);
    end
end

%% 3. EXPORT DATA TO CSV
% Once all simulations finish, compile everything into a neat table
disp(' ');
disp('========================================');
disp('      BATCH SIMULATION COMPLETE         ');
disp('========================================');

resultsTable = table((1:totalJobs)', record_search, record_net, record_run, record_status, record_times, record_coverage, ...
    'VariableNames', {'Job_ID', 'Algorithm', 'Network', 'Run_Number', 'Outcome', 'Time_Seconds', 'Coverage_Percent'});
disp(resultsTable);

% Calculate some quick overall averages
successes = sum(record_status == "Success");
successRate = (successes / totalJobs) * 100;
avgTime = mean(record_times(record_status == "Success")); 
avgCov  = mean(record_coverage); 

disp(['Overall Success Rate: ', num2str(successRate), '%']);
disp(['Overall Average Coverage: ', num2str(avgCov, '%.1f'), '%']);
if successes > 0
    disp(['Overall Average Time (Successful runs): ', num2str(avgTime, '%.1f'), 's']);
end

% Save file 
if sweepChoice == 2
    fileName = 'Simulation_Results_FULL_SWEEP.csv';
else
    fileName = sprintf('Simulation_Results_%s_%s.csv', searchNamesStr{searchChoice}, netNamesStr{netChoice});
end
writetable(resultsTable, fileName);
disp(['-> Saved full data to: ', fileName]);

%% --- HELPER FUNCTIONS ---
function print_parallel_progress(totalRuns)
    % A thread-safe counter to print progress during Multi-Core batch runs
    persistent runCount;
    if isempty(runCount), runCount = 0; end
    runCount = runCount + 1;
    fprintf('> Progress: %d / %d parallel runs completed.\n', runCount, totalRuns);
    if runCount == totalRuns, runCount = []; end
end