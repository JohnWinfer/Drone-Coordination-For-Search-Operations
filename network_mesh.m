function droneCoverageMaps = network_mesh(numDrones, droneStatus, dronePos, droneCoverageMaps, commRange, commLines)
    adj = zeros(numDrones); 
    
    for i = 1:numDrones
        for j = i+1:numDrones
            if droneStatus(i) == 1 && droneStatus(j) == 1 && norm(dronePos(i,:) - dronePos(j,:)) < commRange
                adj(i,j) = 1; adj(j,i) = 1;
                
                % draw if we passed in actual graphic objects 
                if ~isempty(commLines)
                    set(commLines(i,j), 'XData', [dronePos(i,1) dronePos(j,1)], ...
                                        'YData', [dronePos(i,2) dronePos(j,2)], ...
                                        'ZData', [-dronePos(i,3) -dronePos(j,3)], ...
                                        'Color', [0 1 1], 'Visible', 'on');
                end
            end
        end
    end
    
    G = graph(adj); 
    bins = conncomp(G);
    
    for c = 1:max(bins)
        idx = find(bins == c);
        if length(idx) > 1
            merged = droneCoverageMaps(:,:,idx(1));
            for k = 2:length(idx)
                merged = merged | droneCoverageMaps(:,:,idx(k)); 
            end
            for k = 1:length(idx)
                droneCoverageMaps(:,:,idx(k)) = merged; 
            end
        end
    end
end