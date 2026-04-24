function [coverageMap, fogAlpha] = update_heatmap(pos, res, gridDim, coverageMap, fogAlpha)
    c = round((pos(1) + 400) / res); 
    r = round((pos(2) + 400) / res); 
    c = max(1, min(gridDim, c)); 
    r = max(1, min(gridDim, r));
    
    for dr = -1:1
        for dc = -1:1
            nr = max(1, min(gridDim, r + dr));
            nc = max(1, min(gridDim, c + dc));
            fogAlpha(nr, nc) = 0.0; 
            coverageMap(nr, nc) = 1; 
        end
    end
end