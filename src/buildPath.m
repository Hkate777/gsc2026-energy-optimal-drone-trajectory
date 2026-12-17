function path = buildPath(p, waypointsPx)
%BUILDPATH Smooth reference path around a no-fly zone (Catmull-Rom spline).
%
%   path = buildPath(p) uses default waypoints; custom Nx2 waypoints are accepted.
%   path.pts: Nx2 metric coordinates; path.cum: cumulative arc length; path.len: total length.

    if nargin < 2
        % pixel waypoints routing below the no-fly zone centered at (220,120), r=46
        waypointsPx = [20 180; 100 205; 190 210; 270 205; 360 60; 420 60];
    end

    ptsPx = catmullRom(waypointsPx, 28);
    pts   = ptsPx * 0.5;                % convert to meters

    cum  = [0; cumsum(sqrt(sum(diff(pts,1,1).^2, 2)))];
    path = struct('pts', pts, 'cum', cum, 'len', cum(end));

    % explicit check: all samples must lie outside the no-fly zone
    d = sqrt(sum((pts - p.noFlyCenter).^2, 2));
    assert(min(d) > p.noFlyR, 'Path enters the no-fly zone; adjust waypoints');
end

function out = catmullRom(P, nPer)
    out = [];
    for i = 1:size(P,1)-1
        p0 = P(max(i-1,1),:);  p1 = P(i,:);
        p2 = P(i+1,:);         p3 = P(min(i+2,size(P,1)),:);
        for j = 0:nPer-1
            t = j/nPer; t2 = t^2; t3 = t2*t;
            row = 0.5*((2*p1) + (-p0+p2)*t + ...
                 (2*p0-5*p1+4*p2-p3)*t2 + (-p0+3*p1-3*p2+p3)*t3);
            out = [out; row]; %#ok<AGROW>
        end
    end
    out = [out; P(end,:)];
end
