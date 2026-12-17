function [vopt, costOpt] = optimalSpeed(p)
%OPTIMALSPEED Numerically search the cruise speed minimizing energy per distance.
%
%   min_v  P(v)/v    s.t. vMin <= v <= vMax
%
%   Key insight: minimum-power speed is not the most energy-efficient speed.

    v = linspace(p.vMin, p.vMax, 600);
    cost = powerModel(v, p) ./ max(v, 0.3);
    [costOpt, i] = min(cost);
    vopt = v(i);
end
