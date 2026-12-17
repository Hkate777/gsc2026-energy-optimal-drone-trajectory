%% OPTIMIZETRAJECTORY Main script: energy-optimal trajectory planning
% GSC 2026 project #237 - Energy-Optimal Trajectory Planning for Multirotor Drones
%
% Usage: add src/ to the MATLAB path and run this script
% Requires: Optimization Toolbox (fmincon)
%
% Decision variables: cruise speed per segment, v(1..N)
% Objective: min sum( P(v_i) * ds / v_i )
% Constraints: speed bounds, acceleration, takeoff/landing speed, SoC lower bound
%
% Note: provide analytic gradients; numerical gradients are fragile here.

    clear; clc; close all;
    addpath(fileparts(mfilename('fullpath')));
    p = drone_params();

    %% 1. Reference path
    path = buildPath(p);
    ds   = path.len / p.N;

    %% 2. Initial guess: economic cruise speed
    [vEco, ~] = optimalSpeed(p);
    v0 = repmat(min(vEco, p.vMax*0.6), p.N, 1);
    v0(1) = p.vMin; v0(end) = p.vMin;

    %% 3. Optimization
    lb = p.vMin*ones(p.N,1);
    ub = p.vMax*ones(p.N,1);

    opts = optimoptions('fmincon', ...
        'Display','iter', 'MaxIterations',400, ...
        'Algorithm','sqp', 'ConstraintTolerance',1e-6);

    [vOpt, Jopt, exitflag, output] = fmincon( ...
        @(v) energyObjective(v, ds, p), v0, [], [], [], [], lb, ub, ...
        @(v) trajectoryConstraints(v, ds, p), opts);

    fprintf('\n=== Optimization results ===\n');
    fprintf('Exit flag      : %d (%s)\n', exitflag, output.message);
    fprintf('Iterations     : %d\n', output.iterations);
    fprintf('Optimal energy : %.2f Wh\n', Jopt/3600);
    fprintf('Mean speed     : %.2f m/s\n', mean(vOpt));
    fprintf('Path length    : %.1f m\n', path.len);
    fprintf('Flight time    : %.1f s\n', sum(ds./vOpt));

    %% 4. Baseline: constant-speed straight line
    vBase   = p.vBase;
    Lbase   = norm(p.goal - p.start);
    Jbase   = powerModel(vBase, p) * Lbase / vBase;
    fprintf('Baseline energy: %.2f Wh\n', Jbase/3600);
    fprintf('Energy saving  : %.1f %%\n', 100*(Jbase-Jopt)/Jbase);

    %% 5. Save results for plotting and reproducibility
    results = struct('vOpt',vOpt, 'Jopt',Jopt, 'vBase',vBase, ...
                     'Jbase',Jbase, 'path',path, 'ds',ds, 'exitflag',exitflag);
    save(fullfile(fileparts(mfilename('fullpath')),'..','results','optimization_result.mat'),'results');

    %% 6. Validation and plots
    validateResults();

%% ---------- Local functions ----------
function J = energyObjective(v, ds, p)
    % Total energy (J) = sum( P(v_i) * dt_i ), dt_i = ds/v_i
    J = sum(powerModel(v, p) .* (ds ./ v));
end

function [c, ceq] = trajectoryConstraints(v, ds, p)
    % Acceleration constraint: |v_{i+1}^2 - v_i^2| / (2*ds) <= aMax
    dv2 = abs(v(2:end).^2 - v(1:end-1).^2) / (2*ds);
    c1  = dv2 - p.aMax;

    % SoC constraint: cumulative energy <= available energy
    E   = sum(powerModel(v, p) .* (ds ./ v));
    cap = p.batteryWh * 3600 * (1 - p.socMin);
    c2  = E - cap;

    c   = [c1; c2];
    ceq = [];
end
