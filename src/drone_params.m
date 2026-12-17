function p = drone_params()
%DRONE_PARAMS Centralized physical and solver parameters.
% Lengths are in meters, power in watts.
%
% Author: GSC 2026 demo
% Generative AI: initial draft by MATLAB Copilot, corrected by the author against momentum theory.

    %% Environment
    p.g   = 9.81;    % gravity, m/s^2
    p.rho = 1.225;   % sea-level air density, kg/m^3

    %% Airframe / rotors
    p.nRotors  = 4;
    p.Arotor   = 0.06;              % single rotor disk area, m^2
    p.Atotal   = p.nRotors*p.Arotor;% total disk area, m^2
    p.Afront   = 0.12;              % frontal area, m^2
    p.massBase = 1.5;               % empty mass, kg
    p.payload  = 1.0;               % payload, kg
    p.mass     = p.massBase + p.payload;

    %% Power model coefficients (momentum theory + empirical profile term)
    p.eta     = 0.72;   % motor + ESC efficiency
    p.cd      = 0.90;   % fuselage drag coefficient (tunable)
    p.kProf   = 0.12;   % profile power ratio
    p.kProfV  = 0.15;   % profile power growth with v^2

    %% Motion constraints
    p.aMax    = 1.8;    % max horizontal acceleration, m/s^2
    p.vMin    = 1.0;    % min cruise speed, m/s
    p.vMax    = 18.0;   % max cruise speed, m/s

    %% Battery
    p.batteryWh = 20;   % battery capacity, Wh
    p.socMin    = 0.20; % SoC safety lower bound

    %% Mission scenario (pixel coordinates scaled: 1 px = 0.5 m)
    p.start       = [20 180]*0.5;
    p.goal        = [420 60]*0.5;
    p.noFlyCenter = [220 120]*0.5;
    p.noFlyR      = 46*0.5;

    %% Solver settings
    p.N     = 30;   % number of trajectory segments
    p.vBase = 16;   % baseline constant speed, m/s
end
