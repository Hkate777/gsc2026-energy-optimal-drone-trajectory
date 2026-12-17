function P = powerModel(v, p)
%POWERMODEL Quadrotor level-flight power model (momentum theory).
%
%   P = powerModel(v, p) returns battery-side power (W) at speed v (m/s).
%   v may be a scalar or vector.
%
%   Model components:
%     P_ind  = T * v_i                 induced power
%     P_prof = k * m*g*v_h*(1+a*v^2)   profile power
%     P_par  = 0.5*rho*Cd*A*v^3        parasite power
%     P_bat  = (P_ind+P_prof+P_par)/eta
%
%   The model is U-shaped in speed, so an energy-per-distance minimum exists.
%
% Validation: at hover (v=0), P should be (m*g)^1.5/sqrt(2*rho*A)/eta,
%           verified by an assertion in validateResults.m.

    vh = sqrt(p.mass*p.g/(2*p.rho*p.Atotal));   % hover induced velocity

    D = 0.5*p.rho*p.cd*p.Afront*v.^2;           % aerodynamic drag
    T = sqrt((p.mass*p.g).^2 + D.^2);           % required total thrust

    % forward-flight induced velocity (momentum theory, vh at hover)
    vi = vh^2 ./ sqrt(v.^2/2 + sqrt((v.^2/2).^2 + vh^4) + 1e-9);

    Pind  = T .* vi;
    Pprof = p.kProf*p.mass*p.g*vh*(1 + p.kProfV*v.^2);
    Ppar  = D .* v;

    P = (Pind + Pprof + Ppar)/p.eta;
end
