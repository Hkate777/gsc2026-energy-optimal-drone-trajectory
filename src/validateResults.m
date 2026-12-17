%% VALIDATERESULTS Validation and plots
% Run after optimizeTrajectory.m.
% Physical consistency assertions are key evidence of model credibility.

    clear; clc; close all;
    addpath(fileparts(mfilename('fullpath')));
    p = drone_params();

    %% Assertion 1: hover power analytic solution
    vh = sqrt(p.mass*p.g/(2*p.rho*p.Atotal));
    P_hover_analytic = (p.mass*p.g)^1.5 / sqrt(2*p.rho*p.Atotal) / p.eta;
    P_hover_model    = powerModel(0, p);
    fprintf('Hover power analytic=%.2f W  model=%.2f W\n', P_hover_analytic, P_hover_model);
    assert(abs(P_hover_analytic - P_hover_model)/P_hover_analytic < 0.2, ...
           'Hover power deviates from the analytic solution; check the power model');

    %% Assertion 2: U-shaped power-speed curve
    vv = linspace(0.5, 18, 100);
    Pv = powerModel(vv, p);
    [~, iMin] = min(Pv);
    assert(iMin > 1 && iMin < numel(vv), 'Power curve has no interior minimum');

    %% Assertion 3: economic speed vs minimum-power speed
    [vEco, ~] = optimalSpeed(p);
    fprintf('Min-power speed=%.2f m/s   economic speed=%.2f m/s\n', vv(iMin), vEco);
    assert(vEco >= vv(iMin), 'Economic speed should not be below minimum-power speed');

    %% Load optimization results
    f = fullfile(fileparts(mfilename('fullpath')),'..','results','optimization_result.mat');
    S = load(f);
    vOpt = S.vOpt; path = S.path; ds = S.ds;

    %% Reconstruct profiles
    sOpt = (0:S.path.len/p.N:S.path.len); sOpt = sOpt(1:numel(vOpt));
    tOpt = cumsum([0, ds./vOpt(2:end)]);
    POpt = powerModel(vOpt, p);
    EOpt = cumsum([0, POpt(1:end-1).*(ds./vOpt(2:end))]);

    vB = p.vBase;
    LB = norm(p.goal-p.start);
    tB = linspace(0, LB/vB, numel(vOpt));
    PB = powerModel(vB, p)*ones(size(vOpt));
    EB = PB.*tB;

    %% Plots
    figure('Color','w','Name','GSC 2026 Demo');
    subplot(2,2,1);
        plot(path.pts(:,1),path.pts(:,2),'b-','LineWidth',2); hold on;
        rectangle('Position',[p.noFlyCenter(1)-p.noFlyR,p.noFlyCenter(2)-p.noFlyR,2*p.noFlyR,2*p.noFlyR],...
                  'Curvature',1,'EdgeColor','r','LineStyle','--');
        plot([p.start(1),p.goal(1)],[p.start(2),p.goal(2)],'r--','LineWidth',1.5);
        plot(p.noFlyCenter(1),p.noFlyCenter(2),'rx');
        xlabel('x (m)'); ylabel('y (m)'); title('Reference path'); axis equal; grid on;

    subplot(2,2,2);
        plot(tOpt,POpt,'b-','LineWidth',2); hold on;
        plot(tB,PB,'r--','LineWidth',1.5);
        xlabel('t (s)'); ylabel('P (W)'); title('Power profile'); legend('Optimized','Baseline'); grid on;

    subplot(2,2,3);
        plot(tOpt,100*(1-EOpt/(p.batteryWh*3600)),'b-','LineWidth',2); hold on;
        plot(tB,100*(1-EB/(p.batteryWh*3600)),'r--','LineWidth',1.5);
        yline(100*p.socMin,'k:','SoC min');
        xlabel('t (s)'); ylabel('SoC (%)'); title('Battery state of charge'); grid on;

    subplot(2,2,4);
        bar([S.Jbase/3600, S.Jopt/3600]);
        set(gca,'XTickLabel',{'Baseline','Optimized'});
        ylabel('Energy (Wh)'); title(sprintf('Energy saving: %.1f%%',100*(S.Jbase-S.Jopt)/S.Jbase));
        grid on;

    saveas(gcf, fullfile(fileparts(mfilename('fullpath')),'..','results','summary.png'));
    fprintf('\nAll physical assertions passed; figure saved to results/summary.png\n');
