%% BALL-AND-BEAM: LQR Q/R TUNING
% State order:
%   z(1) = psi      : crank angular deviation [deg]
%   z(2) = x_dot    : ball velocity [m/s]
%   z(3) = x        : ball displacement [m]
%
% Input:
%   u = servo angular command deviation from 90 deg [deg]
%
% The plant matrices A and B are FIXED from the identified physical model.
% Only the LQR weighting matrices Q and R are varied during the sweep.
%
% Selection objective:
%   1) Stable closed-loop poles
%   2) Overshoot <= MAX_OVERSHOOT_PCT
%   3) Peak |u| <= MAX_INPUT_DEG for the specified initial condition
%   4) Minimum 2%-settling time; tie-break by overshoot then control effort
%
% Requires Control System Toolbox (lqr, ss, initial).

clc;
clear;
close all;

%% 1. FIXED PHYSICAL MODEL PARAMETERS (DO NOT TUNE HERE)

TAU_SERVO = 0.0818;       % Servo time constant [s]

m_ball = 0.025;           % Ball mass [kg]
J_ball = 9.76563e-6;       % Ball moment of inertia [kg.m^2]
rho_eff = 0.0189;          % Corrected effective rolling radius [m]
g = 9.81;                  % Gravitational acceleration [m/s^2]

K_ball = g / (1 + J_ball/(m_ball*rho_eff^2));
K_link_deg2rad = pi/(180*11);

% Ball acceleration from crank angle in degrees:
% x_ddot = -K_ball*K_link_deg2rad*psi
K_psi_to_acc = -K_ball*K_link_deg2rad;

%% 2. FIXED STATE-SPACE MODEL

% State vector z = [psi; x_dot; x]
% Input u = servo command deviation from the 90-deg neutral position [deg]

A = [ -1/TAU_SERVO,  0, 0;
      K_psi_to_acc,  0, 0;
      0,             1, 0 ];

B = [1/TAU_SERVO;
     0;
     0];

C = eye(3);
D = zeros(3,1);

fprintf('\n===== FIXED STATE-SPACE MODEL =====\n');
disp('A ='); disp(A);
disp('B ='); disp(B);
disp('C ='); disp(C);
disp('D ='); disp(D);
fprintf('K_ball = %.8f m/s^2/rad\n', K_ball);
fprintf('K_psi_to_acc = %.10f m/s^2/deg\n', K_psi_to_acc);

%% 3. TEST CONDITION AND DESIGN LIMITS

% Zero-reference regulation from an initial ball displacement of +5 cm.
% Change this initial condition if you want to test another case.
x0 = [0; 0; 0.05];       % [crank angle deg; ball velocity m/s; ball position m]
t = (0:0.01:20)';        % Simulation time [s]

% Initial design constraints. These are simulation design limits;
% replace MAX_INPUT_DEG with your experimentally approved operating limit.
MAX_INPUT_DEG = 10;      % Maximum allowed absolute servo command deviation [deg]
MAX_OVERSHOOT_PCT = 5;   % Maximum allowed position overshoot [%]
SETTLING_BAND_FRACTION = 0.02; % 2% of initial position

settlingBand = max(SETTLING_BAND_FRACTION*abs(x0(3)), 1e-5);

%% 4. BASELINE LQR DESIGN (PREVIOUS Q AND R)

Q_baseline = diag([0.01, 25, 100]);
R_baseline = 0.01;

K_baseline = lqr(A, B, Q_baseline, R_baseline);
Acl_baseline = A - B*K_baseline;
poles_baseline = eig(Acl_baseline);

sys_baseline = ss(Acl_baseline, zeros(3,1), eye(3), zeros(3,1));
X_baseline = initial(sys_baseline, x0, t);
u_baseline = -(K_baseline*X_baseline')';

baselineSettling = getSettlingTime(t, X_baseline(:,3), settlingBand);
baselineOvershoot = max(0, -min(X_baseline(:,3)))/max(abs(x0(3)),eps)*100;
baselinePeakU = max(abs(u_baseline));
baselineEffort = trapz(t, u_baseline.^2);

%% 5. Q/R GRID SEARCH — ONLY Q AND R ARE CHANGED

% Diagonal Q weights are swept independently for the three states.
% R is the scalar penalty on the servo command deviation.
q1Grid = [0.001, 0.003, 0.01, 0.03, 0.1];       % Crank-angle weight
q2Grid = [5, 10, 25, 50, 100];                  % Ball-velocity weight
q3Grid = [10, 25, 50, 100, 200];                % Ball-position weight
rGrid  = [0.001, 0.003, 0.01, 0.03, 0.1];       % Control-effort weight

% Columns:
% [SettlingTime, Overshoot, PeakU, Effort, q1, q2, q3, R, K1, K2, K3]
allResults = zeros(0,11);
feasibleResults = zeros(0,11);

totalRuns = numel(q1Grid)*numel(q2Grid)*numel(q3Grid)*numel(rGrid);
runNumber = 0;

fprintf('\nStarting Q/R sweep: %d candidate designs...\n', totalRuns);

for q1 = q1Grid
    for q2 = q2Grid
        for q3 = q3Grid
            Q_try = diag([q1, q2, q3]);

            for R_try = rGrid
                runNumber = runNumber + 1;

                try
                    % Calculate LQR gain for this Q/R pair.
                    K_try = lqr(A, B, Q_try, R_try);

                    % Closed-loop state matrix for u = -K*z.
                    Acl_try = A - B*K_try;
                    poles_try = eig(Acl_try);

                    % Reject unstable or marginally stable candidates.
                    if any(real(poles_try) >= -1e-8)
                        continue;
                    end

                    % Zero-reference initial-condition response.
                    sys_try = ss(Acl_try, zeros(3,1), eye(3), zeros(3,1));
                    X_try = initial(sys_try, x0, t);
                    u_try = -(K_try*X_try')';

                    % Performance metrics.
                    Ts_try = getSettlingTime(t, X_try(:,3), settlingBand);
                    OS_try = max(0, -min(X_try(:,3))) ...
                             / max(abs(x0(3)),eps)*100;
                    Upeak_try = max(abs(u_try));
                    effort_try = trapz(t, u_try.^2);

                    row = [Ts_try, OS_try, Upeak_try, effort_try, ...
                           q1, q2, q3, R_try, K_try(1), K_try(2), K_try(3)];

                    allResults(end+1,:) = row; %#ok<SAGROW>

                    % Feasibility constraints.
                    if isfinite(Ts_try) && ...
                       OS_try <= MAX_OVERSHOOT_PCT && ...
                       Upeak_try <= MAX_INPUT_DEG
                        feasibleResults(end+1,:) = row; %#ok<SAGROW>
                    end

                catch
                    % Skip candidates for which the Riccati solution fails.
                    continue;
                end
            end
        end
    end
end

fprintf('Completed %d/%d candidate designs.\n', runNumber, totalRuns);

if isempty(feasibleResults)
    error(['No candidate satisfies the current constraints. ', ...
           'Expand the Q/R grids or revise the design limits.']);
end

%% 6. SELECT THE BEST FEASIBLE DESIGN

% Primary objective: minimum settling time.
% Tie-breakers: lower overshoot, then lower control effort.
feasibleResults = sortrows(feasibleResults, [1 2 4]);
best = feasibleResults(1,:);

bestSettling = best(1);
bestOvershoot = best(2);
bestPeakU = best(3);
bestEffort = best(4);

Q_best = diag(best(5:7));
R_best = best(8);
K_best = best(9:11);

Acl_best = A - B*K_best;
poles_best = eig(Acl_best);

sys_best = ss(Acl_best, zeros(3,1), eye(3), zeros(3,1));
X_best = initial(sys_best, x0, t);
u_best = -(K_best*X_best')';

%% 7. PRINT THE RESULT

fprintf('\n============================================\n');
fprintf('BEST FEASIBLE LQR DESIGN FROM THE Q/R SWEEP\n');
fprintf('============================================\n');
fprintf('Q_best =\n'); disp(Q_best);
fprintf('R_best = %.8g\n', R_best);
fprintf('K_best =\n'); disp(K_best);
fprintf('Closed-loop poles =\n'); disp(poles_best);

fprintf('Settling time (2%% band) = %.3f s\n', bestSettling);
fprintf('Position overshoot      = %.3f %%\n', bestOvershoot);
fprintf('Peak |servo deviation|  = %.3f deg\n', bestPeakU);
fprintf('Control effort integral = %.4f deg^2.s\n', bestEffort);

fprintf('\nSimulink Gain block value (use Matrix K*u):\n');
disp(-K_best);

fprintf('State order: [Crank angle (deg); Ball velocity (m/s); Ball position (m)]\n');

%% 8. COMPARE WITH THE PREVIOUS BASELINE DESIGN

fprintf('\n===== BASELINE VS SELECTED DESIGN =====\n');
fprintf('Baseline K = [%.6f  %.6f  %.6f]\n', K_baseline);
fprintf('Best K     = [%.6f  %.6f  %.6f]\n', K_best);
fprintf('Baseline settling time = %.3f s\n', baselineSettling);
fprintf('Best settling time     = %.3f s\n', bestSettling);
fprintf('Baseline overshoot     = %.3f %%\n', baselineOvershoot);
fprintf('Best overshoot         = %.3f %%\n', bestOvershoot);
fprintf('Baseline peak input    = %.3f deg\n', baselinePeakU);
fprintf('Best peak input        = %.3f deg\n', bestPeakU);

%% 9. FIGURE 1 — OPTIMIZED STATE RESPONSES

fig1 = figure('Name','LQR - Optimized State Responses','Color','w');

subplot(3,1,1);
plot(t, X_best(:,1), 'LineWidth', 1.7);
grid on;
ylabel('\psi (deg)');
title('Optimized LQR State Responses');
yline(0,'k:');

subplot(3,1,2);
plot(t, X_best(:,2), 'LineWidth', 1.7);
grid on;
ylabel('Ball velocity (m/s)');
yline(0,'k:');

subplot(3,1,3);
plot(t, X_best(:,3), 'LineWidth', 1.7);
hold on;
plot(t, zeros(size(t)), 'k--');
grid on;
ylabel('Ball position (m)');
xlabel('Time (s)');
legend('Ball position','Zero reference','Location','best');

%% 10. FIGURE 2 — SERVO CONTROL INPUT

fig2 = figure('Name','LQR - Servo Control Input','Color','w');
plot(t, u_best, 'LineWidth', 1.8);
hold on;
plot(t, MAX_INPUT_DEG*ones(size(t)), 'r--', 'LineWidth', 1.1);
plot(t,-MAX_INPUT_DEG*ones(size(t)), 'r--', 'LineWidth', 1.1);
grid on;
xlabel('Time (s)');
ylabel('Servo command deviation (deg)');
title('LQR Control Input');
legend('u = -Kz','Upper design limit','Lower design limit', ...
       'Location','best');

%% 11. FIGURE 3 — BALL POSITION: BASELINE VS OPTIMIZED

fig3 = figure('Name','LQR - Baseline vs Optimized Position','Color','w');
plot(t, X_baseline(:,3), '--', 'LineWidth', 1.7);
hold on;
plot(t, X_best(:,3), 'LineWidth', 1.9);
plot(t, zeros(size(t)), 'k:');
grid on;
xlabel('Time (s)');
ylabel('Ball position (m)');
title('Ball Position: Baseline LQR vs Tuned LQR');
legend('Baseline Q/R','Tuned Q/R','Zero reference','Location','best');

%% 12. FIGURE 4 — CLOSED-LOOP POLE COMPARISON

fig4 = figure('Name','LQR - Closed-Loop Poles','Color','w');
plot(real(poles_baseline), imag(poles_baseline), 'bx', ...
     'MarkerSize', 11, 'LineWidth', 2);
hold on;
plot(real(poles_best), imag(poles_best), 'ro', ...
     'MarkerSize', 9, 'LineWidth', 1.8);
plot([0 0], ylim, 'k--');
grid on;
xlabel('Real Axis');
ylabel('Imaginary Axis');
title('Closed-Loop Pole Locations');
legend('Baseline poles','Tuned poles','Stability boundary', ...
       'Location','best');

%% 13. FIGURE 5 — Q/R SWEEP TRADE-OFF

fig5 = figure('Name','LQR - Q/R Sweep Trade-off','Color','w');
scatter(feasibleResults(:,1), feasibleResults(:,3), 55, ...
        feasibleResults(:,2), 'filled');
hold on;
plot(bestSettling, bestPeakU, 'kp', ...
     'MarkerSize', 16, 'MarkerFaceColor', 'y');
grid on;
xlabel('Settling time (s)');
ylabel('Peak absolute control input (deg)');
title('Feasible Q/R Candidates');
cb = colorbar;
cb.Label.String = 'Position overshoot (%)';
legend('Feasible Q/R candidates','Selected design', ...
       'Location','best');

%% 14. SAVE FIGURES AND RESULTS

resultsFolder = fullfile(pwd, 'LQR_QR_Tuning_Results');
if ~exist(resultsFolder, 'dir')
    mkdir(resultsFolder);
end

saveas(fig1, fullfile(resultsFolder,'Figure_1_State_Responses.png'));
saveas(fig2, fullfile(resultsFolder,'Figure_2_Control_Input.png'));
saveas(fig3, fullfile(resultsFolder,'Figure_3_Baseline_vs_Tuned.png'));
saveas(fig4, fullfile(resultsFolder,'Figure_4_Closed_Loop_Poles.png'));
saveas(fig5, fullfile(resultsFolder,'Figure_5_QR_Sweep_Tradeoff.png'));

% Export feasible candidates as a CSV table.
resultsTable = array2table(feasibleResults, ...
    'VariableNames', {'SettlingTime_s','Overshoot_pct','PeakControl_deg', ...
    'ControlEffort_deg2s','qPsi','qVelocity','qPosition','R', ...
    'Kpsi','Kvelocity','Kposition'});
writetable(resultsTable, fullfile(resultsFolder,'Feasible_QR_Candidates.csv'));

% Save the best design and fixed model matrices for later Simulink use.
save(fullfile(resultsFolder,'Best_LQR_Design.mat'), ...
    'A','B','C','D','Q_best','R_best','K_best','Acl_best', ...
    'poles_best','x0','TAU_SERVO','K_ball','rho_eff');

fprintf('\nFigures and result files saved in:\n%s\n', resultsFolder);

%% LOCAL FUNCTION: 2-PERCENT SETTLING TIME
function Ts = getSettlingTime(t, signal, tolerance)
    idx = find(abs(signal) > tolerance, 1, 'last');

    if isempty(idx)
        Ts = 0;
    elseif idx < numel(t)
        Ts = t(idx+1);
    else
        Ts = Inf;
    end
end
