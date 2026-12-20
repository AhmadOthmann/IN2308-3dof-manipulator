%% Task 3.2.4: Joint PD with damping design by double diagonalization
% Runs Simulink_Ahmed for three damping factors zeta with
%   Gravity Compensation ON, Joint PD (constant Kd) OFF, Joint PD (double diag.) ON
% and plots q(t) and tau(t) for all cases. Kd(q) = Q'*D*Q is computed online
% from M(q) inside "Joint PD (double diag.)/Kd design (double diag.)".

if ~exist('Kp', 'var') || ~exist('q0', 'var'), run('init.m'); end

mdl = 'Simulink_Ahmed';
load_system(mdl);

zetas  = [0.5, 1.0, 1.5];                       % under- / critically / over-damped
labels = {'underdamped', 'critically damped', 'overdamped'};
q_d    = [pi/4; pi/6; -pi/6];                    % must match the q_d Constant block

nZ = numel(zetas);
in = repmat(Simulink.SimulationInput(mdl), 1, nZ);   % fresh array (no stale entries)
for k = 1:nZ
    in(k) = in(k).setVariable('zeta', zetas(k));
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch'],  'sw', '0'); % Gravity Comp ON
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch1'], 'sw', '1'); % Joint PD (const. Kd) OFF
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch2'], 'sw', '0'); % Joint PD (double diag.) ON
    in(k) = in(k).setBlockParameter([mdl '/3DOF Planar Manipulator/Visualization'], 'Commented', 'on');
end
outs = sim(in, 'ShowProgress', 'off');

%% Collect results
res = struct('t', {}, 'q', {}, 'tt', {}, 'tau', {});
for k = 1:nZ
    if ~isempty(outs(k).ErrorMessage), error('zeta = %g: %s', zetas(k), outs(k).ErrorMessage); end
    [res(k).t,  res(k).q]   = getTs(outs(k).simout.q);
    [res(k).tt, res(k).tau] = getTs(outs(k).tau_out);
end

%% Summary table: overshoot and steady-state error per joint and zeta
q_init = res(1).q(1, :).';
rows = {};
for k = 1:nZ
    for i = 1:3
        step_dir = sign(q_d(i) - q_init(i));
        excess   = max(step_dir * (res(k).q(:, i) - q_d(i)));
        os_pct   = max(excess, 0) / abs(q_d(i) - q_init(i)) * 100;
        ss_err   = q_d(i) - res(k).q(end, i);
        rows(end+1, :) = {zetas(k), sprintf('Joint %d', i), round(rad2deg(q_init(i)), 2), ...
            round(rad2deg(q_d(i)), 2), round(rad2deg(res(k).q(end, i)), 2), ...
            round(rad2deg(ss_err), 3), round(os_pct, 2)}; %#ok<SAGROW>
    end
end
T = cell2table(rows, 'VariableNames', {'zeta', 'Joint', 'Initial_deg', 'Target_deg', ...
    'Final_deg', 'SSError_deg', 'Overshoot_pct'});
fprintf('=== Task 3.2.4: double diagonalization, Kp = diag(%s) ===\n', mat2str(diag(Kp)'));
disp(T);

%% Figure 1: joint angles q_i(t), one subplot per joint, three zeta overlaid
colors = lines(nZ);
fig1 = figure('Color', 'w', 'Name', 'Task 3.2.4 - Joint angles for different zeta', 'Position', [100 100 900 750]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
for i = 1:3
    subplot(3, 1, i); hold on; grid on;
    for k = 1:nZ
        plot(res(k).t, res(k).q(:, i), 'Color', colors(k, :), 'LineWidth', 2, ...
            'DisplayName', sprintf('\\zeta = %.1f (%s)', zetas(k), labels{k}));
    end
    yline(q_d(i), 'k--', 'LineWidth', 2, 'DisplayName', sprintf('q_{d,%d}', i));
    ylabel(sprintf('q_%d [rad]', i));
    legend('Location', 'best');
    if i == 1
        title(sprintf('Joint angles, double diagonalization (K_p = diag(%s))', mat2str(diag(Kp)')));
    end
end
xlabel('Time t [s]');

%% Figure 2: joint torques tau_i(t), one subplot per joint, three zeta overlaid
fig2 = figure('Color', 'w', 'Name', 'Task 3.2.4 - Joint torques for different zeta', 'Position', [150 100 900 750]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
for i = 1:3
    subplot(3, 1, i); hold on; grid on;
    for k = 1:nZ
        plot(res(k).tt, res(k).tau(:, i), 'Color', colors(k, :), 'LineWidth', 2, ...
            'DisplayName', sprintf('\\zeta = %.1f', zetas(k)));
    end
    ylabel(sprintf('\\tau_%d [Nm]', i));
    legend('Location', 'best');
    if i == 1
        title('Commanded joint torques \tau (gravity compensation + PD)');
    end
end
xlabel('Time t [s]');

%% Save Figures (Uncomment to export PNGs)
% exportgraphics(fig1, 'task_3_2_4_q.png',   'Resolution', 300);
% exportgraphics(fig2, 'task_3_2_4_tau.png', 'Resolution', 300);

%% Helper
function [t, x] = getTs(ts)
    t = ts.Time;
    x = squeeze(ts.Data);
    if size(x, 1) ~= numel(t), x = x.'; end
end
