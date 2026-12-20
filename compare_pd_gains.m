%% Task 3.2.2: Compare Joint PD gain settings (Kp, Kd)
% Runs Simulink_Ahmed with Gravity Compensation ON and Joint PD ON for each
% gain set below and plots q(t) and tau(t) for all of them.
%
% Gain sets: A low damping, B tuned values from init.m, C higher stiffness.
% Edit them to show other representative cases.

if ~exist('Kp', 'var') || ~exist('q0', 'var'), run('init.m'); end

mdl = 'Simulink_Ahmed';
load_system(mdl);

gainSets = struct( ...
    'name', {'Set A (low damping)', 'Set B (tuned)', 'Set C (stiff)'}, ...
    'Kp',   {diag([100 100 100]), diag([100 100 100]), diag([400 400 400])}, ...
    'Kd',   {diag([2 2 1]),       diag([10 10 4]),     diag([20 20 8])});

q_d = [pi/4; pi/6; -pi/6];   % must match the q_d Constant block in Joint PD

nSets = numel(gainSets);
in = repmat(Simulink.SimulationInput(mdl), 1, nSets);   % fresh array (no stale entries)
for k = 1:nSets
    in(k) = in(k).setVariable('Kp', gainSets(k).Kp);
    in(k) = in(k).setVariable('Kd', gainSets(k).Kd);
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch'],  'sw', '0'); % Gravity Comp ON
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch1'], 'sw', '0'); % Joint PD ON
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch2'], 'sw', '1'); % Joint PD (double diag.) OFF
    in(k) = in(k).setBlockParameter([mdl '/3DOF Planar Manipulator/Visualization'], 'Commented', 'on'); % no animation
end
outs = sim(in, 'ShowProgress', 'off');

%% Plot: one column per gain set, rows = q(t) and tau(t)
colors = lines(3);
figure('Color', 'w', 'Name', 'Task 3.2.2 - Joint PD gain comparison', 'Position', [100 100 1200 650]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
for k = 1:nSets
    if ~isempty(outs(k).ErrorMessage), error('%s: %s', gainSets(k).name, outs(k).ErrorMessage); end
    [t,  q]   = getTs(outs(k).simout.q);
    [tt, tau] = getTs(outs(k).tau_out);
    ttl = sprintf('K_p = diag(%s), K_d = diag(%s)', ...
        mat2str(diag(gainSets(k).Kp)'), mat2str(diag(gainSets(k).Kd)'));

    subplot(2, nSets, k); hold on; grid on;
    for i = 1:3
        plot(t, q(:, i), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('q_%d', i));
        yline(q_d(i), '--', 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('q_{d,%d}', i));
    end
    xlabel('Time t [s]'); ylabel('Joint angles q_i [rad]');
    title({gainSets(k).name, ttl}, 'FontSize', 9); legend('Location', 'best', 'NumColumns', 2);

    subplot(2, nSets, nSets + k); hold on; grid on;
    for i = 1:3
        plot(tt, tau(:, i), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('\\tau_%d', i));
    end
    xlabel('Time t [s]'); ylabel('Joint torques \tau_i [Nm]');
    legend('Location', 'best');
end

%% Helper
function [t, x] = getTs(ts)
    t = ts.Time;
    x = squeeze(ts.Data);
    if size(x, 1) ~= numel(t), x = x.'; end
end
