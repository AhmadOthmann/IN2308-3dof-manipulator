%% Task 3.2.3: Joint PD with Gravity Compensation ON vs. OFF
% Runs Simulink_Ahmed twice (Joint PD always ON) and compares q(t) and the
% steady-state error q_d - q(t_end).

if ~exist('Kp', 'var') || ~exist('q0', 'var'), run('init.m'); end

mdl = 'Simulink_Ahmed';
load_system(mdl);

q_d = [pi/4; pi/6; -pi/6];   % must match the q_d Constant block in Joint PD

% Manual Switch: sw = '0' -> lower input (ON = 1), sw = '1' -> upper input (OFF = 0)
cases = struct('name', {'Gravity comp. ON', 'Gravity comp. OFF'}, 'sw', {'0', '1'});

in = repmat(Simulink.SimulationInput(mdl), 1, 2);   % fresh array (no stale entries)
for k = 1:2
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch'],  'sw', cases(k).sw); % Gravity Comp
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch1'], 'sw', '0');         % Joint PD ON
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch2'], 'sw', '1'); % Joint PD (double diag.) OFF
    in(k) = in(k).setBlockParameter([mdl '/3DOF Planar Manipulator/Visualization'], 'Commented', 'on');
end
outs = sim(in, 'ShowProgress', 'off');

ss_err = zeros(3, 2);
colors = lines(3);
figure('Color', 'w', 'Name', 'Task 3.2.3 - Gravity compensation ON vs OFF', 'Position', [100 100 1100 650]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
for k = 1:2
    if ~isempty(outs(k).ErrorMessage), error('%s: %s', cases(k).name, outs(k).ErrorMessage); end
    [t, q] = getTs(outs(k).simout.q);
    ss_err(:, k) = q_d - q(end, :).';

    subplot(2, 2, k); hold on; grid on;
    for i = 1:3
        plot(t, q(:, i), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('q_%d', i));
        yline(q_d(i), '--', 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('q_{d,%d}', i));
    end
    xlabel('Time t [s]'); ylabel('Joint angles q_i [rad]');
    title(sprintf('%s  (K_p = diag(%s), K_d = diag(%s))', cases(k).name, ...
        mat2str(diag(Kp)'), mat2str(diag(Kd)')), 'FontSize', 9);
    legend('Location', 'best', 'NumColumns', 2);
end

subplot(2, 2, [3 4]); grid on; hold on;
b = bar(1:3, ss_err, 'LineWidth', 2);
b(1).DisplayName = cases(1).name; b(2).DisplayName = cases(2).name;
set(gca, 'XTick', 1:3, 'XTickLabel', {'Joint 1', 'Joint 2', 'Joint 3'});
ylabel('Steady-state error q_{d,i} - q_i(t_{end}) [rad]');
title('Steady-state error');
legend('Location', 'best');

%% Summary table in the Command Window
Joint = {'Joint 1'; 'Joint 2'; 'Joint 3'};
Err_GC_ON_rad  = round(ss_err(:, 1), 4);
Err_GC_OFF_rad = round(ss_err(:, 2), 4);
Err_GC_OFF_deg = round(rad2deg(ss_err(:, 2)), 2);
disp('=== Steady-state error: gravity compensation ON vs OFF ===');
disp(table(Joint, Err_GC_ON_rad, Err_GC_OFF_rad, Err_GC_OFF_deg));

%% Helper
function [t, x] = getTs(ts)
    t = ts.Time;
    x = squeeze(ts.Data);
    if size(x, 1) ~= numel(t), x = x.'; end
end
