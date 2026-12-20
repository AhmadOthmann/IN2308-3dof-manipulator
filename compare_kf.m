%% Task 2.2.2: Friction gain K_F sweep (tau = 0, start from q = [0, 0, 0])
% Runs Simulink_Ahmed with all controllers OFF for several friction gains and
% plots q(t) and |qdot(t)|. Use it to choose the K_F that brings the
% manipulator to standstill in about 4 s, then record it in init.m as Kf_4s.
% The time to standstill is taken as the last time with |qdot| > qdotTol.

if ~exist('Kf', 'var') || ~exist('q0', 'var'), run('init.m'); end

mdl = 'Simulink_Ahmed';
load_system(mdl);

Kf_values = [4, 6, 8, 10, 15, 20];                    % <-- edit the sweep
if exist('Kf_4s', 'var'), Kf_values = unique([Kf_values, Kf_4s]); end
qdotTol   = 0.01;                                % standstill threshold [rad/s]
stopTime  = 15;                                  % [s]

nK = numel(Kf_values);
in = repmat(Simulink.SimulationInput(mdl), 1, nK);   % fresh array (no stale entries)
for k = 1:nK
    in(k) = in(k).setVariable('Kf', Kf_values(k));
    in(k) = in(k).setVariable('q0', [0, 0, 0]);
    in(k) = in(k).setModelParameter('StopTime', num2str(stopTime));
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch'],  'sw', '1'); % Gravity Comp OFF
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch1'], 'sw', '1'); % Joint PD OFF
    in(k) = in(k).setBlockParameter([mdl '/Controller/Manual Switch2'], 'sw', '1'); % Joint PD (double diag.) OFF
    in(k) = in(k).setBlockParameter([mdl '/3DOF Planar Manipulator/Visualization'], 'Commented', 'on');
end
outs = sim(in, 'ShowProgress', 'off');

%% Results
t_still = nan(nK, 1);
colors  = lines(nK);
fig = figure('Color', 'w', 'Name', 'Task 2.2.2 - Friction gain sweep', 'Position', [100 100 900 650]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
for k = 1:nK
    if ~isempty(outs(k).ErrorMessage), error('K_F = %g: %s', Kf_values(k), outs(k).ErrorMessage); end
    [t,  q]    = getTs(outs(k).simout.q);
    [tv, qdot] = getTs(outs(k).simout.qdot);
    qdotNorm   = vecnorm(qdot, 2, 2);
    iLast      = find(qdotNorm > qdotTol, 1, 'last');
    if isempty(iLast), t_still(k) = 0; elseif iLast < numel(tv), t_still(k) = tv(iLast + 1); end

    subplot(2, 1, 1); hold on; grid on;
    plot(t, q(:, 1), 'Color', colors(k, :), 'LineWidth', 2, ...
        'DisplayName', sprintf('K_F = %g', Kf_values(k)));
    subplot(2, 1, 2); hold on; grid on;
    plot(tv, qdotNorm, 'Color', colors(k, :), 'LineWidth', 2, ...
        'DisplayName', sprintf('K_F = %g', Kf_values(k)));
end
subplot(2, 1, 1);
ylabel('Joint angle q_1 [rad]');
title('Free motion from q = [0, 0, 0] with \tau = 0');
legend('Location', 'best');
subplot(2, 1, 2);
yline(qdotTol, 'k--', 'LineWidth', 2, 'DisplayName', sprintf('%.2f rad/s', qdotTol));
set(gca, 'YScale', 'log');
xlabel('Time t [s]');
ylabel('||dq/dt|| [rad/s]');
legend('Location', 'best');

KF            = Kf_values(:);
Standstill_s  = round(t_still, 2);   % NaN: not at standstill within stopTime
Tstill = table(KF, Standstill_s);
fprintf('=== Task 2.2.2: time to standstill (||qdot|| < %.2f rad/s) ===\n', qdotTol);
disp(Tstill);

%% Helper
function [t, x] = getTs(ts)
    t = ts.Time;
    x = squeeze(ts.Data);
    if size(x, 1) ~= numel(t), x = x.'; end
end
