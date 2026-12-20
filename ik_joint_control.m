%% Task 6.2.3: IK block + joint PD in the 3DOF simulation model
% Gravity compensation ON, "IK + Joint PD" ON (IK initial guess = current q,
% joint PD with double diagonalization damping), all other controllers OFF.

if ~exist('x_d_ik', 'var') || ~exist('q0', 'var'), run('init.m'); end

mdl = 'Simulink_Ahmed';
load_system(mdl);
c = [mdl '/Controller/'];

targets = {[0.93; 0.19; deg2rad(35)], [0.3; -0.6; deg2rad(-45)]};   % [x; y; phi]

nT = numel(targets);
in = repmat(Simulink.SimulationInput(mdl), 1, nT);   % fresh array (no stale entries)
for k = 1:nT
    in(k) = in(k).setVariable('x_d_ik', targets{k});
    in(k) = setControllers(in(k), c, [1 0 0 0 1]);   % GC, PD, PD dd, Cart, IK
    in(k) = in(k).setBlockParameter([mdl '/3DOF Planar Manipulator/Visualization'], 'Commented', 'on');
end
outs = sim(in, 'ShowProgress', 'off');

colors = lines(3);
mname = {'Newton', 'gradient'};
fig = figure('Color', 'w', 'Name', 'Task 6.2.3 - IK + joint PD', 'Position', [100 100 1100 800]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
Target = cell(nT, 1); Final_pose = cell(nT, 1); PosError_m = zeros(nT, 1); OriError_deg = zeros(nT, 1);
for k = 1:nT
    if ~isempty(outs(k).ErrorMessage), error('target %d: %s', k, outs(k).ErrorMessage); end
    [tq, q] = getTs(outs(k).simout.q);
    [t, x]  = getTs(outs(k).joint_out.x_tcp);
    xd = targets{k};

    subplot(3, nT, k); hold on; grid on;
    for i = 1:3
        plot(tq, q(:, i), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('q_%d', i));
    end
    ylabel('Joint angles q_i [rad]');
    title(sprintf('x_d = [%g m, %g m, %g deg], %s IK, K = %g, %d iter./step', ...
        xd(1), xd(2), rad2deg(xd(3)), mname{ik_method}, ik_gain, ik_iter));
    legend('Location', 'best');

    subplot(3, nT, nT + k); hold on; grid on;
    plot(t, x(:, 1), 'Color', colors(1, :), 'LineWidth', 2, 'DisplayName', 'x');
    plot(t, x(:, 2), 'Color', colors(2, :), 'LineWidth', 2, 'DisplayName', 'y');
    yline(xd(1), '--', 'Color', colors(1, :), 'LineWidth', 2, 'DisplayName', 'x_d');
    yline(xd(2), '--', 'Color', colors(2, :), 'LineWidth', 2, 'DisplayName', 'y_d');
    ylabel('TCP position [m]');
    legend('Location', 'best', 'NumColumns', 2);

    subplot(3, nT, 2*nT + k); hold on; grid on;
    plot(t, x(:, 3), 'Color', colors(3, :), 'LineWidth', 2, 'DisplayName', '\phi');
    yline(xd(3), '--', 'Color', colors(3, :), 'LineWidth', 2, 'DisplayName', '\phi_d');
    xlabel('Time t [s]'); ylabel('TCP orientation \phi [rad]');
    legend('Location', 'best');

    Target{k} = sprintf('[%g, %g, %g deg]', xd(1), xd(2), rad2deg(xd(3)));
    Final_pose{k} = sprintf('[%.4f, %.4f, %.2f deg]', x(end, 1), x(end, 2), rad2deg(x(end, 3)));
    PosError_m(k) = norm(xd(1:2) - x(end, 1:2).');
    OriError_deg(k) = rad2deg(xd(3) - x(end, 3));
end
disp('=== Task 6.2.3: final TCP pose ===');
Tikpd = table(Target, Final_pose, PosError_m, round(OriError_deg, 4), ...
    'VariableNames', {'Target', 'Final_pose', 'PosError_m', 'OriError_deg'});
disp(Tikpd);

%% Helpers
function in = setControllers(in, c, on)
    sw = {'Manual Switch', 'Manual Switch1', 'Manual Switch2', 'Manual Switch3', 'Manual Switch4'};
    for s = 1:numel(sw)
        in = in.setBlockParameter([c sw{s}], 'sw', char('1' - on(s)));   % on -> '0'
    end
end

function [t, x] = getTs(ts)
    t = ts.Time;
    x = squeeze(ts.Data);
    if size(x, 1) ~= numel(t), x = x.'; end
end
