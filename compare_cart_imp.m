%% Task 4.2.1: Translational Cartesian impedance, reachable vs unreachable target
% Gravity compensation ON, Cartesian Impedance (transl.) ON, joint controllers OFF.

if ~exist('Kx', 'var') || ~exist('q0', 'var'), run('init.m'); end

mdl = 'Simulink_Ahmed';
load_system(mdl);
c = [mdl '/Controller/'];

targets = {[0.5; 0.5], [0; 1.5]};               % reachable, unreachable [m]
names   = {'reachable', 'unreachable'};

nT = numel(targets);
in = repmat(Simulink.SimulationInput(mdl), 1, nT);   % fresh array (no stale entries)
for k = 1:nT
    in(k) = in(k).setVariable('x_d', targets{k});
    in(k) = setControllers(in(k), c, [1 0 0 1 0]);   % GC, PD, PD dd, Cart, IK
    in(k) = in(k).setBlockParameter([mdl '/3DOF Planar Manipulator/Visualization'], 'Commented', 'on');
end
outs = sim(in, 'ShowProgress', 'off');

colors = lines(3);
fig = figure('Color', 'w', 'Name', 'Task 4.2.1 - Cartesian impedance', 'Position', [100 100 1100 650]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
Target = cell(nT, 1); Final_x_m = zeros(nT, 1); Final_y_m = zeros(nT, 1); PosError_m = zeros(nT, 1);
for k = 1:nT
    if ~isempty(outs(k).ErrorMessage), error('%s: %s', names{k}, outs(k).ErrorMessage); end
    [t, x] = getTs(outs(k).joint_out.x_tcp);
    [tq, q] = getTs(outs(k).simout.q);
    xd = targets{k};

    subplot(2, nT, k); hold on; grid on;
    plot(t, x(:, 1), 'Color', colors(1, :), 'LineWidth', 2, 'DisplayName', 'x');
    plot(t, x(:, 2), 'Color', colors(2, :), 'LineWidth', 2, 'DisplayName', 'y');
    yline(xd(1), '--', 'Color', colors(1, :), 'LineWidth', 2, 'DisplayName', 'x_d');
    yline(xd(2), '--', 'Color', colors(2, :), 'LineWidth', 2, 'DisplayName', 'y_d');
    xlabel('Time t [s]'); ylabel('TCP position [m]');
    title(sprintf('%s target x_d = [%g, %g] m', names{k}, xd(1), xd(2)));
    legend('Location', 'best', 'NumColumns', 2);

    subplot(2, nT, nT + k); hold on; grid on;
    for i = 1:3
        plot(tq, q(:, i), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('q_%d', i));
    end
    xlabel('Time t [s]'); ylabel('Joint angles q_i [rad]');
    legend('Location', 'best');

    Target{k} = sprintf('[%g, %g]', xd(1), xd(2));
    Final_x_m(k) = x(end, 1); Final_y_m(k) = x(end, 2);
    PosError_m(k) = norm(xd - x(end, 1:2).');
end
sgtitle(sprintf('K_x = diag(%s) N/m, D_x = diag(%s) Ns/m', mat2str(diag(Kx)'), mat2str(diag(Dx)')));
disp('=== Task 4.2.1: final TCP position ===');
Tcart_reach = table(Target, round(Final_x_m, 4), round(Final_y_m, 4), round(PosError_m, 4), ...
    'VariableNames', {'Target_m', 'Final_x_m', 'Final_y_m', 'PosError_m'});
disp(Tcart_reach);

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
