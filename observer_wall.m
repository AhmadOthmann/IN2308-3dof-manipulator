%% Task 5.2.1: Momentum observer, impacts against the wall
% Gravity compensation ON, Cartesian Impedance (transl.) ON with a target
% behind the wall, wall ON, no measurement noise.

if ~exist('K_I', 'var') || ~exist('q0', 'var'), run('init.m'); end

mdl = 'Simulink_Ahmed';
load_system(mdl);
c = [mdl '/Controller/'];

xd_wall = [-0.7; -0.4];                          % target behind the wall [m]

in = Simulink.SimulationInput(mdl);
in = in.setVariable('wall_on', 1);
in = in.setVariable('noise_on', 0);
in = in.setVariable('x_d', xd_wall);
in = setControllers(in, c, [1 0 0 1 0]);         % GC, PD, PD dd, Cart, IK
in = in.setBlockParameter([mdl '/3DOF Planar Manipulator/Visualization'], 'Commented', 'on');
out_wall = sim(in);

[t,  tau_ext] = getTs(out_wall.tau_ext_out);
[tr, tau_hat] = getTs(out_wall.tau_ext_hat_out);
[tx, x]       = getTs(out_wall.joint_out.x_tcp);
t_contact = t(find(any(abs(tau_ext) > 1e-9, 2), 1));

colors = lines(3);
fig = figure('Color', 'w', 'Name', 'Task 5.2.1 - Observer and wall', 'Position', [100 100 900 800]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
subplot(4, 1, 1); hold on; grid on;
plot(tx, x(:, 1), 'Color', colors(1, :), 'LineWidth', 2, 'DisplayName', 'TCP x');
yline(wall_x0(1), 'k-', 'LineWidth', 2, 'DisplayName', 'wall');
yline(xd_wall(1), '--', 'Color', colors(1, :), 'LineWidth', 2, 'DisplayName', 'x_d');
ylabel('x [m]');
title(sprintf('Wall at x = %g m, K_I = diag(%s) 1/s, first contact at t = %.2f s', ...
    wall_x0(1), mat2str(diag(K_I)'), t_contact));
legend('Location', 'best');
for i = 1:3
    subplot(4, 1, i + 1); hold on; grid on;
    plot(t,  tau_ext(:, i), 'k--', 'LineWidth', 2, 'DisplayName', sprintf('\\tau_{ext,%d} (wall)', i));
    plot(tr, tau_hat(:, i), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('estimate r_%d', i));
    ylabel(sprintf('\\tau_{ext,%d} [Nm]', i));
    legend('Location', 'best');
end
xlabel('Time t [s]');

Joint = {'Joint 1'; 'Joint 2'; 'Joint 3'};
fprintf('=== Task 5.2.1: external torque at t_end (first contact at %.3f s) ===\n', t_contact);
Twall = table(Joint, round(tau_ext(end, :).', 3), round(tau_hat(end, :).', 3), ...
    'VariableNames', {'Joint', 'TauExt_Nm', 'Estimate_Nm'});
disp(Twall);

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
