%% Task 2.2.4: Plot Open-Loop TCP Pose and TCP Velocity
if ~exist('out', 'var')
    error('Variable "out" not found in workspace. Run the Simulink simulation first.');
end

% Extract timeseries directly from out.joint_out
t_pose = out.joint_out.x_tcp.Time;
x_tcp  = squeeze(out.joint_out.x_tcp.Data);

t_vel  = out.joint_out.x_tcp_dot.Time;
v_tcp  = squeeze(out.joint_out.x_tcp_dot.Data);

% Ensure N x 3 orientation (rows = time steps, columns = [x, y, theta])
if size(x_tcp, 1) == 3 && size(x_tcp, 2) ~= 3
    x_tcp = x_tcp';
end
if size(v_tcp, 1) == 3 && size(v_tcp, 2) ~= 3
    v_tcp = v_tcp';
end

%% Figure 1: TCP Pose [x, y, theta]
fig1 = figure('Color', 'w', 'Name', 'Task 2.2.4 - TCP Pose');
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)

subplot(2, 1, 1);
plot(t_pose, x_tcp(:, 1), 'LineWidth', 2); hold on;
plot(t_pose, x_tcp(:, 2), 'LineWidth', 2);
grid on;
ylabel('Position [m]', 'FontSize', 11);
title('Open-Loop TCP Position & Orientation', 'FontSize', 12);
legend('x_{tcp}', 'y_{tcp}', 'Location', 'best');

subplot(2, 1, 2);
plot(t_pose, x_tcp(:, 3), 'LineWidth', 2, 'Color', [0.4940 0.1840 0.5560]);
grid on;
xlabel('Time [s]', 'FontSize', 11);
ylabel('Orientation \theta [rad]', 'FontSize', 11);
legend('\theta = q_1 + q_2 + q_3', 'Location', 'best');

%% Figure 2: TCP Velocity [xdot, ydot, thetadot]
fig2 = figure('Color', 'w', 'Name', 'Task 2.2.4 - TCP Velocity');
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)

subplot(2, 1, 1);
plot(t_vel, v_tcp(:, 1), 'LineWidth', 2); hold on;
plot(t_vel, v_tcp(:, 2), 'LineWidth', 2);
grid on;
ylabel('Linear Velocity [m/s]', 'FontSize', 11);
title('Open-Loop TCP Linear & Angular Velocities', 'FontSize', 12);
legend('v_x', 'v_y', 'Location', 'best');

subplot(2, 1, 2);
plot(t_vel, v_tcp(:, 3), 'LineWidth', 2, 'Color', [0.4940 0.1840 0.5560]);
grid on;
xlabel('Time [s]', 'FontSize', 11);
ylabel('Angular Velocity [rad/s]', 'FontSize', 11);
legend('\omega_z = d\theta/dt', 'Location', 'best');

%% Save Figures (Uncomment to export PNGs)
% exportgraphics(fig1, 'task_2_2_4_tcp_pose.png', 'Resolution', 300);
% exportgraphics(fig2, 'task_2_2_4_tcp_vel.png', 'Resolution', 300);