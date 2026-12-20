%% Plot Joint Angles q(t) [Task 2.2.3]
% Reads the bus logged by the "To Workspace" block (out.simout) with the
% elements q and qdot (timeseries).
if ~exist('out', 'var')
    error('Variable "out" not found in workspace. Run the Simulink simulation first.');
end

t_q = out.simout.q.Time;
q = squeeze(out.simout.q.Data);
if size(q, 1) ~= length(t_q), q = q.'; end

figure('Color', 'w');
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
plot(t_q, q, 'LineWidth', 2);
grid on;
xlabel('Time t [s]', 'FontSize', 12);
ylabel('Joint angles q_i [rad]', 'FontSize', 12);
legend('q_1', 'q_2', 'q_3', 'Location', 'best');

%% Plot Joint Velocities dq/dt(t)
t_qdot = out.simout.qdot.Time;
qdot = squeeze(out.simout.qdot.Data);
if size(qdot, 1) ~= length(t_qdot), qdot = qdot.'; end

figure('Color', 'w');
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
plot(t_qdot, qdot, 'LineWidth', 2);
grid on;
xlabel('Time t [s]', 'FontSize', 12);
ylabel('Joint velocities dq_i/dt [rad/s]', 'FontSize', 12);
legend('dq_1/dt', 'dq_2/dt', 'dq_3/dt', 'Location', 'best');
