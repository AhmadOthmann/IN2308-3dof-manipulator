% 1. Desired target angles (match your q_d Constant block in Simulink)
if ~exist('q_d', 'var')
    q_d = [pi/4; pi/6; -pi/6];   % [rad] -> [45, 30, -30] deg
end
q_d = q_d(:);
q_d_deg = rad2deg(q_d);

% 2. Extract joint states q(t) and qdot(t)
[t, sim_data] = extract_sim_signal(out, 'simout', 6);
q_rad    = sim_data(:, 1:3);
qdot_rad = sim_data(:, 4:6);
q_deg    = rad2deg(q_rad);

% 3. Compute Final Position, Steady-State Error, and Overshoot per Joint
q_init_deg  = q_deg(1, :)';
q_final_deg = q_deg(end, :)';
ss_err_deg  = q_d_deg - q_final_deg;

overshoot_pct = zeros(3, 1);
overshoot_deg = zeros(3, 1);

for i = 1:3
    step_dir = sign(q_d_deg(i) - q_init_deg(i));
    if step_dir == 0
        overshoot_deg(i) = max(abs(q_deg(:, i) - q_d_deg(i)));
        overshoot_pct(i) = 0;
    else
        signed_excess = step_dir * (q_deg(:, i) - q_d_deg(i));
        max_excess = max(signed_excess);
        if max_excess > 0
            overshoot_deg(i) = max_excess;
            overshoot_pct(i) = (max_excess / abs(q_d_deg(i) - q_init_deg(i))) * 100;
        end
    end
end

% 4. Print Summary Table in Command Window
Joint         = {'Joint 1'; 'Joint 2'; 'Joint 3'};
Initial_deg   = round(q_init_deg, 2);
Target_deg    = round(q_d_deg, 2);
Final_deg     = round(q_final_deg, 2);
Error_deg     = round(ss_err_deg, 2);
Overshoot_deg = round(overshoot_deg, 2);
Overshoot_pct = round(overshoot_pct, 2);

SummaryTable = table(Joint, Initial_deg, Target_deg, Final_deg, Error_deg, Overshoot_deg, Overshoot_pct);
disp('=== Joint-Space Step Response Summary ===');
disp(SummaryTable);

% Print final End-Effector (TCP) position if out.joint_out is available
if isprop(out, 'joint_out') || isfield(out, 'joint_out')
    [~, tcp_data] = extract_sim_signal(out, 'joint_out', 6);
    fprintf('Final End-Effector Position: x = %.3f m, y = %.3f m\n\n', ...
        tcp_data(end, 1), tcp_data(end, 2));
end

% 5. Plot Joint Angles, Velocities, and Torques (if logged)
has_tau = isprop(out, 'tau_out') || isfield(out, 'tau_out');
n_rows = 2 + has_tau;

figure('Color', 'w', 'Name', 'Joint PD Behaviour & Overshoot Analysis');
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
colors = lines(3);

% Subplot 1: Joint Angles vs Target
subplot(n_rows, 1, 1); hold on; grid on;
for i = 1:3
    plot(t, q_deg(:, i), 'Color', colors(i, :), 'LineWidth', 2, ...
        'DisplayName', sprintf('q_%d (final: %.1f°, OS: %.1f%%)', i, q_final_deg(i), overshoot_pct(i)));
    yline(q_d_deg(i), '--', 'Color', colors(i, :), 'LineWidth', 2, 'HandleVisibility', 'off');
end
ylabel('Joint Angle [deg]');
title('Joint Angles q(t) vs. Desired Target q_d (dashed)');
legend('Location', 'best');

% Subplot 2: Joint Velocities
subplot(n_rows, 1, 2); hold on; grid on;
for i = 1:3
    plot(t, rad2deg(qdot_rad(:, i)), 'Color', colors(i, :), 'LineWidth', 2, ...
        'DisplayName', sprintf('dq_%d/dt', i));
end
ylabel('Velocity [deg/s]');
title('Joint Velocities');
legend('Location', 'best');
if ~has_tau, xlabel('Time [s]'); end

% Subplot 3: Motor Torques (if out.tau_out exists)
if has_tau
    [t_tau, tau] = extract_sim_signal(out, 'tau_out', 3);
    subplot(n_rows, 1, 3); hold on; grid on;
    for i = 1:3
        plot(t_tau, tau(:, i), 'Color', colors(i, :), 'LineWidth', 2, ...
            'DisplayName', sprintf('\\tau_%d', i));
    end
    xlabel('Time [s]');
    ylabel('Torque [Nm]');
    title('Commanded Joint Torques \tau(t)');
    legend('Location', 'best');
end

%% Helper Function: Extracts [t, data] from Bus Struct, Timeseries, Structure, or Array
function [t_vec, mat] = extract_sim_signal(simOut, fieldName, nCols)
    sig = simOut.(fieldName);
    if isa(sig, 'timeseries')
        t_vec = sig.Time;
        mat   = squeeze(sig.Data);
    elseif isstruct(sig)
        if isfield(sig, 'signals')
            t_vec = sig.time;
            if isempty(t_vec), t_vec = simOut.tout; end
            mat = squeeze(sig.signals.values);
        elseif isfield(sig, 'q') && isfield(sig, 'qdot')
            % Bus struct containing timeseries or numeric arrays for q and qdot
            if isa(sig.q, 'timeseries')
                t_vec = sig.q.Time;
                q_m   = squeeze(sig.q.Data);
                qd_m  = squeeze(sig.qdot.Data);
            else
                t_vec = simOut.tout;
                q_m   = squeeze(sig.q);
                qd_m  = squeeze(sig.qdot);
            end
            if size(q_m, 1) == 3 && size(q_m, 2) ~= 3, q_m = q_m'; end
            if size(qd_m, 1) == 3 && size(qd_m, 2) ~= 3, qd_m = qd_m'; end
            mat = [q_m, qd_m];
        else
            % Generic struct of fields: concatenate all fields horizontally
            fn = fieldnames(sig);
            parts = cell(1, numel(fn));
            t_vec = simOut.tout;
            for k = 1:numel(fn)
                sub = sig.(fn{k});
                if isa(sub, 'timeseries')
                    t_vec = sub.Time;
                    arr = squeeze(sub.Data);
                else
                    arr = squeeze(sub);
                end
                if size(arr, 1) ~= numel(t_vec), arr = arr'; end
                parts{k} = arr;
            end
            mat = [parts{:}];
        end
    else
        t_vec = simOut.tout;
        mat   = squeeze(sig);
    end
    if size(mat, 1) == nCols && size(mat, 2) ~= nCols
        mat = mat';
    end
end