%% Task 6.2.1: invkin.slx, convergence vs. step gain K for both IK methods
% Runs invkin.slx for several K (same K for Newton and gradient) from the
% initial guess q0_ik and reports iterations to ||e|| < tol and the final ||e||.

if ~exist('q0_ik', 'var') || ~exist('x_d_ik', 'var'), run('init.m'); end

m = 'invkin';
load_system(m);

K_values = [0.05, 0.1, 0.2, 0.3, 0.4, 0.45, 0.5, 0.8, 1.0, 1.5, 1.9, 2.1];
tol      = 1e-4;                                 % convergence threshold on ||e||

nK = numel(K_values);
in = repmat(Simulink.SimulationInput(m), 1, nK);   % fresh array (no stale entries)
for k = 1:nK
    in(k) = in(k).setVariable('K_newton',   K_values(k));
    in(k) = in(k).setVariable('K_gradient', K_values(k));
end
outs = sim(in, 'ShowProgress', 'off');

iters  = nan(nK, 2);  e_end = nan(nK, 2);
fields = {'e_newton', 'e_gradient'};
for k = 1:nK
    if ~isempty(outs(k).ErrorMessage), error('K = %g: %s', K_values(k), outs(k).ErrorMessage); end
    for j = 1:2
        [~, e] = getTs(outs(k).(fields{j}));
        en = vecnorm(e, 2, 2);
        e_end(k, j) = en(end);
        i = find(en < tol, 1);
        if ~isempty(i), iters(k, j) = i - 1; end
    end
end

colors = lines(2);
fig = figure('Color', 'w', 'Name', 'Task 6.2.1 - IK step gain', 'Position', [100 100 900 650]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
mlabel = {'Newton (J^{-1})', 'gradient (J^T)'};
subplot(2, 1, 1); hold on; grid on;
for j = 1:2
    plot(K_values, iters(:, j), '-o', 'Color', colors(j, :), 'LineWidth', 2, 'DisplayName', mlabel{j});
end
ylabel(sprintf('Iterations to ||e|| < %g [-]', tol));
title(sprintf('x_d = [%g m, %g m, %g deg], q_0 = [%s] deg, %d iterations', x_d_ik(1), x_d_ik(2), ...
    rad2deg(x_d_ik(3)), num2str(round(rad2deg(q0_ik(:)')), '%g '), n_ik));
legend('Location', 'best');
subplot(2, 1, 2); hold on; grid on;
for j = 1:2
    plot(K_values, e_end(:, j), '-o', 'Color', colors(j, :), 'LineWidth', 2, 'DisplayName', mlabel{j});
end
set(gca, 'YScale', 'log');
xlabel('Step gain K [-]');
ylabel(sprintf('||e|| after %d iterations [-]', n_ik));
legend('Location', 'best');

K = K_values(:);
disp('=== Task 6.2.1: IK convergence vs. step gain (NaN: no convergence) ===');
Tik = table(K, iters(:, 1), e_end(:, 1), iters(:, 2), e_end(:, 2), 'VariableNames', ...
    {'K', 'Newton_iters', 'Newton_e_end', 'Gradient_iters', 'Gradient_e_end'});
disp(Tik);

%% Helper
function [t, x] = getTs(ts)
    t = ts.Time;
    x = squeeze(ts.Data);
    if size(x, 1) ~= numel(t), x = x.'; end
end
