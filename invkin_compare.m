%% Task 6.2.2: invkin.slx, error and joint angles per iteration
% Both IK methods, two initial guesses, x_d = [0.93 m, 0.19 m, 35 deg].

if ~exist('q0_ik', 'var') || ~exist('x_d_ik', 'var'), run('init.m'); end

m = 'invkin';
load_system(m);

guesses = {deg2rad([0; -15; 35]), deg2rad([10; 0; 45])};
gnames  = {'q_0 = [0, -15, 35] deg', 'q_0 = [10, 0, 45] deg'};
gtex    = {'$q_0 = [0^\circ, -15^\circ, 35^\circ]^T$', '$q_0 = [10^\circ, 0^\circ, 45^\circ]^T$'};   % for the LaTeX table
methods = struct('name', {'Newton', 'gradient'}, 'tag', {'newton', 'gradient'}, ...
                 'K', {K_newton, K_gradient});

nG = numel(guesses);
in = repmat(Simulink.SimulationInput(m), 1, nG);   % fresh array (no stale entries)
for g = 1:nG
    in(g) = in(g).setVariable('q0_ik', guesses{g});
end
outs = sim(in, 'ShowProgress', 'off');

colors = lines(3);
Method = {}; Guess = {}; Final_e_norm = []; Final_q_deg = {};
for j = 1:numel(methods)
    fig = figure('Color', 'w', 'Name', sprintf('Task 6.2.2 - %s', methods(j).name), ...
        'Position', [100 + 50*j, 100, 1100, 650]);
    if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
    for g = 1:nG
        if ~isempty(outs(g).ErrorMessage), error('%s: %s', gnames{g}, outs(g).ErrorMessage); end
        [k, e] = getTs(outs(g).(['e_' methods(j).tag]));
        [kq, q] = getTs(outs(g).(['q_' methods(j).tag]));
        % iteration axis on log scale (k >= 1) so that both the fast Newton and the
        % slow gradient convergence are visible; k = 0 is the initial guess
        ke = k + 1; kqe = kq + 1;

        subplot(2, nG, g); hold on; grid on;
        elbl = {'e_x [m]', 'e_y [m]', 'e_\phi [rad]'};
        for i = 1:3
            plot(ke, e(:, i), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', elbl{i});
        end
        set(gca, 'XScale', 'log');
        ylabel('Error e = x_d - f(q) [m, m, rad]');
        title(sprintf('%s, K = %g, %s', methods(j).name, methods(j).K, gnames{g}));
        legend('Location', 'best');

        subplot(2, nG, nG + g); hold on; grid on;
        for i = 1:3
            plot(kqe, q(:, i), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('q_%d', i));
        end
        set(gca, 'XScale', 'log');
        xlabel('Iteration k + 1 [-] (log scale)'); ylabel('Joint angles q_i [rad]');
        legend('Location', 'best');

        Method{end+1, 1} = methods(j).name; Guess{end+1, 1} = gtex{g}; %#ok<SAGROW>
        Final_e_norm(end+1, 1) = norm(e(end, :)); %#ok<SAGROW>
        Final_q_deg{end+1, 1} = mat2str(round(rad2deg(q(end, :)), 2)); %#ok<SAGROW>
    end
end
disp('=== Task 6.2.2: IK result after n_ik iterations ===');
Tik_iter = table(Method, Guess, Final_e_norm, Final_q_deg);
disp(Tik_iter);

%% Helper
function [t, x] = getTs(ts)
    t = ts.Time;
    x = squeeze(ts.Data);
    if size(x, 1) ~= numel(t), x = x.'; end
end
