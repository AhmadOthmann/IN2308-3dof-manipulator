%% Task 4.2.2: Cartesian impedance, TCP position for several Kx, Dx (reachable target)
% Gravity compensation ON, Cartesian Impedance (transl.) ON, joint controllers OFF.

if ~exist('Kx', 'var') || ~exist('q0', 'var'), run('init.m'); end

mdl = 'Simulink_Ahmed';
load_system(mdl);
c = [mdl '/Controller/'];

xd = [0.5; 0.5];                                 % reachable target [m]
gainSets = struct( ...
    'name', {'soft', 'medium', 'stiff'}, ...
    'Kx',   {diag([100 100]), diag([500 500]), diag([2000 2000])}, ...   % [N/m]
    'Dx',   {diag([10 10]),   diag([50 50]),   diag([100 100])});        % [Ns/m]

nS = numel(gainSets);
in = repmat(Simulink.SimulationInput(mdl), 1, nS);   % fresh array (no stale entries)
for k = 1:nS
    in(k) = in(k).setVariable('x_d', xd);
    in(k) = in(k).setVariable('Kx', gainSets(k).Kx);
    in(k) = in(k).setVariable('Dx', gainSets(k).Dx);
    in(k) = setControllers(in(k), c, [1 0 0 1 0]);   % GC, PD, PD dd, Cart, IK
    in(k) = in(k).setBlockParameter([mdl '/3DOF Planar Manipulator/Visualization'], 'Commented', 'on');
end
outs = sim(in, 'ShowProgress', 'off');

colors = lines(nS);
fig = figure('Color', 'w', 'Name', 'Task 4.2.2 - Cartesian gains', 'Position', [100 100 900 650]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
lbl = {'x', 'y'};
Set = cell(nS, 1); Overshoot_y_pct = zeros(nS, 1); Settle2pct_s = zeros(nS, 1);
for k = 1:nS
    if ~isempty(outs(k).ErrorMessage), error('%s: %s', gainSets(k).name, outs(k).ErrorMessage); end
    [t, x] = getTs(outs(k).joint_out.x_tcp);
    for j = 1:2
        subplot(2, 1, j); hold on; grid on;
        plot(t, x(:, j), 'Color', colors(k, :), 'LineWidth', 2, 'DisplayName', ...
            sprintf('%s: K_x = %g, D_x = %g', gainSets(k).name, gainSets(k).Kx(1), gainSets(k).Dx(1)));
    end
    e  = vecnorm(x(:, 1:2) - xd.', 2, 2);
    iL = find(e > 0.02 * e(1), 1, 'last');
    Settle2pct_s(k) = t(min(iL + 1, numel(t)));
    Overshoot_y_pct(k) = max(0, max(x(:, 2)) - xd(2)) / abs(xd(2) - x(1, 2)) * 100;
    Set{k} = gainSets(k).name;
end
for j = 1:2
    subplot(2, 1, j);
    yline(xd(j), 'k--', 'LineWidth', 2, 'DisplayName', sprintf('%s_d', lbl{j}));
    ylabel(sprintf('TCP %s [m]', lbl{j}));
    legend('Location', 'best');
end
subplot(2, 1, 1); title(sprintf('TCP position for x_d = [%g, %g] m (K_x, D_x as diag(k, k))', xd(1), xd(2)));
subplot(2, 1, 2); xlabel('Time t [s]');

Kx_Nm = arrayfun(@(s) s.Kx(1), gainSets(:)); Dx_Nsm = arrayfun(@(s) s.Dx(1), gainSets(:));
disp('=== Task 4.2.2: Cartesian gain comparison ===');
Tcart = table(Set, Kx_Nm, Dx_Nsm, round(Overshoot_y_pct, 2), round(Settle2pct_s, 2), ...
    'VariableNames', {'Set', 'Kx_N_per_m', 'Dx_Ns_per_m', 'Overshoot_y_pct', 'Settle2pct_s'});
disp(Tcart);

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
