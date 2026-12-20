%% Task 5.2.2 / 5.2.3: Momentum observer with measurement noise, several K_I
% Same wall scenario as observer_wall.m, with Gaussian noise on the q and qdot
% measurements used by the observer (noise_q_std, noise_qd_std in init.m).

if ~exist('K_I', 'var') || ~exist('q0', 'var'), run('init.m'); end

mdl = 'Simulink_Ahmed';
load_system(mdl);
c = [mdl '/Controller/'];

xd_wall  = [-0.7; -0.4];                         % target behind the wall [m]
KI_gains = [5, 50, 500];                         % K_I = k * I [1/s]

nK = numel(KI_gains);
in = repmat(Simulink.SimulationInput(mdl), 1, nK);   % fresh array (no stale entries)
for k = 1:nK
    in(k) = in(k).setVariable('K_I', KI_gains(k) * eye(3));
    in(k) = in(k).setVariable('wall_on', 1);
    in(k) = in(k).setVariable('noise_on', 1);
    in(k) = in(k).setVariable('x_d', xd_wall);
    in(k) = setControllers(in(k), c, [1 0 0 1 0]);   % GC, PD, PD dd, Cart, IK
    in(k) = in(k).setBlockParameter([mdl '/3DOF Planar Manipulator/Visualization'], 'Commented', 'on');
end
outs = sim(in, 'ShowProgress', 'off');

colors = lines(nK);
fig = figure('Color', 'w', 'Name', 'Task 5.2.3 - Observer gain comparison', 'Position', [100 100 1200 800]);
if isprop(gcf, 'Theme'), theme(gcf, 'light'); end  % keep white background on dark-themed MATLAB (R2025a+)
KI = KI_gains(:); NoiseStd_Nm = zeros(nK, 3); RMSErr_Nm = zeros(nK, 3); t_contact = NaN;
% one column per K_I, one row per joint, same y-limits per row
for k = 1:nK
    if ~isempty(outs(k).ErrorMessage), error('K_I = %g: %s', KI_gains(k), outs(k).ErrorMessage); end
    [t,  tau_ext] = getTs(outs(k).tau_ext_out);
    [tr, tau_hat] = getTs(outs(k).tau_ext_hat_out);
    t_contact = t(find(any(abs(tau_ext) > 1e-9, 2), 1));
    tau_ext_r = interp1(t, tau_ext, tr, 'previous', 'extrap');
    NoiseStd_Nm(k, :) = std(tau_hat(tr < t_contact, :), 0, 1);
    RMSErr_Nm(k, :)   = sqrt(mean((tau_hat - tau_ext_r).^2, 1));
    for i = 1:3
        subplot(3, nK, (i - 1) * nK + k); hold on; grid on;
        plot(tr, tau_hat(:, i), 'Color', colors(i, :), 'LineWidth', 2, 'DisplayName', sprintf('estimate r_%d', i));
        plot(t, tau_ext(:, i), 'k--', 'LineWidth', 2, 'DisplayName', 'wall torque');
        ylabel(sprintf('\\tau_{ext,%d} [Nm]', i));
        legend('Location', 'best');
        if i == 1, title(sprintf('K_I = %g\\cdotI 1/s', KI_gains(k))); end
        if i == 3, xlabel('Time t [s]'); end
    end
end
for i = 1:3   % common y-limits per joint, set by the true torque with margin
    ax = arrayfun(@(k) subplot(3, nK, (i - 1) * nK + k), 1:nK);
    yl = cell2mat(arrayfun(@(a) ylim(a), ax(1), 'UniformOutput', false));
    lim = [min(yl(1), -5), max(yl(2), 5)];
    set(ax, 'YLim', lim);
end
sgtitle(sprintf('Measurement noise: \\sigma_q = %g rad, \\sigma_{dq} = %g rad/s, T_s = %g s', ...
    noise_q_std, noise_qd_std, Ts_noise));

fprintf('=== Task 5.2.3: observer with noise (first contact at %.3f s) ===\n', t_contact);
Tobs = table(KI, round(NoiseStd_Nm, 3), round(RMSErr_Nm, 3), ...
    'VariableNames', {'K_I', 'NoiseStdBeforeContact_Nm', 'RMSError_Nm'});
disp(Tobs);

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
