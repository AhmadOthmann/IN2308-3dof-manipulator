%% Export all report figures and result tables
% Runs the simulations for Tasks 2.2.1 to 6.2.3, calls the plotting/comparison
% scripts and saves every figure as vector PDF into figures/ and the result
% tables as LaTeX into tables/ (both used by report.tex).
% The Visualization animation is disabled in every run, so no animation
% window is created or exported.

clear; close all;
projDir = fileparts(mfilename('fullpath'));
if isempty(projDir), projDir = pwd; end
cd(projDir);
run('init.m');

figDir = fullfile(projDir, 'figures');
tabDir = fullfile(projDir, 'tables');
if ~isfolder(figDir), mkdir(figDir); end
if ~isfolder(tabDir), mkdir(tabDir); end

mdl = 'Simulink_Ahmed';
load_system(mdl);
visBlk = [mdl '/3DOF Planar Manipulator/Visualization'];
swGC   = [mdl '/Controller/Manual Switch'];    % Gravity Compensation
swPD   = [mdl '/Controller/Manual Switch1'];   % Joint PD (constant Kd)
swDD   = [mdl '/Controller/Manual Switch2'];   % Joint PD (double diag.)
% Manual Switch: sw = '0' -> ON, sw = '1' -> OFF

%% Task 2.2.1: free motion without friction (tau = 0, K_F = 0)
out = runCase(mdl, visBlk, {swGC, '1'; swPD, '1'; swDD, '1'}, {'Kf', 0});
exportNew('plot_qs.m', figDir, {'fig_2_2_1_no_friction_q', 'fig_2_2_1_no_friction_qdot'});

%% Task 2.2.2: friction gain sweep from q = [0, 0, 0]
exportNew('compare_kf.m', figDir, {'fig_2_2_2_kf_sweep'});
% Tstill (table) is created by compare_kf.m
writeKfTable(fullfile(tabDir, 'tab_2_2_2_kf_sweep.tex'), Tstill, qdotTol, stopTime);

%% Task 2.2.3 / 2.2.4: free motion, all controllers OFF (tau = 0)
out = runCase(mdl, visBlk, {swGC, '1'; swPD, '1'; swDD, '1'});
exportNew('plot_qs.m', figDir, {'fig_2_2_3_free_motion_q', 'fig_2_2_3_free_motion_qdot'});
exportNew('plot_xtcp_xtcpdot.m', figDir, {'fig_2_2_4_tcp_pose', 'fig_2_2_4_tcp_velocity'});

%% Task 3.2.1: gravity compensation only (both PD controllers OFF)
out = runCase(mdl, visBlk, {swGC, '0'; swPD, '1'; swDD, '1'});
exportNew('plot_qs.m', figDir, {'fig_3_2_1_grav_comp_only_q', 'fig_3_2_1_grav_comp_only_qdot'});

%% Task 3.2.2: gravity compensation + joint PD with constant Kd
out = runCase(mdl, visBlk, {swGC, '0'; swPD, '0'; swDD, '1'});
exportNew('plot_joint_pd.m', figDir, {'fig_3_2_2_joint_pd_response'});
exportNew('compare_pd_gains.m', figDir, {'fig_3_2_2_pd_comparison'});

%% Task 3.2.3: gravity compensation ON vs OFF
exportNew('compare_grav_comp.m', figDir, {'fig_3_2_3_grav_comp'});
% ss_err (3x2, [rad]) is created by compare_grav_comp.m
writeGravTable(fullfile(tabDir, 'tab_3_2_3_grav_comp.tex'), ss_err);

%% Task 3.2.4: double diagonalization for three zeta
exportNew('compare_double_diag.m', figDir, {'fig_3_2_4_double_diag_q', 'fig_3_2_4_double_diag_tau'});
% T (table) is created by compare_double_diag.m
writeDDTable(fullfile(tabDir, 'tab_3_2_4_overshoot.tex'), T);

%% Task 4.2.1 / 4.2.2: translational Cartesian impedance
exportNew('compare_cart_imp.m', figDir, {'fig_4_2_1_cart_imp'});
exportNew('compare_cart_gains.m', figDir, {'fig_4_2_2_cart_gains'});
writeTexTable(fullfile(tabDir, 'tab_4_2_2_cart_gains.tex'), Tcart, ...
    {'Set', '$K_x$ [N/m]', '$D_x$ [Ns/m]', 'Overshoot $y$ [\%]', '2\,\% settling time [s]'}, ...
    {'%s', '%g', '%g', '%.2f', '%.2f'});

%% Task 5.2.1: observer and wall (no noise)
exportNew('observer_wall.m', figDir, {'fig_5_2_1_observer_wall'});
writeTexTable(fullfile(tabDir, 'tab_5_2_1_observer_wall.tex'), Twall, ...
    {'Joint', '$\tau_{\mathrm{ext}}(t_\mathrm{end})$ [Nm]', 'Estimate $r(t_\mathrm{end})$ [Nm]'}, ...
    {'%s', '%.3f', '%.3f'});

%% Task 5.2.2 / 5.2.3: observer with measurement noise, several K_I
exportNew('compare_observer_KI.m', figDir, {'fig_5_2_3_observer_KI'});
writeObsTable(fullfile(tabDir, 'tab_5_2_3_observer_KI.tex'), Tobs);

%% Task 6.2.1 / 6.2.2: invkin.slx
exportNew('invkin_gain_sweep.m', figDir, {'fig_6_2_1_ik_gain_sweep'});
writeTexTable(fullfile(tabDir, 'tab_6_2_1_ik_gain_sweep.tex'), Tik, ...
    {'$K$', 'Newton iter.', 'Newton $\|e\|_\mathrm{end}$', 'Gradient iter.', 'Gradient $\|e\|_\mathrm{end}$'}, ...
    {'%g', '%g', '%.2e', '%g', '%.2e'});
exportNew('invkin_compare.m', figDir, {'fig_6_2_2_ik_newton', 'fig_6_2_2_ik_gradient'});
writeTexTable(fullfile(tabDir, 'tab_6_2_2_ik_result.tex'), Tik_iter(:, 1:3), ...
    {'Method', 'Initial guess', '$\|e\|$ after $n$ iterations'}, {'%s', '%s', '%.2e'});

%% Task 6.2.3: IK + joint PD in the simulation model
exportNew('ik_joint_control.m', figDir, {'fig_6_2_3_ik_joint_control'});
writeTexTable(fullfile(tabDir, 'tab_6_2_3_ik_joint_control.tex'), Tikpd, ...
    {'Target $x_d$', 'Final pose', 'Position error [m]', 'Orientation error [deg]'}, ...
    {'%s', '%s', '%.2e', '%.4f'});

%% Check
pdfs = dir(fullfile(figDir, '*.pdf'));
fprintf('\nExported %d figures to %s:\n', numel(pdfs), figDir);
fprintf('  %s\n', pdfs.name);
fprintf('Tables written to %s\n', tabDir);

%% ------------------------------------------------------------------------
function out = runCase(mdl, visBlk, switches, vars)
    % switches: {block, sw; ...}; vars (optional): {name, value; ...} overrides
    in = Simulink.SimulationInput(mdl);
    in = in.setBlockParameter(visBlk, 'Commented', 'on');
    for s = 1:size(switches, 1)
        in = in.setBlockParameter(switches{s, 1}, 'sw', switches{s, 2});
    end
    if nargin > 3
        for v = 1:size(vars, 1)
            in = in.setVariable(vars{v, 1}, vars{v, 2});
        end
    end
    out = sim(in);
end

function writeTexTable(file, T, headers, fmts)
    % Write a MATLAB table as a booktabs tabular. NaN numbers are written as "n/a".
    fid = fopen(file, 'w');
    fprintf(fid, '%% Generated by export_all_figures.m, do not edit by hand.\n');
    fprintf(fid, '\\begin{tabular}{%s}\n\\toprule\n', repmat('l', 1, numel(headers)));
    fprintf(fid, '%s \\\\\n\\midrule\n', strjoin(headers, ' & '));
    for r = 1:height(T)
        cells = cell(1, width(T));
        for c = 1:width(T)
            v = T{r, c};
            if iscell(v), v = v{1}; end
            if ischar(v) || isstring(v)
                v = char(v);
                if ~startsWith(v, '$'), v = strrep(v, '_', '\_'); end   % "$...$" is LaTeX math, keep as is
                cells{c} = ['{' v '}'];   % braces: a leading "[" would be read as \\[...]
            elseif isnan(v)
                cells{c} = 'n/a';
            else
                cells{c} = sprintf(fmts{c}, v);
            end
        end
        fprintf(fid, '%s \\\\\n', strjoin(cells, ' & '));
    end
    fprintf(fid, '\\bottomrule\n\\end{tabular}\n');
    fclose(fid);
end

function writeObsTable(file, Tobs)
    % Columns: K_I, noise std before contact (3 joints), RMS error (3 joints)
    fid = fopen(file, 'w');
    fprintf(fid, '%% Generated by export_all_figures.m, do not edit by hand.\n');
    fprintf(fid, '\\begin{tabular}{rrrrrrr}\n\\toprule\n');
    fprintf(fid, ' & \\multicolumn{3}{c}{Noise std. [Nm]} & \\multicolumn{3}{c}{RMS error [Nm]} \\\\\n');
    fprintf(fid, '\\cmidrule(lr){2-4}\\cmidrule(lr){5-7}\n');
    fprintf(fid, '$K_I$ [1/s] & Joint 1 & Joint 2 & Joint 3 & Joint 1 & Joint 2 & Joint 3 \\\\\n\\midrule\n');
    for r = 1:height(Tobs)
        s = Tobs{r, 2}; e = Tobs{r, 3};
        fprintf(fid, '%g & %.3f & %.3f & %.3f & %.3f & %.3f & %.3f \\\\\n', Tobs{r, 1}, s, e);
    end
    fprintf(fid, '\\bottomrule\n\\end{tabular}\n');
    fclose(fid);
end

function writeKfTable(file, Tstill, qdotTol, stopTime)
    fid = fopen(file, 'w');
    fprintf(fid, '%% Generated by export_all_figures.m, do not edit by hand.\n');
    fprintf(fid, '\\begin{tabular}{rr}\n\\toprule\n');
    fprintf(fid, '$K_F$ [Nms/rad] & Time to standstill [s] \\\\\n\\midrule\n');
    for r = 1:height(Tstill)
        if isnan(Tstill.Standstill_s(r))
            fprintf(fid, '%g & $> %g$ \\\\\n', Tstill.KF(r), stopTime);
        else
            fprintf(fid, '%g & %.2f \\\\\n', Tstill.KF(r), Tstill.Standstill_s(r));
        end
    end
    fprintf(fid, '\\bottomrule\n\\end{tabular}\n');
    fprintf(fid, '%% Standstill: last time with ||qdot|| > %.2f rad/s.\n', qdotTol);
    fclose(fid);
end

function exportNew(script, figDir, names)
    % Run a plotting script in the base workspace (where out, Kp, ... live),
    % then export the figures it created (in creation order).
    before = findall(0, 'Type', 'figure');
    evalin('base', sprintf('run(''%s'');', script));
    drawnow;
    newFigs = setdiff(findall(0, 'Type', 'figure'), before);
    [~, order] = sort([newFigs.Number]);
    newFigs = newFigs(order);
    if numel(newFigs) ~= numel(names)
        error('Expected %d new figure(s), got %d.', numel(names), numel(newFigs));
    end
    for k = 1:numel(newFigs)
        ax = findall(newFigs(k), 'Type', 'axes');
        for a = 1:numel(ax), ax(a).Toolbar.Visible = 'off'; end   % keep toolbar out of the PDF
        drawnow;
        f = fullfile(figDir, [names{k} '.pdf']);
        exportgraphics(newFigs(k), f, 'ContentType', 'vector', 'BackgroundColor', 'white');
    end
end

function writeGravTable(file, ss_err)
    ss_err(abs(ss_err) < 5e-5) = 0;   % avoid "-0.0000" in the table
    fid = fopen(file, 'w');
    fprintf(fid, '%% Generated by export_all_figures.m, do not edit by hand.\n');
    fprintf(fid, '\\begin{tabular}{lrrr}\n\\toprule\n');
    fprintf(fid, 'Joint & $\\tilde{q}_{\\mathrm{ss}}$ GC on [rad] & $\\tilde{q}_{\\mathrm{ss}}$ GC off [rad] & $\\tilde{q}_{\\mathrm{ss}}$ GC off [deg] \\\\\n\\midrule\n');
    for i = 1:3
        fprintf(fid, '%d & %.4f & %.4f & %.2f \\\\\n', i, ss_err(i, 1), ss_err(i, 2), rad2deg(ss_err(i, 2)));
    end
    fprintf(fid, '\\bottomrule\n\\end{tabular}\n');
    fclose(fid);
end

function writeDDTable(file, T)
    T.SSError_deg(abs(T.SSError_deg) < 5e-4) = 0;   % avoid "-0.000" in the table
    fid = fopen(file, 'w');
    fprintf(fid, '%% Generated by export_all_figures.m, do not edit by hand.\n');
    fprintf(fid, '\\begin{tabular}{rlrrrrr}\n\\toprule\n');
    fprintf(fid, '$\\zeta$ & Joint & $q_0$ [deg] & $q_d$ [deg] & $q(t_\\mathrm{end})$ [deg] & $\\tilde{q}_{\\mathrm{ss}}$ [deg] & Overshoot [\\%%] \\\\\n\\midrule\n');
    for r = 1:height(T)
        if r > 1 && T.zeta(r) ~= T.zeta(r - 1), fprintf(fid, '\\midrule\n'); end
        fprintf(fid, '%.1f & %s & %.2f & %.2f & %.2f & %.3f & %.2f \\\\\n', T.zeta(r), T.Joint{r}, ...
            T.Initial_deg(r), T.Target_deg(r), T.Final_deg(r), T.SSError_deg(r), T.Overshoot_pct(r));
    end
    fprintf(fid, '\\bottomrule\n\\end{tabular}\n');
    fclose(fid);
end
