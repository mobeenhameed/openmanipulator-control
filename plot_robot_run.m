function plot_robot_run(src)
% PLOT_ROBOT_RUN  make the report plots from a saved run.

here = fileparts(mfilename('fullpath'));
if isnumeric(src)
    folder = fullfile(here, sprintf('robot_output_task%d', src));
    d = dir(fullfile(folder, sprintf('task%d_robot_*.mat', src)));
    if isempty(d), error('No saved runs in %s', folder); end
    isDry = false(1, numel(d));
    for i = 1:numel(d), isDry(i) = ~isempty(strfind(d(i).name, 'dryrun')); end %#ok<STREMP>
    if any(~isDry), d = d(~isDry); end          % prefer real robot runs
    [~, i] = max([d.datenum]);
    file = fullfile(folder, d(i).name);
else
    file = src;
end
R = load(file);
S = R.sim;
[outDir, base] = fileparts(file);
if isempty(outDir), outDir = pwd; end
tag  = regexprep(base, '^task\d_robot_', '');
name = sprintf('Task %d', R.task);
pfx  = sprintf('task%d_%s_', R.task, tag);
fprintf('Plotting %s\n', file);

cR = [0.00 0.45 0.74];   % robot measured
cC = [0.47 0.67 0.19];   % robot commanded
cS = [0.85 0.33 0.10];   % simulation

%% 1) joint angles
[f, tl] = newFig([name ': joint angles'], 2, 2);
for i = 1:4
    ax = nexttile(tl);
    plot(ax, R.t, R.q_meas(i,:), '-', 'Color', cR); hold(ax, 'on');
    plot(ax, S.t, S.q(i,:), '--', 'Color', cS);
    grid(ax, 'on'); xlabel(ax, 'Time (s)'); ylabel(ax, sprintf('q_%d (rad)', i));
    if i == 1, topLegend(ax, {'Robot (measured)', 'Simulation'}); end
end
savePng(f, outDir, [pfx '01_joint_angles.png']);

%% 2) joint velocities
[f, tl] = newFig([name ': joint velocities'], 2, 2);
for i = 1:4
    ax = nexttile(tl);
    plot(ax, R.t, R.qdot_meas(i,:), '-', 'Color', cR); hold(ax, 'on');
    stairs(ax, R.t, R.qdot_cmd(i,:), '-', 'Color', cC, 'LineWidth', 1.0);
    plot(ax, S.t, S.qdot(i,:), '--', 'Color', cS);
    grid(ax, 'on'); xlabel(ax, 'Time (s)'); ylabel(ax, sprintf('dq_%d/dt (rad/s)', i));
    if i == 1, topLegend(ax, {'Robot measured', 'Robot commanded', 'Simulation'}); end
end
savePng(f, outDir, [pfx '02_joint_velocities.png']);

%% 3) end-effector position
[f, tl] = newFig([name ': end-effector position'], 3, 1);
lbl = {'p_x (m)', 'p_y (m)', 'p_z (m)'};
for i = 1:3
    ax = nexttile(tl);
    plot(ax, R.t, R.p_meas(i,:), '-', 'Color', cR); hold(ax, 'on');
    plot(ax, S.t, S.p(i,:), '--', 'Color', cS);
    plot(ax, [0 max(S.t(end), R.t(end))], R.cfg.pd(i) * [1 1], 'k:', 'LineWidth', 1.2);
    grid(ax, 'on'); ylabel(ax, lbl{i});
    if i == 1, topLegend(ax, {'Robot (from measured q)', 'Simulation', 'Desired'}); end
    if i == 3, xlabel(ax, 'Time (s)'); end
end
savePng(f, outDir, [pfx '03_cartesian_position.png']);

%% 4) position error norm
[f, tl] = newFig([name ': position error norm'], 1, 1);
ax = nexttile(tl);
semilogy(ax, R.t, max(R.e_norm, 1e-6), '-', 'Color', cR); hold(ax, 'on');
semilogy(ax, S.t, max(S.e_norm, 1e-6), '--', 'Color', cS);
grid(ax, 'on'); xlabel(ax, 'Time (s)'); ylabel(ax, '||e|| (m)');
topLegend(ax, {'Robot', 'Simulation'});
savePng(f, outDir, [pfx '04_position_error.png']);

%% 5) translational manipulability
[f, tl] = newFig([name ': translational manipulability'], 1, 1);
ax = nexttile(tl);
plot(ax, R.t, R.mt, '-', 'Color', cR); hold(ax, 'on');
plot(ax, S.t, S.mt, '--', 'Color', cS);
grid(ax, 'on'); xlabel(ax, 'Time (s)'); ylabel(ax, 'm_t (m^3)');
topLegend(ax, {'Robot', 'Simulation'});
savePng(f, outDir, [pfx '05_manipulability.png']);

%% 6) achieved sample time
[f, tl] = newFig([name ': achieved sample time'], 1, 1);
ax = nexttile(tl);
plot(ax, R.t, 1e3 * R.dt_actual, '.', 'Color', cR, 'MarkerSize', 10); hold(ax, 'on');
plot(ax, [0 R.t(end)], 1e3 * R.cfg.dt * [1 1], 'k--', 'LineWidth', 1.2);
grid(ax, 'on'); xlabel(ax, 'Time (s)'); ylabel(ax, 'Sample time (ms)');
topLegend(ax, {'Achieved', 'Nominal'});
savePng(f, outDir, [pfx '06_sample_time.png']);

fprintf('Plots saved in %s\n', outDir);
end


%% ---------------------------------------------------------------------
function [f, tl] = newFig(ttl, rows, cols)
f = figure('Name', ttl, 'Units', 'normalized', 'Position', [0.15 0.10 0.55 0.72]);
try
    theme(f, 'light');            % R2025a and newer
catch
    set(f, 'Color', 'w');
end
set(f, 'DefaultAxesFontSize', 12, 'DefaultLineLineWidth', 1.6);
tl = tiledlayout(f, rows, cols, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, ttl, 'FontWeight', 'bold');
end

function topLegend(ax, entries)
lg = legend(ax, entries, 'Orientation', 'horizontal');
try
    lg.Layout.Tile = 'north';
catch
    set(lg, 'Location', 'northoutside');
end
end

function savePng(f, outDir, fileName)
drawnow;
exportgraphics(f, fullfile(outDir, fileName), 'Resolution', 200);
end
