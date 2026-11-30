% Figure for the report: open-loop amplitude steps on the pitch bench (LOG107) and model fit
addpath('C:\Users\Snart\Documents\heli_project\matlab');
R = cyclic_rpm_model({'C:\Users\Snart\Downloads\LOG107.CSV'}, 'Design', false, 'Plot', false, 'Gains', [3.14 22 69 0]);
f = figure('Color', 'w', 'Position', [50 50 900 620]);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
for M = R.models
    r = R.runs(strcmp({R.runs.name}, M.runNames{1}));
    ax = nexttile(tl); hold(ax, 'on');
    yyaxis(ax, 'right');
    stairs(ax, r.t, r.u, 'Color', [0.55 0.7 1], 'LineWidth', 1.0);
    ylabel(ax, 'cyclic amplitude'); ylim(ax, [-1.6 1.6] * max(abs(r.u)));
    ax.YColor = [0.3 0.45 0.85];
    yyaxis(ax, 'left');
    plot(ax, r.t, movmean(r.th, r.smoothN), 'k', 'LineWidth', 1.2);
    plot(ax, r.t, M.sim{1}, 'r--', 'LineWidth', 1.4);
    ylabel(ax, 'pitch angle (deg)'); ax.YColor = 'k';
    grid(ax, 'on'); xlim(ax, [0 r.t(end)]);
    title(ax, sprintf('%.0f rpm: b = %.2f deg/s^2 per unit, dead zone %.0f, f_n = %.2f Hz, fit %.0f %%', ...
        M.rpm, M.b, M.dz, M.fn, M.fit(1)), 'FontWeight', 'normal');
    legend(ax, {'measured pitch', 'model', 'amplitude'}, 'Location', 'northwest');
end
xlabel(ax, 'time (s)');
exportgraphics(f, 'C:\Users\Snart\Documents\heli_project\report\fig_olsteps.png', 'Resolution', 200);
