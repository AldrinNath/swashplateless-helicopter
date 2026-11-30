function d = plot_yaw_log(file, savePng, P)
%PLOT_YAW_LOG  Plot every yaw-related signal of a heli_bringup SD log.
%
%   plot_yaw_log                          % newest LOG*.CSV in Downloads
%   plot_yaw_log('C:\Users\Snart\Downloads\LOG011.CSV')
%   plot_yaw_log(file, true)              % also save PNGs next to the log
%   plot_yaw_log(file, false, P)          % P = struct of firmware params (FF line)
%
%   Figure 1  yaw time history (RPM, heading, rate, tail command, PID terms,
%             rotor acceleration, modes) - shaded where the yaw loop is OFF
%             and where the tail command hits its limits
%   Figure 2  tail command vs main RPM (what the tail actually needed)
%   Figure 3  cyclic / attitude around lift-off
%
%   Returns the log as a table (plus derived columns).

if nargin < 1 || isempty(file)
    dl = fullfile(getenv('USERPROFILE'), 'Downloads');
    f = dir(fullfile(dl, 'LOG*.CSV'));
    if isempty(f), error('no LOG*.CSV in %s', dl); end
    [~, i] = max([f.datenum]);
    file = fullfile(dl, f(i).name);
end
if nargin < 2, savePng = false; end
if nargin < 3, P = struct(); end
P = setDefault(P, 'yawFFk', 0.16985);
P = setDefault(P, 'yawFF0', 48);
P = setDefault(P, 'tailMax', 600);

d = readtable(file);
[~, name] = fileparts(file);
t = (d.ms - d.ms(1)) / 1000;
d.t = t;
d.rpmAbs = abs(d.rpm);
d.yawU = rad2deg(unwrap(deg2rad(d.yaw)));        % continuous heading
d.yspU = rad2deg(unwrap(deg2rad(d.ysp)));
d.ffStatic = P.yawFF0 + P.yawFFk * d.rpmAbs;
d.ffStatic(d.rpmAbs < 50) = 0;

loopOff = d.yact < 0.5 & d.rpmAbs > 300;          % rotor turning, yaw loop not running
satHi = d.tailc >= P.tailMax - 1;
satLo = d.tailc > 0 & d.tailc <= 49;
% the tail can switch every sample: average over ~0.3 s = what the tail motor
% (lag ~0.1 s) actually follows; shade only where saturation lasts > 0.2 s
nAvg = max(1, round(0.3 / median(diff(t))));
d.tailAvg = movmean(d.tailc, nAvg);
d.yffAvg = movmean(d.yff, nAvg);
nSat = max(1, round(0.2 / median(diff(t))));
satHiLong = movmean(double(satHi), nSat) > 0.8;
satLoLong = movmean(double(satLo), nSat) > 0.8;

% ------------------------------------------------------------ summary
spin = d.rpmAbs > 300;
fprintf('\n=== %s  (%.1f s, %d rows, %.0f Hz) ===\n', name, t(end), height(d), 1 / median(diff(t)));
fprintf('yaw mode in flight     : %s   (0 open loop, 1 rate, 2 heading hold)\n', mat2str(unique(d.ymode(spin))'));
fprintf('yaw loop active        : %5.1f %% of the time the rotor turns\n', 100 * mean(d.yact(spin) > 0.5));
fprintf('tail at tailMax (%4.0f) : %5.1f %%\n', P.tailMax, 100 * mean(satHi(spin)));
fprintf('tail at minimum (48)   : %5.1f %%\n', 100 * mean(satLo(spin)));
fprintf('|yaw rate| mean / max  : %5.1f / %5.1f deg/s\n', mean(abs(d.r(spin))), max(abs(d.r(spin))));
fprintf('dRPM/dt (wdot) std     : %5.0f rpm/s   (noise if RPM is steady)\n', std(d.wdot(spin)));
fprintf('feed-forward std       : %5.0f DShot   vs static line std %5.0f\n', std(d.yff(spin)), std(d.ffStatic(spin)));
fprintf('heading change         : %+.0f deg over the flight\n', d.yawU(end) - d.yawU(find(spin, 1)));

% ------------------------------------------------------------ figure 1: yaw history
f1 = figure('Name', [name ' - yaw'], 'Color', 'w', 'Position', [40 40 1400 950]);
tl = tiledlayout(f1, 7, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('%s - yaw   (grey = yaw loop OFF, red / blue = tail stuck at tailMax %d / 48 for > 0.2 s)', name, P.tailMax), ...
    'Interpreter', 'none');
ax = gobjects(7, 1);

ax(1) = nexttile(tl); hold on
plot(t, d.rpmAbs, 'k', t, d.rpmsp, 'b--', t, d.rpmtg, 'c:', 'LineWidth', 1);
yyaxis right; plot(t, d.thr * 100, 'Color', [0.85 0.4 0]); ylabel('throttle %');
yyaxis left; ylabel('rpm'); legend('rpm', 'gov setpoint', 'gov target', 'throttle', 'Location', 'northwest');

ax(2) = nexttile(tl); hold on
plot(t, d.yawU, 'k', t, d.yspU, 'b--', 'LineWidth', 1); ylabel('heading (deg)');
legend('heading (unwrapped)', 'setpoint', 'Location', 'northwest');

ax(3) = nexttile(tl); hold on
plot(t, d.r, 'Color', [0.75 0.75 0.75]); plot(t, movmean(d.r, nAvg), 'k', 'LineWidth', 1.5);
plot(t, d.rsp, 'b--', 'LineWidth', 1);
yline(0, ':'); ylabel('yaw rate (deg/s)');
legend('r raw (gyro)', 'r 0.3 s mean', 'rate setpoint', 'Location', 'northwest');

ax(4) = nexttile(tl); hold on
% raw samples faint underneath, 0.3 s averages bold on top
plot(t, d.yff, 'Color', [1 0 1 0.12], 'LineWidth', 0.5);
plot(t, d.tailc, 'Color', [0 0 0 0.15], 'LineWidth', 0.5);
plot(t, d.yffAvg, 'm', 'LineWidth', 1.5);
plot(t, d.tailAvg, 'k', 'LineWidth', 2);
plot(t, d.ffStatic, 'g--', 'LineWidth', 1.5);
yline(P.tailMax, 'r:', 'LineWidth', 1.2); ylabel('tail DShot');
ylim([0 max(P.tailMax * 1.6, 200)]);
legend('feed-forward raw', 'tail cmd raw', 'feed-forward (0.3 s mean)', 'tail cmd (0.3 s mean, after tailMax)', ...
    'static FF line', 'tailMax', 'Location', 'northwest', 'NumColumns', 2);

ax(5) = nexttile(tl); hold on
plot(t, d.yp, t, d.yi, t, d.yd, 'LineWidth', 1); yline(0, ':'); ylabel('PID (DShot)');
legend('P', 'I', 'D', 'Location', 'northwest');

ax(6) = nexttile(tl); hold on
plot(t, d.wdot, 'k'); ylabel('dRPM/dt (rpm/s)');
yyaxis right; plot(t, d.ysc, 'Color', [0.85 0.4 0], 'LineWidth', 1); ylabel('gain scale');
yyaxis left; legend('wdot', 'gain scale', 'Location', 'northwest');

ax(7) = nexttile(tl); hold on
stairs(t, d.ymode, 'b', 'LineWidth', 1.2); stairs(t, d.yact + 0.05, 'g', 'LineWidth', 1.2);
stairs(t, d.state, 'k'); plot(t, (d.ch4 - 1500) / 500, 'm');
ylabel('mode'); xlabel('time (s)');
legend('ymode', 'yact', 'state', 'yaw stick (-1..1)', 'Location', 'northwest');

for k = 1:7
    shade(ax(k), t, loopOff, [0.6 0.6 0.6]);
    shade(ax(k), t, satHiLong, [1 0.3 0.3]);
    shade(ax(k), t, satLoLong, [0.3 0.5 1]);
    grid(ax(k), 'on');
end
linkaxes(ax, 'x'); xlim(ax(1), [t(1) t(end)]);

% ------------------------------------------------------------ figure 2: tail vs rpm
f2 = figure('Name', [name ' - tail vs rpm'], 'Color', 'w', 'Position', [80 80 900 600]);
m = spin & d.tailc > 0;
scatter(d.rpmAbs(m), d.tailc(m), 6, d.r(m), 'filled'); hold on
cb = colorbar; cb.Label.String = 'yaw rate r (deg/s)  (+ = nose right)';
colormap(f2, turbo); clim([-150 150]);
rr = linspace(0, max(d.rpmAbs) * 1.05, 50);
plot(rr, P.yawFF0 + P.yawFFk * rr, 'k--', 'LineWidth', 1.5);
% where the heli was NOT turning, the tail command is what cancels the torque
calm = m & abs(d.rf) < 15 & ~satHi & ~satLo;
if nnz(calm) > 20
    c = polyfit(d.rpmAbs(calm), d.tailc(calm), 1);
    plot(rr, polyval(c, rr), 'r', 'LineWidth', 1.5);
    lg = {'samples', sprintf('firmware FF  %.3f*rpm%+.0f', P.yawFFk, P.yawFF0), ...
          sprintf('fit (|r|<15)  %.3f*rpm%+.0f', c(1), c(2))};
else
    lg = {'samples', sprintf('firmware FF  %.3f*rpm%+.0f', P.yawFFk, P.yawFF0)};
end
yline(P.tailMax, 'r:'); lg{end + 1} = 'tailMax';
xlabel('main rpm'); ylabel('tail DShot'); grid on; legend(lg, 'Location', 'northwest');
title('Tail command vs main RPM (colour = yaw rate)');

% ------------------------------------------------------------ figure 3: cyclic around lift-off
f3 = figure('Name', [name ' - cyclic'], 'Color', 'w', 'Position', [120 120 1200 600]);
tl3 = tiledlayout(f3, 3, 1, 'TileSpacing', 'compact');
title(tl3, 'Cyclic / attitude (integrator wind-up on the ground shows as large cycr/cycp at ~0 deg)');
b1 = nexttile(tl3); plot(t, d.roll, t, d.pitch, t, d.rollsp, '--', t, d.pitchsp, '--'); ylabel('deg');
legend('roll', 'pitch', 'roll sp', 'pitch sp'); grid on
b2 = nexttile(tl3); plot(t, d.cycr, t, d.cycp); ylabel('cyclic (DShot)'); legend('roll cmd', 'pitch cmd'); grid on
b3 = nexttile(tl3); plot(t, d.mainc, t, d.govo); ylabel('main DShot'); legend('main cmd (with cyclic)', 'governor');
xlabel('time (s)'); grid on
linkaxes([b1 b2 b3], 'x');

if savePng
    folder = fileparts(file);
    exportgraphics(f1, fullfile(folder, [name '_yaw.png']), 'Resolution', 110);
    exportgraphics(f2, fullfile(folder, [name '_tail_vs_rpm.png']), 'Resolution', 110);
    exportgraphics(f3, fullfile(folder, [name '_cyclic.png']), 'Resolution', 110);
    fprintf('PNGs saved in %s\n', folder);
end
end

% ---------------------------------------------------------------- helpers
function P = setDefault(P, k, v)
if ~isfield(P, k), P.(k) = v; end
end

function shade(ax, t, mask, col)
% translucent bands where mask is true
if ~any(mask), return; end
mask = mask(:)';
e = diff([0 mask 0]);
s = find(e == 1); f = find(e == -1) - 1;
yl = ylim(ax);
for k = 1:numel(s)
    patch(ax, [t(s(k)) t(f(k)) t(f(k)) t(s(k))], [yl(1) yl(1) yl(2) yl(2)], col, ...
        'FaceAlpha', 0.12, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
ylim(ax, yl);
end
