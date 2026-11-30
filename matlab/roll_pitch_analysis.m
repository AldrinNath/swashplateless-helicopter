function R = roll_pitch_analysis(file, win, savePng)
%ROLL_PITCH_ANALYSIS  Roll / pitch oscillations vs throttle, sticks and cyclic.
%
%   R = roll_pitch_analysis('C:\Users\Snart\Downloads\LOG021.CSV', [13 30.5], true)
%
% Figure 1: throttle/RPM, roll + setpoint, pitch + setpoint, cyclic commands and
%           motor headroom, all on one time axis.
% Figure 2: roll-vs-pitch trajectory (a circle = coupled wobble), spectrum,
%           and the cyclic -> rate coupling identified from the flight.

if nargin < 1 || isempty(file), file = 'C:\Users\Snart\Downloads\LOG021.CSV'; end
if nargin < 2 || isempty(win), win = [13 30.5]; end
if nargin < 3, savePng = false; end

d = readtable(file);
[folder, name] = fileparts(file);
t = (d.ms - d.ms(1)) / 1000;
dt = median(diff(t));
m = t >= win(1) & t <= win(2);
sm = @(x, s) movmean(x, max(1, round(s / dt)));
amp = hypot(d.cycr, d.cycp);
head = min(2047 - d.govo, d.govo - 48);

% ---------------------------------------------------------------- numbers
y1 = d.roll(m) - mean(d.roll(m)); y2 = d.pitch(m) - mean(d.pitch(m));
[fr, Pr] = spec(y1, dt); [~, Pp] = spec(y2, dt);
[~, i1] = max(Pr .* (fr > 0.1)); [~, i2] = max(Pp .* (fr > 0.1));
lags = 0:round(1.5 / dt);
cc = arrayfun(@(k) corr(y1(1:end - k), y2(1 + k:end)), lags);
[ccMax, kMax] = max(abs(cc));

% control coupling  [p_dot q_dot] = B*[cycr cycp] + damping (closed-loop data: indicative only)
p = sm(d.p, 0.06); q = sm(d.q, 0.06); pd = gradient(p, dt); qd = gradient(q, dt);
cr = sm(d.cycr, 0.06); cp = sm(d.cycp, 0.06);
L = round(0.05 / dt); idx = find(m); idx = idx(idx + L <= numel(t));
X = [cr(idx), cp(idx), p(idx + L), q(idx + L), ones(numel(idx), 1)];
bP = X \ pd(idx + L); bQ = X \ qd(idx + L);
B = [bP(1) bP(2); bQ(1) bQ(2)];
angR = atan2d(B(2, 1), B(1, 1)); angP = atan2d(-B(1, 2), B(2, 2));

R = struct('roll_mean', mean(d.roll(m)), 'pitch_mean', mean(d.pitch(m)), ...
    'roll_sp_mean', mean(d.rollsp(m)), 'pitch_sp_mean', mean(d.pitchsp(m)), ...
    'roll_std', std(d.roll(m)), 'pitch_std', std(d.pitch(m)), 'f_roll', fr(i1), 'f_pitch', fr(i2), ...
    'pitch_lag_s', lags(kMax) * dt, 'roll_pitch_corr', cc(kMax), 'B', B, ...
    'roll_cmd_angle', angR, 'pitch_cmd_angle', angP, ...
    'corr_thr_tilt', corr(d.thr(m), hypot(d.roll(m), d.pitch(m))));

fprintf('\n=== %s  roll/pitch, %.1f-%.1f s ===\n', name, win);
fprintf('roll : mean %+5.1f deg (stick sp mean %+5.1f), std %4.1f, peak %5.1f deg, dominant %.2f Hz\n', ...
    R.roll_mean, R.roll_sp_mean, R.roll_std, max(abs(d.roll(m))), R.f_roll);
fprintf('pitch: mean %+5.1f deg (stick sp mean %+5.1f), std %4.1f, peak %5.1f deg, dominant %.2f Hz\n', ...
    R.pitch_mean, R.pitch_sp_mean, R.pitch_std, max(abs(d.pitch(m))), R.f_pitch);
fprintf('pitch follows roll %.2f s later (corr %+.2f) -> %.0f deg phase at %.2f Hz\n', ...
    R.pitch_lag_s, R.roll_pitch_corr, 360 * R.pitch_lag_s * R.f_roll, R.f_roll);
fprintf('throttle vs tilt correlation %.2f   (|r| < 0.4: throttle is NOT the main driver)\n', R.corr_thr_tilt);
fprintf('cyclic amplitude mean %.0f, max %.0f DShot; motor headroom min %.0f; main at 2047 %.1f %% of the time\n', ...
    mean(amp(m)), max(amp(m)), min(head(m)), 100 * mean(d.mainc(m) >= 2046));
fprintf('control direction: roll cmd -> %+.0f deg off roll axis, pitch cmd -> %+.0f deg off pitch axis\n', angR, angP);

% ---------------------------------------------------------------- figure 1: time history
f1 = figure('Name', [name ' roll/pitch'], 'Color', 'w', 'Position', [30 30 1400 950]);
tl = tiledlayout(f1, 5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('%s: roll / pitch vs throttle  (roll %.2f Hz, pitch lags roll %.2f s)', name, R.f_roll, R.pitch_lag_s), ...
    'Interpreter', 'none');
ax = gobjects(5, 1);
ax(1) = nexttile(tl); hold on
yyaxis left; plot(t, d.thr * 100, 'Color', [0.85 0.4 0], 'LineWidth', 1.5); ylabel('throttle %');
yyaxis right; plot(t, abs(d.rpm), 'k', 'LineWidth', 1); ylabel('rpm');
legend('throttle stick', 'main rpm', 'Location', 'northwest');
ax(2) = nexttile(tl); hold on
plot(t, d.rollsp, 'b--', t, d.roll, 'k', 'LineWidth', 1.2); yline(0, ':');
ylabel('roll (deg)'); legend('roll setpoint (stick)', 'roll', 'Location', 'northwest');
ax(3) = nexttile(tl); hold on
plot(t, d.pitchsp, 'b--', t, d.pitch, 'k', 'LineWidth', 1.2); yline(0, ':');
ylabel('pitch (deg)'); legend('pitch setpoint (stick)', 'pitch', 'Location', 'northwest');
ax(4) = nexttile(tl); hold on
plot(t, sm(d.cycr, 0.1), t, sm(d.cycp, 0.1), 'LineWidth', 1.1); plot(t, sm(amp, 0.1), 'k', 'LineWidth', 1.2);
ylabel('cyclic (DShot)'); legend('roll cmd', 'pitch cmd', 'amplitude', 'Location', 'northwest');
ax(5) = nexttile(tl); hold on
plot(t, d.govo, 'k', 'LineWidth', 1.2); plot(t, d.govo + amp, 'r:', t, d.govo - amp, 'r:');
yline(2047, 'r-', 'DShot max'); yline(48, 'r-');
ylabel('main DShot'); xlabel('time (s)'); legend('governor base', 'base +- cyclic', 'Location', 'northwest');
for k = 1:5, grid(ax(k), 'on'); xregion(ax(k), win(1), win(2), 'FaceColor', [0.3 0.5 1], 'FaceAlpha', 0.05, 'HandleVisibility', 'off'); end
linkaxes(ax, 'x'); xlim(ax(1), [win(1) - 3, win(2) + 2]);

% ---------------------------------------------------------------- figure 2: coupling
f2 = figure('Name', [name ' coupling'], 'Color', 'w', 'Position', [60 60 1400 520]);
tl2 = tiledlayout(f2, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl2, 'Is it one coupled wobble or two separate axes?');
nexttile(tl2); hold on
scatter(d.roll(m), d.pitch(m), 6, t(m), 'filled'); colormap(turbo); cb = colorbar; cb.Label.String = 'time (s)';
plot(R.roll_mean, R.pitch_mean, 'k+', 'MarkerSize', 14, 'LineWidth', 2);
axis equal; grid on; xlabel('roll (deg)'); ylabel('pitch (deg)');
title('attitude trajectory (loops = coupled roll-pitch wobble)');
nexttile(tl2); hold on
plot(fr, Pr / max(Pr), 'b', fr, Pp / max(Pp), 'r', 'LineWidth', 1.3);
xlim([0 5]); grid on; xlabel('Hz'); ylabel('relative power');
legend(sprintf('roll (peak %.2f Hz)', R.f_roll), sprintf('pitch (peak %.2f Hz)', R.f_pitch));
title('spectrum');
nexttile(tl2); hold on
quiver(0, 0, B(1, 1), B(2, 1), 0, 'b', 'LineWidth', 2.5, 'MaxHeadSize', 0.4);
quiver(0, 0, B(1, 2), B(2, 2), 0, 'r', 'LineWidth', 2.5, 'MaxHeadSize', 0.4);
plot([0 0.2], [0 0], 'b:', [0 0], [0 0.2], 'r:');
axis equal; grid on; xlabel('roll acceleration'); ylabel('pitch acceleration');
legend(sprintf('roll cmd -> %+.0f deg off', angR), sprintf('pitch cmd -> %+.0f deg off', angP), ...
    'ideal roll', 'ideal pitch', 'Location', 'southeast');
title('what each cyclic command actually moves');

if savePng
    exportgraphics(f1, fullfile(folder, [name '_rollpitch.png']), 'Resolution', 110);
    exportgraphics(f2, fullfile(folder, [name '_coupling.png']), 'Resolution', 110);
end
end

function [f, P] = spec(y, dt)
n = numel(y);
w = 0.5 - 0.5 * cos(2 * pi * (0:n - 1)' / (n - 1));
Y = fft(y(:) .* w);
P = abs(Y(1:floor(n / 2) + 1)).^2;
f = (0:floor(n / 2))' / (n * dt);
end
