function H = hover_rpm(file, win, savePng, mass_g)
%HOVER_RPM  Hover RPM from rotor RPM vs the IMU's vertical (shaft) axis.
%
%   H = hover_rpm('C:\Users\Snart\Downloads\LOG021.CSV')            % auto window
%   H = hover_rpm(file, [18.6 30.5], true)                           % free-flight window, save PNG
%
% Physics: an accelerometer does not feel gravity, only real forces. Along the
% rotor shaft it reads
%
%     -az = (rotor thrust + ground / tether force) / weight      [g]
%
%   on the ground (or tethered, or held) it is stuck at 1.0 g whatever the RPM;
%   in FREE flight there is no other force, so -az = thrust/weight = (W/W_hover)^2.
%   Fitting that law to the airborne samples gives W_hover directly
%   (= the RPM at which -az would read exactly 1 g), and K_T = m*g / W_hover^2.

if nargin < 1 || isempty(file), file = 'C:\Users\Snart\Downloads\LOG021.CSV'; end
if nargin < 2, win = []; end
if nargin < 3, savePng = false; end
if nargin < 4, mass_g = 610; end

d = readtable(file);
[folder, name] = fileparts(file);
t = (d.ms - d.ms(1)) / 1000;
dt = median(diff(t));
n = max(1, round(0.25 / dt));
W = movmean(abs(d.rpm), n);
fz = movmean(-d.az, n);                       % thrust / weight along the shaft (g)
tilt = movmean(sqrt(d.roll.^2 + d.pitch.^2), n);

% lift-off: first time the attitude moves > 1 deg from its on-ground value with the rotor up
spun = find(W > 1500, 1);
tilt0 = median(tilt(max(1, spun - round(1 / dt)):spun));
lo = find(W > 1500 & abs(tilt - tilt0) > 1 & (1:numel(t))' > spun, 1);
cut = find(d.thr < 0.03 & (1:numel(t))' > lo, 1);
if isempty(cut), cut = numel(t); end
if isempty(win), win = [t(lo) + 0.3, t(cut) - 0.3]; end
m = t >= win(1) & t <= win(2) & W > 1000;

% free-flight law  -az = c * (W/1000)^2   (no offset), and a free line for comparison
x = (W(m) / 1000).^2; y = fz(m);
c = (x' * y) / (x' * x);
Wh = 1000 / sqrt(c);
p = polyfit(x, y, 1);
r2 = 1 - sum((y - c * x).^2) / sum((y - mean(y)).^2);
kt = mass_g / 1000 * 9.81 / Wh^2;

H = struct('hover_rpm', Wh, 'liftoff_t', t(lo), 'liftoff_rpm', W(lo), 'K_T', kt, 'R2', r2, ...
    'window', win, 'line_slope', p(1), 'line_offset', p(2));

fprintf('\n=== %s ===\n', name);
fprintf('lift-off (attitude starts moving)   : t = %.1f s at %.0f rpm\n', t(lo), W(lo));
fprintf('fit window                          : %.1f - %.1f s, rpm %.0f-%.0f\n', win, min(W(m)), max(W(m)));
fprintf('-az = (rpm / %.0f)^2                : HOVER RPM = %.0f   (R2 %.2f)\n', Wh, Wh, r2);
fprintf('free line check: -az = %.3f*(krpm)^2 %+.3f  (offset ~0 => truly free flight)\n', p(1), p(2));
fprintf('K_T = %.3g N/rpm^2 at %.0f g   (pre-flight model 8.61e-07)\n', kt, mass_g);
fprintf('mean rpm / mean -az in the window   : %.0f rpm / %.3f g\n', mean(W(m)), mean(y));

% ---------------------------------------------------------------- plots
f = figure('Name', [name ' - hover rpm'], 'Color', 'w', 'Position', [40 40 1350 850]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('%s: hover at %.0f rpm  (lift-off at %.0f rpm, K_T = %.2e N/rpm^2)', name, Wh, W(lo), kt), ...
    'Interpreter', 'none');

ax1 = nexttile(tl, [1 2]); hold on
yyaxis left
plot(t, abs(d.rpm), 'Color', [0.8 0.8 0.8]); plot(t, W, 'k-', 'LineWidth', 1.5);
yline(Wh, 'b--', sprintf('hover %.0f', Wh), 'LineWidth', 1.2);
ylabel('main rpm'); ylim([0 max(W) * 1.15]);
yyaxis right
plot(t, fz, '-', 'Color', [0.85 0.33 0.1], 'LineWidth', 1.5);
yline(1, ':', '1 g', 'Color', [0.85 0.33 0.1]);
ylabel('-az  thrust/weight (g)'); ylim([0.6 1.4]);
xline(t(lo), 'g-', 'lift-off', 'LineWidth', 1.2);
xregion(win(1), win(2), 'FaceColor', [0.3 0.5 1], 'FaceAlpha', 0.08);
xlabel('time (s)'); grid on
legend('rpm raw', 'rpm (0.25 s)', '', 'IMU vertical -az', 'Location', 'northwest');
xlim([t(max(1, spun - round(2 / dt))), t(min(numel(t), cut + round(2 / dt)))]);

nexttile(tl); hold on
k = W > 1000 & t >= t(spun) & t <= t(cut);
scatter(W(k), fz(k), 8, t(k), 'filled');
cb = colorbar; cb.Label.String = 'time (s)'; colormap(turbo);
ww = linspace(1000, max(W) * 1.05, 100);
plot(ww, (ww / Wh).^2, 'b', 'LineWidth', 2);
yline(1, 'k:'); xline(Wh, 'b--');
plot(Wh, 1, 'bo', 'MarkerSize', 10, 'LineWidth', 2);
xlabel('main rpm'); ylabel('-az (g)'); ylim([0.6 1.4]); grid on
title('IMU vertical vs RPM  (flat at 1 g = on the ground / ground effect)');
legend('samples', sprintf('free flight (rpm/%.0f)^2', Wh), 'Location', 'northwest');

nexttile(tl); hold on
histogram(W(m), 30, 'FaceColor', [0.4 0.4 0.4]);
xline(Wh, 'b--', 'LineWidth', 1.5); xline(W(lo), 'g-', 'LineWidth', 1.5);
xlabel('main rpm in the fit window'); ylabel('samples'); grid on
title('RPM flown vs hover RPM');
legend('rpm flown', 'hover (fit)', 'lift-off', 'Location', 'northwest');

if savePng
    exportgraphics(f, fullfile(folder, [name '_hover.png']), 'Resolution', 110);
end
end
