function R = analyze_flight(file, savePng)
%ANALYZE_FLIGHT  Flight analysis of a heli_bringup SD log:
%   1. phases + hover / lift-off RPM + vertical motion (accelerometer estimate)
%   2. roll / pitch wobble: tracking, cyclic commands, integrators, spectra
%   3. yaw oscillation: rate, setpoint, tail, PID terms, spectra
%
%   R = analyze_flight('C:\Users\Snart\Downloads\LOG024.CSV', true)
%
% No barometer / rangefinder is logged: height is the double integral of the
% gravity-compensated accelerometer, started at lift-off. Good for "did it lift,
% roughly how high, climbing or sinking" over a few seconds - not more.

if nargin < 1 || isempty(file)
    dl = fullfile(getenv('USERPROFILE'), 'Downloads');
    f = dir(fullfile(dl, 'LOG*.CSV')); [~, i] = max([f.datenum]); file = fullfile(dl, f(i).name);
end
if nargin < 2, savePng = false; end
d = readtable(file);
[folder, name] = fileparts(file);
t = (d.ms - d.ms(1)) / 1000; dt = median(diff(t)); fs = 1 / dt;
W = abs(d.rpm);
g0 = 9.81;

% ------------------------------------------------------------ vertical motion
% specific force to earth frame (NED, z down); a_up = -(f_z,earth + 1 g)
ph = deg2rad(d.roll); th = deg2rad(d.pitch);
fz = -sin(th) .* d.ax + sin(ph) .* cos(th) .* d.ay + cos(ph) .* cos(th) .* d.az;
still = W < 50 & t < t(find(W > 300, 1) + 0) - 0.5;
if nnz(still) < 20, still = 1:min(100, height(d)); end
bias = mean(fz(still)) + 1;                       % residual accel calibration error
aUp = -(fz - bias + 1) * g0;                      % m/s^2, + = accelerating upward
aUpF = lowpass1(aUp, 4, dt);                      % rotor vibration removed

% lift-off: upward acceleration sustained while the rotor is near hover speed
% Physics gate: thrust ~ rpm^2 can only carry the weight near hover rpm
% (model 2720, LOG011 lift-off ~2800; K_T uncertain +-13 % -> gate at 2400).
% Then require a SUSTAINED upward acceleration (0.5 s mean > 0.4 m/s^2):
% frame vibration makes +-1 m/s^2 wiggles that are not climbing.
liftGate = 2400;
aUp05 = movmean(aUpF, round(0.5 * fs));
liftIdx = find(W > liftGate & d.rpmsp > liftGate & aUp05 > 0.4, 1);   % throttle up, not spinning down
% height: leaky double integration (tau 2 s) so vibration bias cannot run away
vz = zeros(size(t)); h = zeros(size(t)); tauL = 2;
if ~isempty(liftIdx)
    for k = liftIdx + 1:numel(t)
        vz(k) = vz(k - 1) + (aUpF(k) - vz(k - 1) / tauL) * dt;
        h(k) = max(0, h(k - 1) + vz(k) * dt);
        if h(k) == 0 && vz(k) < 0, vz(k) = 0; end   % back on the ground
    end
end

% ------------------------------------------------------------ phases
armT = t(find(d.state == 5 | d.state == 6, 1));
spinT = t(find(W > 300, 1));
cycOn = d.cact > 0.5;
yawOn = d.yact > 0.5;
fprintf('\n=== %s  (%.1f s at %.0f Hz) ===\n', name, t(end), fs);
fprintf('max rpm %.0f, governor setpoint max %.0f\n', max(W), max(d.rpmsp));
if ~isempty(liftIdx)
    air = h > 0.01;
    fprintf('LIFT-OFF at t = %.2f s, rpm %.0f (gov setpoint %.0f, throttle %.0f %%)\n', ...
        t(liftIdx), W(liftIdx), d.rpmsp(liftIdx), 100 * d.thr(liftIdx));
    fprintf('estimated max height %.2f m, airborne ~%.1f s (accelerometer estimate)\n', max(h), nnz(air) * dt);
    fprintf('mean rpm while airborne %.0f\n', mean(W(air)));
else
    m = W > liftGate & d.rpmsp > liftGate;
    fprintf('NO LIFT-OFF: above %d rpm with throttle up (%.1f s) the 0.5 s mean upward accel stayed %.2f..%+.2f m/s^2\n', ...
        liftGate, nnz(m) * dt, min(aUp05(m)), max(aUp05(m)));
end
% ground contact signature: attitude pinned at the skid angle while the cyclic pushes hard
fprintf('pitch %.1f..%.1f deg while |cyclic pitch cmd| reached %.0f -> sitting on the skids\n', ...
    min(d.pitch(W > 1400)), max(d.pitch(W > 1400)), max(abs(d.cycp(W > 1400))));
fprintf('frame vibration RMS max %.2f / %.2f / %.2f g (x/y/z)\n', max(d.vibx), max(d.viby), max(d.vibz));
% rpm where the attitude stops being "sitting on skids"
fprintf('hover rpm by model: 2720 (K_T 8.61e-7, 610 g); identified lift-off LOG011: ~2800\n');

% ------------------------------------------------------------ roll / pitch
seg = cycOn & W > 1400;
[fR, aR] = domFreq(d.roll(seg) - mean(d.roll(seg)), fs, [0.2 8]);
[fP, aP] = domFreq(d.pitch(seg) - mean(d.pitch(seg)), fs, [0.2 8]);
fprintf('\nROLL/PITCH (cyclic active, %.1f s):\n', nnz(seg) * dt);
fprintf('  roll  mean %+5.1f deg, std %4.1f, setpoint mean %+5.1f; dominant wobble %.2f Hz (%.1f deg)\n', ...
    mean(d.roll(seg)), std(d.roll(seg)), mean(d.rollsp(seg)), fR, aR);
fprintf('  pitch mean %+5.1f deg, std %4.1f, setpoint mean %+5.1f; dominant wobble %.2f Hz (%.1f deg)\n', ...
    mean(d.pitch(seg)), std(d.pitch(seg)), mean(d.pitchsp(seg)), fP, aP);
cycAmp = hypot(d.cycr, d.cycp);
fprintf('  cyclic amplitude mean %.0f, max %.0f DShot (cycMax limit); |cycr|>%d: %.0f %%, |cycp|>%d: %.0f %%\n', ...
    mean(cycAmp(seg)), max(cycAmp(seg)), 400, 100 * mean(abs(d.cycr(seg)) > 400), 400, 100 * mean(abs(d.cycp(seg)) > 400));

% ------------------------------------------------------------ yaw
ys = yawOn & W > 1000;
[fY, aY] = domFreq(d.r(ys) - movmean(d.r(ys), round(fs)), fs, [0.5 20]);
eH = wrapTo180(d.ysp - d.yaw);
fprintf('\nYAW (loop active, %.1f s):\n', nnz(ys) * dt);
fprintf('  heading change %+.0f deg; setpoint change %+.0f deg (stick-driven)\n', ...
    d.yaw(find(ys, 1, 'last')) - d.yaw(find(ys, 1)), d.ysp(find(ys, 1, 'last')) - d.ysp(find(ys, 1)));
fprintf('  yaw stick ch4 mean %.0f us (centre 1500) -> stick asked for yaw the whole time\n', mean(d.ch4(ys)));
fprintf('  heading error mean %+.1f, max %.1f deg\n', mean(eH(ys)), max(abs(eH(ys))));
fprintf('  rate oscillation (trend removed): dominant %.2f Hz, amplitude %.0f deg/s\n', fY, aY);
fprintf('  tail at 48 (floor): %.0f %%, PID output clipped (|P+I+D| >= %d): %.0f %%, integral at limit: %.0f %%\n', ...
    100 * mean(d.tailc(ys) <= 49), 300, 100 * mean(abs(d.yp(ys) + d.yi(ys) + d.yd(ys)) >= 299), ...
    100 * mean(abs(d.yi(ys)) >= 299));
fprintf('  feed-forward at t=%.1f (rotor %.0f rpm): %.0f DShot  <- spin-up term\n', ...
    t(find(ys, 1)), W(find(ys, 1)), d.yff(find(ys, 1)));

R = struct('liftT', [], 'liftRpm', [], 'hMax', max(h), 'rollHz', fR, 'pitchHz', fP, 'yawHz', fY);
if ~isempty(liftIdx), R.liftT = t(liftIdx); R.liftRpm = W(liftIdx); end

% ------------------------------------------------------------ figure 1: overview + vertical
f1 = figure('Name', [name ' overview'], 'Color', 'w', 'Position', [30 30 1300 900]);
tl = tiledlayout(f1, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, [name ': rotor speed, throttle and vertical motion (accelerometer estimate, no baro)'], 'Interpreter', 'none');
a1 = nexttile(tl); hold on; plot(t, W, 'k', t, d.rpmsp, 'b--', 'LineWidth', 1.2);
yline(2720, 'g:', 'hover (model)'); yline(2800, 'r:', 'lift-off LOG011');
ylabel('rpm'); yyaxis right; plot(t, d.thr * 100, 'Color', [0.85 0.4 0]); ylabel('throttle %');
legend('rpm', 'gov setpoint', 'Location', 'northwest'); grid on
a2 = nexttile(tl); hold on; plot(t, aUp, 'Color', [0.8 0.8 0.8]); plot(t, aUpF, 'k', 'LineWidth', 1.2);
yline(0, ':'); ylabel('a_{up} (m/s^2)'); legend('raw', '4 Hz', 'Location', 'northwest'); grid on
a3 = nexttile(tl); hold on; plot(t, vz, 'b', 'LineWidth', 1.2); ylabel('v_{up} (m/s)'); grid on
a4 = nexttile(tl); hold on; plot(t, h * 100, 'b', 'LineWidth', 1.5); ylabel('height (cm, est.)'); xlabel('time (s)'); grid on
if ~isempty(liftIdx)
    for a = [a1 a2 a3 a4], xline(a, t(liftIdx), 'r--', 'lift-off'); end
end
linkaxes([a1 a2 a3 a4], 'x'); xlim(a1, [max(0, spinT - 1) t(end)]);

% ------------------------------------------------------------ figure 2: roll / pitch
f2 = figure('Name', [name ' roll/pitch'], 'Color', 'w', 'Position', [60 60 1300 900]);
tl2 = tiledlayout(f2, 4, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl2, [name ': roll / pitch'], 'Interpreter', 'none');
axes2 = gobjects(0);
for ax_ = {'roll', 'pitch'}
    n = ax_{1};
    sp = d.([n 'sp']); ang = d.(n);
    if strcmp(n, 'roll'), rate = d.p; rsp = d.prsp; rf = d.pf; cmd = d.cycr; else, rate = d.q; rsp = d.qrsp; rf = d.qf; cmd = d.cycp; end
    col = 1 + strcmp(n, 'pitch');
    b1 = nexttile(tl2, col); hold on; plot(t, ang, 'k', t, sp, 'b--', 'LineWidth', 1.2); ylabel([n ' (deg)']);
    title(n); legend('angle', 'setpoint', 'Location', 'northwest'); grid on
    b2 = nexttile(tl2, 2 + col); hold on; plot(t, rate, 'Color', [0.8 0.8 0.8]); plot(t, rf, 'k', t, rsp, 'b--');
    ylabel('rate (deg/s)'); legend('gyro', 'filtered', 'rate sp', 'Location', 'northwest'); grid on
    b3 = nexttile(tl2, 4 + col); hold on; plot(t, cmd, 'm', 'LineWidth', 1); yline(0, ':');
    ylabel('cyclic cmd (DShot)'); grid on
    shadeMask(b3, t, ~cycOn & W > 300, [0.6 0.6 0.6]);
    axes2 = [axes2 b1 b2 b3]; %#ok<AGROW>
    b4 = nexttile(tl2, 6 + col);
    if nnz(seg) > 64
        [pxx, fq] = psdWelch(ang(seg), fs);
        semilogy(fq, pxx, 'k'); hold on
        [pxr, fq2] = psdWelch(rate(seg), fs);
        semilogy(fq2, pxr / 100, 'Color', [0.85 0.4 0]);
        xline(mean(W(seg)) / 60, 'r:', '1/rev');
        xlim([0 50]); xlabel('Hz'); ylabel('PSD'); legend('angle', 'rate/100', 'Location', 'northeast'); grid on
    end
end
linkaxes(axes2, 'x'); xlim(axes2(1), [max(0, spinT - 1) t(end)]);

% ------------------------------------------------------------ figure 3: yaw
f3 = figure('Name', [name ' yaw'], 'Color', 'w', 'Position', [90 90 1300 900]);
tl3 = tiledlayout(f3, 5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl3, [name ': yaw (heading hold)'], 'Interpreter', 'none');
c1 = nexttile(tl3); hold on; plot(t, unwrapDeg(d.yaw), 'k', t, unwrapDeg(d.ysp), 'b--', 'LineWidth', 1.2);
ylabel('heading (deg)'); yyaxis right; plot(t, d.ch4 - 1500, 'm'); ylabel('yaw stick (us)');
legend('heading', 'setpoint', 'stick', 'Location', 'northwest'); grid on
c2 = nexttile(tl3); hold on; plot(t, d.r, 'Color', [0.8 0.8 0.8]); plot(t, d.rf, 'k', t, d.rsp, 'b--', 'LineWidth', 1);
ylabel('yaw rate (deg/s)'); legend('gyro', 'filtered', 'rate sp', 'Location', 'northwest'); grid on
c3 = nexttile(tl3); hold on; plot(t, d.tailc, 'Color', [0 0 0 0.25]); plot(t, movmean(d.tailc, round(0.3 * fs)), 'k', 'LineWidth', 1.5);
plot(t, d.yff, 'm', 'LineWidth', 1); plot(t, 48 + 0.149 * W, 'g--', 'LineWidth', 1.2);
ylabel('tail DShot'); legend('tail raw', 'tail 0.3 s', 'feed-forward', 'needed (LOG011 fit)', 'Location', 'northwest'); grid on
c4 = nexttile(tl3); hold on; plot(t, d.yp, t, d.yi, t, d.yd, 'LineWidth', 1); yline([-300 300], 'r:');
ylabel('PID (DShot)'); legend('P', 'I', 'D', 'Location', 'northwest'); grid on
c5 = nexttile(tl3);
if nnz(ys) > 64
    [pxx, fq] = psdWelch(d.r(ys) - movmean(d.r(ys), round(fs)), fs);
    semilogy(fq, pxx, 'k'); xline(fY, 'r:', sprintf('%.1f Hz', fY)); xlim([0 50]); xlabel('Hz'); ylabel('PSD yaw rate'); grid on
end
linkaxes([c1 c2 c3 c4], 'x'); xlim(c1, [max(0, spinT - 1) t(end)]);

if savePng
    exportgraphics(f1, fullfile(folder, [name '_overview.png']), 'Resolution', 100);
    exportgraphics(f2, fullfile(folder, [name '_rollpitch.png']), 'Resolution', 100);
    exportgraphics(f3, fullfile(folder, [name '_yaw.png']), 'Resolution', 100);
end
end

% ---------------------------------------------------------------- helpers
function y = lowpass1(x, fc, dt)
a = dt / (dt + 1 / (2 * pi * fc));
y = filter(a, [1, -(1 - a)], x, x(1) * (1 - a));
y = flipud(filter(a, [1, -(1 - a)], flipud(y), y(end) * (1 - a)));   % zero phase
end

function [f0, amp] = domFreq(x, fs, band)
f0 = NaN; amp = NaN;
if numel(x) < 64, return; end
[p, f] = psdWelch(x, fs);
m = f >= band(1) & f <= band(2);
[~, i] = max(p(m)); fm = f(m); f0 = fm(i);
bp = bandpassFFT(x, f0 * 0.7, f0 * 1.3, fs);
amp = sqrt(2) * std(bp);
end

function [p, f] = psdWelch(x, fs)
% Welch PSD, Hann window, 50 % overlap (no toolbox needed)
x = x(:) - mean(x);
n = min(256, 2^floor(log2(numel(x))));
w = 0.5 - 0.5 * cos(2 * pi * (0:n - 1)' / (n - 1));
step = n / 2; k = 0; p = zeros(n / 2 + 1, 1);
for s = 1:step:numel(x) - n + 1
    X = fft(x(s:s + n - 1) .* w);
    p = p + abs(X(1:n / 2 + 1)).^2; k = k + 1;
end
p = p / (k * fs * sum(w.^2)); p(2:end - 1) = 2 * p(2:end - 1);
f = (0:n / 2)' * fs / n;
end

function y = bandpassFFT(x, lo, hi, fs)
x = x(:); n = numel(x); X = fft(x - mean(x));
f = (0:n - 1)' * fs / n; f(f > fs / 2) = fs - f(f > fs / 2);
X(f < lo | f > hi) = 0;
y = real(ifft(X));
end

function u = unwrapDeg(a)
u = rad2deg(unwrap(deg2rad(a)));
end

function shadeMask(ax, t, mask, col)
if ~any(mask), return; end
e = diff([0; mask(:); 0]); s = find(e == 1); f = find(e == -1) - 1;
yl = ylim(ax);
for k = 1:numel(s)
    patch(ax, [t(s(k)) t(f(k)) t(f(k)) t(s(k))], [yl(1) yl(1) yl(2) yl(2)], col, 'FaceAlpha', 0.12, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
end
ylim(ax, yl);
end
