function M = yaw_identify(file, savePng, G)
%YAW_IDENTIFY  Fit the physical yaw model to an OPEN-LOOP log, re-simulate the
%flight, then test a heading-hold controller on the identified model.
%
%   M = yaw_identify('C:\Users\Snart\Downloads\LOG011.CSV', true)
%   M = yaw_identify(file, false, G)     G = struct of gains to test (see below)
%
% Model (body yaw, r in deg/s, + = nose right):
%
%   r_dot = a*(W/1000)^2  -  b*(u_eff/100)^2  -  c*r  -  f*N*tanh(r/5)
%
%     W      main rotor rpm             (rotor drag torque ~ W^2, turns the nose right)
%     u_eff  tail speed proxy           (tailc - 48) through a first-order lag tau
%     b*u^2  tail thrust ~ tail speed^2 (turns the nose left)
%     c*r    aerodynamic yaw damping
%     f*N    skid friction while sitting on the ground,
%            N = max(0, 1 - (W/W_lift)^2) = share of the weight still on the skids
%
% Balance (r_dot = 0, airborne):  tail = 48 + sqrt(a/b)/10 * W   -> yawFFk = sqrt(a/b)/10
% Tail authority at balance:      d(r_dot)/d(tail) = 2*b*u/1e4   [deg/s^2 per DShot]

if nargin < 1 || isempty(file), file = 'C:\Users\Snart\Downloads\LOG011.CSV'; end
if nargin < 2, savePng = false; end
if nargin < 3, G = struct(); end

d = readtable(file);
[folder, name] = fileparts(file);
t = (d.ms - d.ms(1)) / 1000;
dt = median(diff(t));
W = movmean(abs(d.rpm), round(0.3 / dt));
r = movmean(d.r, max(1, round(0.1 / dt)));
rdot = gradient(r, dt);
tail = d.tailc;
u = max(tail - 48, 0); u(tail <= 0) = 0;

if any(d.yact > 0.5 & abs(d.rpm) > 300)
    warning('yaw loop was active in this log: the fit is only valid for open-loop data');
end

fit = abs(d.rpm) > 300 & abs(d.r) < 450 & d.state == 5;
lifts = [2400 2600 2700 2800 2900 3000 3200 Inf];
taus = [0.03 0.05 0.08 0.11 0.15 0.2];
best.err = Inf;
for WL = lifts
    N = max(0, 1 - (W / WL).^2);
    for tau = taus
        ue = lagf(u, tau, dt);
        X = [(W / 1000).^2, -(ue / 100).^2, -r, -N .* tanh(r / 5)];
        c = X(fit, :) \ rdot(fit);
        rs = simRate(c, W, ue, N, dt);
        err = sqrt(mean((rs(fit) - r(fit)).^2));
        if err < best.err
            best = struct('err', err, 'WL', WL, 'tau', tau, 'c', c, 'rsim', rs);
        end
    end
end
a = best.c(1); b = best.c(2); cdamp = best.c(3); f = best.c(4);
ffk = sqrt(a / b) / 10;
auth = @(w) 2 * b * (ffk * w) / 1e4;

M = struct('a', a, 'b', b, 'c', cdamp, 'f', f, 'W_lift', best.WL, 'tau', best.tau, ...
    'yawFFk', ffk, 'yawFF0', 48, 'authority3000', auth(3000), 'rms_err', best.err);

fprintf('\n=== yaw identification: %s ===\n', name);
fprintf('torque a = %.1f deg/s^2 per (krpm)^2, tail b = %.1f per (100 DShot)^2\n', a, b);
fprintf('damping c = %.2f 1/s, skid friction f = %.0f deg/s^2, lift-off ~%.0f rpm, tail lag ~%.0f ms\n', ...
    cdamp, f, best.WL, best.tau * 1000);
fprintf('-> balance tail      = 48 + %.4f * rpm   (yawFFk)\n', ffk);
fprintf('-> tail authority    = %.2f deg/s^2 per DShot at 3000 rpm\n', auth(3000));
fprintf('-> re-simulated rate error %.0f deg/s rms\n', best.err);

phases = [3.5 8; 8 21; 21 34];
for k = 1:3
    m = t >= phases(k, 1) & t < phases(k, 2);
    fprintf('t %4.1f-%4.1f s: %5.0f rpm, tail mean %4.0f, needed %4.0f -> r %+5.0f deg/s (model %+5.0f)\n', ...
        phases(k, 1), phases(k, 2), mean(W(m)), mean(tail(m)), 48 + ffk * mean(W(m)), mean(r(m)), mean(best.rsim(m)));
end

% ---------------------------------------------------------------- controller test on the model
% Gains are designed from the identified plant: crossover 0.8/tau, PI zero a decade lower,
% heading loop 1/4 of the rate loop. Compared with the gains that were on the heli.
wc = 0.8 / best.tau;
Gs = struct('Kp', wc * sqrt(1 + (wc * best.tau)^2) / auth(3000), 'Ki', 0, 'hdg', wc / 4, ...
    'ffk', ffk, 'ff0', 48, 'tailMax', 1000, 'sched', 3000, 'A', 0);
Gs.Ki = Gs.Kp * wc / 6;
Gc = struct('Kp', 4.39, 'Ki', 16.7, 'hdg', 4.57, 'ffk', 0.16985, 'ff0', 48, 'tailMax', 600, 'sched', 3000, 'A', 0);
fn = fieldnames(G);
for k = 1:numel(fn), Gs.(fn{k}) = G.(fn{k}); end
fprintf('\nconservative model-designed gains: Rate P %.2f  Rate I %.1f  Heading P %.1f  (yawFFk %.4f, tailMax 1000)\n', ...
    Gs.Kp, Gs.Ki, Gs.hdg, Gs.ffk);
fprintf('(the model has no gyro noise or ESC delay: real margins are smaller than simulated)\n');

N = max(0, 1 - (W / best.WL).^2);
[hC, rC, tC] = simClosed(M, Gc, W, N, dt);
[hS, rS, tS] = simClosed(M, Gs, W, N, dt);
fprintf('same flight, heading hold, CURRENT gains + FF 0.170, tailMax 600 : max heading error %5.1f deg\n', max(abs(hC)));
fprintf('same flight, heading hold, SUGGESTED gains + identified FF        : max heading error %5.1f deg\n', max(abs(hS)));

% ---------------------------------------------------------------- plots
hdg = cumsum(d.r) * dt;
f1 = figure('Name', [name ' - yaw model'], 'Color', 'w', 'Position', [40 40 1300 900]);
tl = tiledlayout(f1, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('%s: identified yaw model  (tail needed = 48 + %.3f*rpm, lift-off ~%.0f rpm, lag %.0f ms)', ...
    name, ffk, best.WL, best.tau * 1000), 'Interpreter', 'none');

ax(1) = nexttile(tl); hold on
plot(t, W, 'k', 'LineWidth', 1); yline(best.WL, 'r:', 'lift-off');
ylabel('main rpm'); grid on
yyaxis right; plot(t, (d.ch4 - 1500) / 5, 'm'); ylabel('yaw stick (%)'); ylim([-100 100]);

ax(2) = nexttile(tl); hold on
plot(t, movmean(tail, round(0.3 / dt)), 'k', 'LineWidth', 1.2);
plot(t, 48 + ffk * W, 'g', 'LineWidth', 1.5);
plot(t, d.yff, 'Color', [1 0 1 0.15]);
ylabel('tail DShot'); grid on
legend('tail cmd (0.3 s mean)', 'tail NEEDED (identified)', 'firmware FF (raw)', 'Location', 'northwest');
for k = 1:3
    xregion(phases(k, 1), phases(k, 2), 'FaceColor', [0.9 0.9 0.6], 'FaceAlpha', 0.15, 'HandleVisibility', 'off');
end
text(5, 900, 'too MUCH tail -> nose left', 'FontSize', 9);
text(11, 900, 'tail ~ right -> heading holds', 'FontSize', 9);
text(24, 900, 'too LITTLE tail -> nose right', 'FontSize', 9);

ax(3) = nexttile(tl); hold on
plot(t, r, 'k', t, best.rsim, 'r--', 'LineWidth', 1); yline(0, ':');
ylabel('yaw rate (deg/s)'); grid on
legend('measured', 'model (inputs only)', 'Location', 'northwest');

ax(4) = nexttile(tl); hold on
plot(t, hdg - hdg(find(W > 300, 1)), 'k', t, cumsum(best.rsim) * dt, 'r--', 'LineWidth', 1);
plot(t, hC, 'Color', [0.85 0.4 0], 'LineWidth', 1); plot(t, hS, 'b', 'LineWidth', 1.5);
ylabel('heading change (deg)'); xlabel('time (s)'); grid on
legend('measured (loop OFF)', 'model', 'model + current gains', 'model + suggested gains', 'Location', 'northwest');
linkaxes(ax, 'x'); xlim(ax(1), [t(find(W > 50, 1)) - 1, t(end)]);

f2 = figure('Name', [name ' - controller test'], 'Color', 'w', 'Position', [80 80 1100 600]);
tl2 = tiledlayout(f2, 2, 1, 'TileSpacing', 'compact');
title(tl2, 'Heading hold on the identified model, same rotor-speed profile as the flight');
b1 = nexttile(tl2); plot(t, hC, 'Color', [0.85 0.4 0]); hold on; plot(t, hS, 'b'); yline(0, ':');
ylabel('heading error (deg)'); legend('current gains', 'suggested'); grid on
b2 = nexttile(tl2); plot(t, tC, 'Color', [0.85 0.4 0]); hold on; plot(t, tS, 'b'); plot(t, 48 + ffk * W, 'g--');
ylabel('tail DShot'); xlabel('time (s)'); legend('current', 'suggested', 'needed'); grid on
linkaxes([b1 b2], 'x');

if savePng
    exportgraphics(f1, fullfile(folder, [name '_yawmodel.png']), 'Resolution', 110);
    exportgraphics(f2, fullfile(folder, [name '_yawcontrol.png']), 'Resolution', 110);
end
M.suggested = Gs;
end

% ---------------------------------------------------------------- helpers
function y = lagf(x, tau, dt)
y = filter(dt / (dt + tau), [1, -(1 - dt / (dt + tau))], x, x(1) * (1 - dt / (dt + tau)));
end

function rs = simRate(c, W, ue, N, dt)
rs = zeros(size(W));
for i = 2:numel(W)
    x = [(W(i - 1) / 1000)^2, -(ue(i - 1) / 100)^2, -rs(i - 1), -N(i - 1) * tanh(rs(i - 1) / 5)];
    rs(i) = rs(i - 1) + (x * c) * dt;
end
end

function [h, r, tailOut] = simClosed(M, G, W, N, dtLog)
% firmware-like heading hold at 1 kHz on the identified plant
sub = max(1, round(dtLog / 0.001)); dt = dtLog / sub;
n = numel(W); h = zeros(n, 1); r = zeros(n, 1); tailOut = zeros(n, 1);
hh = 0; rr = 0; rf = 0; I = 0; ue = 0;
aL = dt / (dt + 1 / (2 * pi * 30));
for i = 1:n
    w = W(i);
    for k = 1:sub
        if w < 300
            tc = 0; I = 0; hh = 0; rr = 0;
        else
            sc = 1; if G.sched > 0, sc = min(2, max(0.5, G.sched / w)); end
            rf = rf + aL * (rr - rf);
            rsp = max(-180, min(180, G.hdg * (0 - hh)));
            e = rsp - rf;
            Inew = max(-300, min(300, I + sc * G.Ki * e * dt));
            ff = G.ff0 + G.ffk * w;
            tc = ff - (sc * G.Kp * e + Inew);
            if tc < G.tailMax && tc > 48, I = Inew; end
            tc = min(G.tailMax, max(48, tc));
        end
        ue = ue + dt / (dt + M.tau) * (max(tc - 48, 0) - ue);
        rdot = M.a * (w / 1000)^2 - M.b * (ue / 100)^2 - M.c * rr - M.f * N(i) * tanh(rr / 5);
        rr = rr + rdot * dt;
        hh = hh + rr * dt;
    end
    h(i) = hh; r(i) = rr; tailOut(i) = tc;
end
end
