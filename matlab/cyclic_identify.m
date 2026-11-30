function R = cyclic_identify(file, varargin)
%CYCLIC_IDENTIFY  Plant model, loop simulation and gains from a 'cycid' run (IDnnn.CSV).
%
%   R = cyclic_identify('C:\Users\Snart\Downloads\ID001.CSV')
%   R = cyclic_identify('ID001.CSV', 'Gains', [3 12 6 0])    % AngKp RateKp RateKi RateKd to test
%   R = cyclic_identify({'ID001.CSV', 'ID002.CSV'})           % several runs at the same rpm, combined
%   R = cyclic_identify('demo')                               % synthetic recordings, to try the tool
%
% The firmware command  cycid pitch chirp <amp> <f0> <f1> <seconds>  adds a known
% excitation to the cyclic amplitude and records amplitude + gyro at 1 kHz.
% This script
%   1. estimates the frequency response  amplitude -> pitch (roll) rate  and its coherence,
%   2. fits   G(s) = b s e^(-s Td) / ((s^2 + c s + k)(tau s + 1))
%        b    control power (deg/s^2 per DShot amplitude)
%        c, k damping and spring of the test stand (k = 0 in free flight)
%        tau  motor / rotor torque lag,  Td  pure delay (ESC, 1/rev sampling, filters)
%   3. rebuilds the firmware loop (1/rev + 2/rev notch, low-pass, PID, limits, 1 kHz)
%      and checks the gains in the file header (or 'Gains') for stability margins,
%   4. proposes gains from the model AND the measured response (so a resonance the
%      model does not contain still limits the gain),
%   5. simulates an angle step with the measured gyro vibration added.
%
% Options (name, value):
%   'Gains'        [AngKp RateKp RateKi RateKd]   gains to check (default: file header)
%   'FitBand'      [0.3 40]   Hz used for the model fit
%   'Ms'           1.7        allowed peak sensitivity of the rate loop (lower = more margin)
%   'MsAngle'      1.4        same for the angle loop
%   'Step'         []         simulated angle step (deg); default: what the stand allows, max 10
%   'InertiaRatio' 1          stand inertia / free-flight inertia about this axis (flight guess)
%   'LpfHz'        []         rate low-pass to design for (default: file header)
%   'DeadZone'     0          rotor dead zone at this rpm (amplitude below which it hardly responds)
%   'Comp'         []         dead-zone compensation in the controller (default 0.9 * DeadZone)
%   'CompWidth'    40         amplitude over which the compensation is blended in around zero
%   'Chatter'      40         allowed vibration-driven amplitude chatter (sd); gains are reduced to meet it
%   'Plot'         true

ip = inputParser;
ip.addParameter('Gains', []);
ip.addParameter('FitBand', [0.3 40]);
ip.addParameter('Ms', 1.7);
ip.addParameter('MsAngle', 1.4);
ip.addParameter('Step', []);
ip.addParameter('InertiaRatio', 1);
ip.addParameter('LpfHz', []);
ip.addParameter('DeadZone', 0);
ip.addParameter('Comp', []);
ip.addParameter('CompWidth', 40);
ip.addParameter('Chatter', 40);
ip.addParameter('Plot', true);
ip.parse(varargin{:});
o = ip.Results;

if nargin < 1 || isempty(file), file = 'demo'; end
if ischar(file) || isstring(file), file = {char(file)}; end
if strcmpi(file{1}, 'demo'), file = make_demo(); end

% ------------------------------------------------------------------ data
% Several runs are combined in the frequency response (for example a slow chirp
% 0.3-8 Hz and a fast one 6-45 Hz); the first file is used for the time plots.
Ts = 0.001;
fc = logspace(log10(0.2), log10(150), 80)';
typeNames = {'chirp', 'square', 'prbs'};
Ssum = []; rpmI = zeros(1, numel(file)); excBand = [Inf 0];
for i = numel(file):-1:1
    [meta, d] = read_id(file{i});
    t = (0:Ts:d.t(end))';
    rs = @(x) interp1(d.t, x, t, 'linear', 'extrap');
    u = rs(d.u); y = rs(d.rate); ang = rs(d.angle); exc = rs(d.exc);
    rpmI(i) = mean(d.rpm);
    Ssum = frf_sums(u, y, Ts, fc, Ssum);
    % frequencies the excitation really contains
    switch meta.type
        case 0, eb = [meta.f0 meta.f1];
        case 1, eb = [meta.f0 9 * meta.f0];          % square wave: odd harmonics
        otherwise, eb = [0.2 meta.f1];
    end
    excBand = [min(excBand(1), eb(1)), max(excBand(2), eb(2))];
    fprintf('%s: %s, amp %.0f, %.2f-%.2f Hz, %.1f s, cycMode %d, %.0f rpm\n', file{i}, ...
        typeNames{meta.type + 1}, meta.amp, meta.f0, meta.f1, meta.dur, meta.mode, rpmI(i));
end
if max(rpmI) > 1.1 * min(rpmI)
    fprintf('WARNING the runs are at different rotor speeds (%.0f..%.0f rpm): identify each speed separately.\n', min(rpmI), max(rpmI));
end
[~, name] = fileparts(file{1});
rpm = mean(d.rpm); rev = rpm / 60; base = mean(d.base);
if ~isempty(o.LpfHz), meta.lpf = o.LpfHz; end
gains = [meta.angKp meta.rateKp meta.rateKi meta.rateKd];
if ~isempty(o.Gains), gains = o.Gains; end
axisName = 'roll'; if meta.axis == 1, axisName = 'pitch'; end

fprintf('\n=== %s: %s axis, %s, amp %.0f, %.2f-%.2f Hz, %.1f s, cycMode %d, %.0f rpm (1/rev %.1f Hz) ===\n', ...
    name, axisName, typeNames{meta.type + 1}, meta.amp, meta.f0, meta.f1, meta.dur, meta.mode, rpm, rev);
fprintf('applied amplitude: mean %+.0f, sd %.0f, range %+.0f..%+.0f   (limit %.0f)\n', ...
    mean(u), std(u), min(u), max(u), amp_limit(meta, base));
if meta.mode >= 2
    fprintf(['NOTE closed-loop recording (cycMode %d): the estimate is slightly biased by the feedback.\n' ...
             '     An open-loop run (cycMode 0 or 1) is cleaner if the stand is stable on its own.\n'], meta.mode);
end

% ------------------------------------------------------------------ measured frequency response
E = frf_finish(Ssum, fc);
% not usable: outside the excited band, and at the rotor's own vibration lines (1/rev, 2/rev)
bad = E.f < 0.9 * excBand(1) | E.f > excBand(2) | abs(E.f / rev - 1) < 0.2 | abs(E.f / (2 * rev) - 1) < 0.1;
E.relerr(bad) = Inf;
fitBand = [o.FitBand(1), min(o.FitBand(2), 0.85 * rev)];
use = E.relerr < 0.3 & E.f >= fitBand(1) & E.f <= fitBand(2);
if nnz(use) < 6
    error(['Only %d usable frequency bands. The rotor did not respond clearly to the ' ...
           'excitation: use more amplitude, a longer run, or check the phase.'], nnz(use));
end

% ------------------------------------------------------------------ model fit (multi-start)
best = struct('J', inf);
for sgn = [1 -1]
    for fn0 = [0.4 1.2 3 8]
        for tau0 = [0.005 0.03]
            for td0 = [0.004 0.02]
                k0 = (2 * pi * fn0)^2;
                x0 = [0, log(1.2 * sqrt(k0)), log(k0), log(tau0), td0 * 100];
                % scale b so the model matches the measured magnitude
                g0 = model_frf(x2th(x0, sgn), E.f(use));
                x0(1) = mean(log(abs(E.G(use)) ./ abs(g0)));
                cost = @(x) fit_cost(x, sgn, E, use);
                x = fminsearch(cost, x0, optimset('Display', 'off', 'MaxFunEvals', 4000, 'MaxIter', 4000, 'TolX', 1e-5, 'TolFun', 1e-7));
                J = cost(x);
                if J < best.J, best = struct('J', J, 'th', x2th(x, sgn)); end
            end
        end
    end
end
th = best.th;                         % [b c k tau Td]
M.b = th(1); M.c = th(2); M.k = th(3); M.tau = th(4); M.Td = th(5);
M.fn = sqrt(M.k) / (2 * pi); M.zeta = M.c / (2 * sqrt(M.k));
Gm = model_frf(th, E.f);
errdB = 20 * log10(abs(E.G(use)) ./ abs(Gm(use)));
errPh = rad2deg(angle(E.G(use) ./ Gm(use)));

% time-domain check, in the fit band
sysc = tf(M.b * [1 0], conv([1 M.c M.k], [M.tau 1]), 'IODelay', M.Td);
ym = lsim(sysc, u - mean(u), t);
yb = bandf(y, Ts, fitBand); ymb = bandf(ym, Ts, fitBand);
fitPct = 100 * (1 - norm(yb - ymb) / norm(yb - mean(yb)));

fprintf('\n--- model  rate/amplitude = b s e^(-s Td) / ((s^2 + c s + k)(tau s + 1)) ---\n');
fprintf('control power b   %8.3f deg/s^2 per amplitude%s\n', M.b, ternary(M.b < 0, '   <-- NEGATIVE: axis responds the wrong way (phase 180 deg off)', ''));
fprintf('stand spring      fn %.2f Hz, damping ratio %.2f   (k %.1f 1/s^2, c %.2f 1/s)\n', M.fn, M.zeta, M.k, M.c);
fprintf('static gain       %8.4f deg per amplitude  (%.1f deg for the full %.0f)\n', M.b / M.k, M.b / M.k * meta.cycMax, meta.cycMax);
fprintf('torque lag tau    %8.1f ms\n', M.tau * 1000);
fprintf('pure delay Td     %8.1f ms   (%.0f deg of rotor turn at this rpm)\n', M.Td * 1000, M.Td * rev * 360);
fprintf('fit: %d bands %.1f-%.1f Hz, magnitude error rms %.1f dB, phase error rms %.0f deg, time-domain fit %.0f %%\n', ...
    nnz(use), min(E.f(use)), max(E.f(use)), rms(errdB), rms(errPh), fitPct);
if fitPct < 30
    fprintf(['\nNO VALID MODEL: the model explains only %.0f %% of the measured rate, so the numbers above are not\n' ...
             'trustworthy and no gains are proposed. The rotor did not respond clearly to this excitation\n' ...
             '(amplitude too small / inside a dead zone, stand moving on its own, or wrong phase).\n'], max(fitPct, 0));
    R = struct('file', {file}, 'meta', meta, 'rpm', rpm, 'model', M, 'fitPercent', fitPct, 'frf', E, 'valid', false);
    return
elseif fitPct < 50
    fprintf('WARNING weak fit: treat the gains below as rough. More amplitude / a quieter stand helps.\n');
end

% resonances the model does not contain
ratio = abs(E.G) ./ abs(Gm);
res = find(E.relerr < 0.25 & ratio > 1.8 & E.f > 3);
M.resonanceHz = [];
if ~isempty(res)
    [~, i] = max(ratio(res));
    M.resonanceHz = E.f(res(i));
    fprintf('RESONANCE not in the model near %.0f Hz (response %.1fx the model). It limits the rate gain;\n', M.resonanceHz, ratio(res(i)));
    fprintf('          the measured response is used for the gain limits below.\n');
end

% ------------------------------------------------------------------ rotor dead zone
% Below about +-DeadZone the rotor hardly responds (blade hinge friction). A sine of
% amplitude A then shows only part of the true gain: the factor N(DeadZone / A).
dz = max(0, o.DeadZone); gsc = 1;
if dz > 0
    ampA = (max(u) - min(u)) / 2;                       % amplitude really applied in the run
    N = df_gain(dz / ampA);
    if N < 0.05, error('DeadZone %.0f is not smaller than the test amplitude %.0f.', dz, ampA); end
    gsc = 1 / N;
    fprintf(['\n--- dead zone +-%.0f: this run (amplitude %.0f) saw %.0f %% of the rotor''s gain ---\n' ...
             'control power beyond the dead zone  %.3f deg/s^2 per amplitude  (static %.4f deg per amplitude)\n' ...
             'The margins below use this full gain (large commands = worst case for stability).\n'], ...
             dz, ampA, 100 * N, M.b * gsc, M.b * gsc / M.k);
end
M.deadZone = dz; M.bLin = M.b * gsc;
comp = o.Comp; if isempty(comp), comp = 0.9 * dz; end
nlOff = struct('dz', dz, 'comp', 0, 'w', o.CompWidth);
nlOn = struct('dz', dz, 'comp', comp, 'w', o.CompWidth);

% ------------------------------------------------------------------ loops
fd = logspace(log10(0.05), log10(450), 1500)';          % dense grid for the model
K.meta = meta; K.Ts = Ts; K.rev = rev;
standM = struct('f', fd, 'G', gsc * model_frf(th, fd));
meas = E.relerr < 0.2 & E.f > 2;                        % measured response, where trustworthy
standE = struct('f', E.f(meas), 'G', gsc * E.G(meas));
noE = struct('f', [], 'G', []);

cur = check_gains(gains, standM, standE, K);
fprintf('\n--- gains in use: AngKp %.3g  RateKp %.3g  RateKi %.3g  RateKd %.3g  (LPF %.0f Hz, notch %d) ---\n', gains, meta.lpf, meta.notch);
print_check(cur);

% time simulation set-up (stand model + what the model does not explain = vibration)
resid = y - mean(y) - ym;
noise = resid - movmean(resid, round(0.3 / Ts));        % keep the vibration, drop slow model error
plant = make_plant(tf(M.bLin * [1 0], conv([1 M.c M.k], [M.tau 1])), M.Td, Ts);
lim = amp_limit(meta, base);
hold1 = M.k / M.bLin;                                   % amplitude to hold 1 deg against the stand spring
if isempty(o.Step), o.Step = max(0.5, min(10, floor(0.6 * (min(lim, meta.intMax) - dz) / hold1 * 2) / 2)); end

% suggested gains: robust design, then reduced until the amplitude chatter is acceptable
sug = design_gains(standM, standE, K, o.Ms, o.MsAngle);
[sug, S2] = limit_chatter(sug, plant, K, noise, o.Step, lim, nlOn, o.Chatter, standM, o.MsAngle);
sugC = check_gains(sug, standM, standE, K);
fprintf('\n--- suggested for THIS STAND at %.0f rpm (rate loop Ms <= %.1f, chatter sd <= %.0f, Kd 0) ---\n', rpm, o.Ms, o.Chatter);
fprintf('AngKp %.2f   RateKp %.2f   RateKi %.2f   RateKd 0\n', sug(1), sug(2), sug(3));
print_check(sugC);

% free-flight guess: no stand spring / damping, same control power, lag and delay
thF = [M.bLin * o.InertiaRatio, 0, 0, M.tau, M.Td];
freeM = struct('f', fd, 'G', free_frf(thF, fd));
flt = design_gains(freeM, noE, K, o.Ms, o.MsAngle);
plantF = make_plant(tf(thF(1), [M.tau 1 0]), M.Td, Ts);
[flt, SF] = limit_chatter(flt, plantF, K, noise, 10, lim, nlOn, o.Chatter, freeM, o.MsAngle);
fltC = check_gains(flt, freeM, noE, K);
fprintf('\n--- free-flight GUESS (stand spring and damping removed, inertia ratio %.2f) ---\n', o.InertiaRatio);
fprintf('AngKp %.2f   RateKp %.2f   RateKi %.2f   RateKd 0\n', flt(1), flt(2), flt(3));
print_check(fltC);
fprintf(['This assumes the helicopter has the same inertia about this axis as on the stand and\n' ...
         'ignores gyroscopic roll/pitch coupling: use it as a starting point, at half the rate gains.\n']);

% simulated angle step
S1 = sim_loop(plant, gains, K, noise, o.Step, lim, nlOff);
S3 = sim_loop(plant, gains, K, noise, o.Step, lim, nlOn);
fprintf('\n--- simulated %.1f deg angle step on the stand model, measured gyro vibration added ---\n', o.Step);
fprintf('holding %.1f deg on this stand needs amplitude %.0f (limit %.0f, integral limit %.0f)\n', o.Step, dz + o.Step * hold1, lim, meta.intMax);
if dz > 0
    print_sim('gains in use, no compensation   ', S1, o.Step);
    print_sim(sprintf('gains in use, compensation %4.0f ', comp), S3, o.Step);
    print_sim(sprintf('suggested,    compensation %4.0f ', comp), S2, o.Step);
else
    print_sim('gains in use', S1, o.Step);
    print_sim('suggested   ', S2, o.Step);
end
print_sim('flight guess on the free model, 10 deg', SF, 10);

R = struct('file', {file}, 'meta', meta, 'rpm', rpm, 'model', M, 'fitPercent', fitPct, 'frf', E, 'valid', true, ...
    'gains', gains, 'check', cur, 'suggested', sug, 'suggestedCheck', sugC, 'comp', comp, ...
    'flightGuess', flt, 'flightCheck', fltC, 'simCurrent', S1, 'simCurrentComp', S3, 'simSuggested', S2, 'simFlight', SF);

% ------------------------------------------------------------------ figures
if ~o.Plot, return; end
f1 = figure('Name', [name ' identification'], 'Color', 'w', 'Position', [40 40 1350 900]);
tl = tiledlayout(f1, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('%s: %s axis at %.0f rpm   b %.2f deg/s^2/amp, stand %.2f Hz, lag %.0f ms, delay %.0f ms', ...
    name, axisName, rpm, M.b, M.fn, M.tau * 1000, M.Td * 1000), 'Interpreter', 'none');

ok = E.relerr < 1;
nexttile(tl); hold on
loglog(E.f(ok), abs(E.G(ok)), '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 10);
loglog(E.f(use), abs(E.G(use)), 'k.', 'MarkerSize', 14);
loglog(fd, abs(standM.G), 'r', 'LineWidth', 1.4);
set(gca, 'XScale', 'log', 'YScale', 'log'); grid on; xlim([0.2 150]); xline(rev, ':', '1/rev');
ylabel('|rate / amplitude|  (deg/s per amp)'); legend('measured (uncertain)', 'measured (used for the fit)', 'model', 'Location', 'southwest');
title('frequency response: magnitude');

nexttile(tl); hold on
plot(t, exc, 'Color', [0.2 0.5 0.9]); plot(t, u, 'k');
grid on; ylabel('amplitude (DShot)'); legend('excitation', 'applied'); title('input'); xlabel('time (s)');

nexttile(tl); hold on
ph = rad2deg(unwrap(angle(E.G(ok)))); phm = rad2deg(unwrap(angle(standM.G)));
ph = ph - 360 * round((interp1(E.f(ok), ph, 3, 'linear', 'extrap') - interp1(fd, phm, 3)) / 360);
semilogx(E.f(ok), ph, '.', 'Color', [0.7 0.7 0.7], 'MarkerSize', 10);
phu = interp1(E.f(ok), ph, E.f(use));
semilogx(E.f(use), phu, 'k.', 'MarkerSize', 14);
semilogx(fd, phm, 'r', 'LineWidth', 1.4);
set(gca, 'XScale', 'log'); grid on; xlim([0.2 150]); ylim([-540 180]); xline(rev, ':');
ylabel('phase (deg)'); title('frequency response: phase');

nexttile(tl); hold on
plot(t, yb, 'k'); plot(t, ymb, 'r', 'LineWidth', 1.1);
grid on; ylabel('rate (deg/s)'); xlabel('time (s)');
legend('measured', 'model'); title(sprintf('rate, %.1f-%.0f Hz band: fit %.0f %%', fitBand, fitPct));

nexttile(tl); hold on
semilogx(E.f(ok), E.coh(ok), 'k.-'); set(gca, 'XScale', 'log'); yline(0.5, ':');
grid on; xlim([0.2 150]); ylim([0 1]); xlabel('Hz'); ylabel('coherence');
title('coherence (1 = response fully explained by the input)');

nexttile(tl); hold on
plot(t, ang - mean(ang), 'k');
angm = cumtrapz(t, ym); plot(t, angm - mean(angm), 'r');
grid on; xlabel('time (s)'); ylabel('angle change (deg)'); legend('measured', 'model'); title('angle');

f2 = figure('Name', [name ' loops'], 'Color', 'w', 'Position', [70 70 1350 900]);
tl2 = tiledlayout(f2, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
cb = [0.1 0.4 0.9];
ttl = sprintf('%s: rate loop and simulated %.1f deg step  (black: gains in use, green: suggested)', name, o.Step);
if dz > 0, ttl = sprintf('%s  blue: gains in use + dead-zone compensation %.0f', ttl, comp); end
title(tl2, ttl, 'Interpreter', 'none');
cg = [0 0.6 0.2];
nexttile(tl2); hold on
plot(fd, abs(cur.L), 'k', 'LineWidth', 1.3); plot(fd, abs(sugC.L), 'Color', cg, 'LineWidth', 1.3);
if ~isempty(standE.f)
    plot(standE.f, abs(cur.Le), 'k.'); plot(standE.f, abs(sugC.Le), '.', 'Color', cg);
end
set(gca, 'XScale', 'log', 'YScale', 'log'); yline(1, ':'); grid on; xlim([0.2 150]); ylim([1e-3 1e2]);
ylabel('|L|'); title('rate loop gain (line: model, dots: measured response)');
nexttile(tl2); hold on
plot(S1.t, S1.sp, '--', 'Color', [0.5 0.5 0.5]); plot(S1.t, S1.ang, 'k', 'LineWidth', 1.3); plot(S2.t, S2.ang, 'Color', cg, 'LineWidth', 1.3);
if dz > 0, plot(S3.t, S3.ang, 'Color', cb, 'LineWidth', 1.1); end
grid on; ylabel('angle (deg)'); title('angle step'); legend('setpoint', 'gains in use', 'suggested', 'Location', 'southeast');
nexttile(tl2); hold on
plot(fd, 1 ./ abs(1 + cur.L), 'k', 'LineWidth', 1.3); plot(fd, 1 ./ abs(1 + sugC.L), 'Color', cg, 'LineWidth', 1.3);
if ~isempty(standE.f)
    plot(standE.f, 1 ./ abs(1 + cur.Le), 'k.'); plot(standE.f, 1 ./ abs(1 + sugC.Le), '.', 'Color', cg);
end
set(gca, 'XScale', 'log'); yline(o.Ms, 'r:', 'limit'); grid on; xlim([0.2 150]); ylim([0 4]);
ylabel('|1 / (1 + L)|'); xlabel('Hz'); title('sensitivity: peaks = frequencies the loop amplifies');
nexttile(tl2); hold on
plot(S1.t, S1.rate, 'k'); plot(S2.t, S2.rate, 'Color', cg);
if dz > 0, plot(S3.t, S3.rate, 'Color', cb); end
grid on; ylabel('rate (deg/s)'); title('rate');
nexttile(tl2); hold on
th2 = linspace(0, 2 * pi, 200); plot(cos(th2), sin(th2), ':', 'Color', [0.6 0.6 0.6]);
plot(real(cur.L), imag(cur.L), 'k', 'LineWidth', 1.2); plot(real(sugC.L), imag(sugC.L), 'Color', cg, 'LineWidth', 1.2);
plot(-1, 0, 'r+', 'MarkerSize', 12, 'LineWidth', 2);
axis equal; xlim([-3 1.5]); ylim([-2.5 2]); grid on; xlabel('Re L'); ylabel('Im L');
title('Nyquist: the curve must stay clear of the red +');
nexttile(tl2); hold on
plot(S1.t, S1.u, 'k'); plot(S2.t, S2.u, 'Color', cg); yline([-lim lim], 'r:');
if dz > 0, plot(S3.t, S3.u, 'Color', cb); yline([-dz dz], ':', 'Color', [0.5 0.5 0.5]); end
grid on; xlabel('time (s)'); ylabel('amplitude (DShot)'); title('cyclic amplitude (red: limit)');
end

% ====================================================================== file
function [meta, d] = read_id(file)
fid = fopen(file, 'r');
if fid < 0, error('cannot open %s', file); end
l1 = fgetl(fid); fclose(fid);
if isempty(l1) || l1(1) ~= '#'
    error('%s is not a cycid recording (IDnnn.CSV). Normal LOGnnn.CSV files are 100 Hz: too slow for this.', file);
end
tok = regexp(l1, '(\w+)=([-+\d.eE]+)', 'tokens');
meta = struct();
for i = 1:numel(tok), meta.(tok{i}{1}) = str2double(tok{i}{2}); end
d = readtable(file, 'NumHeaderLines', 1, 'ReadVariableNames', true, 'Delimiter', ',');
keep = [true; diff(d.t) > 0];
d = d(keep, :);
end

function lim = amp_limit(meta, base)
lim = meta.cycMax;
if meta.baseFrac > 0, lim = min(lim, max(0, meta.baseFrac * (base - 48))); end
end

% ====================================================================== frequency response
function S = frf_sums(u, y, Ts, fc, S)
% Whole-record FFT, summed over logarithmic bands; S accumulates several runs
n = numel(u);
w = ones(n, 1); m = round(0.03 * n);
w(1:m) = 0.5 - 0.5 * cos(pi * (0:m - 1)' / m); w(end - m + 1:end) = flipud(w(1:m));
U = fft((u - mean(u)) .* w); Y = fft((y - mean(y)) .* w);
f = (0:n - 1)' / (n * Ts); df = 1 / (n * Ts);
half = (2:floor(n / 2))';
if isempty(S), z = zeros(size(fc)); S = struct('Suu', z, 'Syy', z, 'Syu', z, 'nb', z); end
for i = 1:numel(fc)
    bw = max(0.07 * fc(i), 2.5 * df);
    idx = half(f(half) >= fc(i) - bw & f(half) < fc(i) + bw);
    S.nb(i) = S.nb(i) + numel(idx);
    S.Suu(i) = S.Suu(i) + sum(abs(U(idx)).^2) / n;
    S.Syy(i) = S.Syy(i) + sum(abs(Y(idx)).^2) / n;
    S.Syu(i) = S.Syu(i) + sum(Y(idx) .* conj(U(idx))) / n;
end
end

function E = frf_finish(S, fc)
% H1 estimate, coherence and the relative standard error of the estimate
E = struct('f', fc, 'G', S.Syu ./ S.Suu, 'coh', abs(S.Syu).^2 ./ (S.Suu .* S.Syy), 'nb', S.nb);
E.relerr = sqrt(max(1 - E.coh, 0) ./ (2 * max(E.nb, 1) .* max(E.coh, 1e-9)));
E.relerr(E.nb < 3 | ~isfinite(E.coh)) = Inf;
end

function th = x2th(x, sgn)
th = [sgn * exp(x(1)), exp(x(2)), exp(x(3)), exp(x(4)), abs(x(5)) / 100];
end

function G = model_frf(th, f)
s = 1j * 2 * pi * f;
G = th(1) * s ./ ((s.^2 + th(2) * s + th(3)) .* (th(4) * s + 1)) .* exp(-s * th(5));
end

function G = free_frf(th, f)
s = 1j * 2 * pi * f;
G = th(1) ./ (s .* (th(4) * s + 1)) .* exp(-s * th(5));
end

function J = fit_cost(x, sgn, E, use)
th = x2th(x, sgn);
r = log(model_frf(th, E.f(use)) ./ E.G(use));
wt = 1 ./ (E.relerr(use).^2 + 0.05^2);
J = sum(wt .* (real(r).^2 + imag(r).^2)) / sum(wt);
% keep the parameters physical
J = J + 10 * max(0, th(5) - 0.08)^2 * 1e4 + max(0, log(th(4) / 0.3))^2 + max(0, log(0.0005 / th(4)))^2 ...
      + max(0, log(sqrt(th(3)) / (2 * pi * 30)))^2 + max(0, log(th(2) / (20 * sqrt(th(3)))))^2;
end

function y = bandf(x, Ts, band)
n = numel(x);
X = fft(x - mean(x));
f = (0:n - 1)' / (n * Ts); f = min(f, 1 / Ts - f);
X(f < band(1) | f > band(2)) = 0;
y = real(ifft(X));
end

% ====================================================================== firmware loop, frequency domain
function H = biquad_frf(c, z1)
H = (c(1) + c(2) * z1 + c(3) * z1.^2) ./ (1 + c(4) * z1 + c(5) * z1.^2);
end

function c = bq_notch(f0, fs, q)
w = 2 * pi * f0 / fs; al = sin(w) / (2 * q); cw = cos(w); a0 = 1 + al;
c = [1 / a0, -2 * cw / a0, 1 / a0, -2 * cw / a0, (1 - al) / a0];
end

function c = bq_lowpass(f0, fs)
w = 2 * pi * f0 / fs; al = sin(w) / (2 * 0.7071); cw = cos(w); a0 = 1 + al;
c = [(1 - cw) / 2 / a0, (1 - cw) / a0, (1 - cw) / 2 / a0, -2 * cw / a0, (1 - al) / a0];
end

function C = filt_coefs(K)
fs = 1 / K.Ts; m = K.meta; C = {};
if m.notch > 0.5 && K.rev > 8
    if K.rev < 0.45 * fs, C{end + 1} = bq_notch(K.rev, fs, m.notchQ); end
    if 2 * K.rev < 0.45 * fs, C{end + 1} = bq_notch(2 * K.rev, fs, m.notchQ); end
end
C{end + 1} = bq_lowpass(min(max(m.lpf, 5), 0.45 * fs), fs);
end

function P = loop_parts(f, K)
% everything in the rate loop except the plant and the gains
Ts = K.Ts; z1 = exp(-1j * 2 * pi * f * Ts);
F = ones(size(f)); C = filt_coefs(K);
for i = 1:numel(C), F = F .* biquad_frf(C{i}, z1); end
a = Ts / (Ts + 1 / (2 * pi * K.meta.lpf));
P.F = F;
P.I = Ts ./ (1 - z1);                                   % integrator
P.D = a * (1 - z1) / Ts ./ (1 - (1 - a) * z1);          % filtered derivative
x = pi * f * Ts;
P.zoh = exp(-1j * x) .* sin(x) ./ x;                    % amplitude held for one sample
P.s = 1j * 2 * pi * f;
end

function c = check_gains(g, standM, standE, K)
% g = [AngKp Kp Ki Kd]
P = loop_parts(standM.f, K);
Cpi = g(2) + g(3) * P.I;
c.f = standM.f;
c.L = standM.G .* P.zoh .* P.F .* (Cpi + g(4) * P.D);
[c.fc, c.pm, c.gm, c.fgm] = margins(c.L, c.f);
c.Ms = max(1 ./ abs(1 + c.L));
[~, i] = max(1 ./ abs(1 + c.L)); c.fMs = c.f(i);
c.stable = nyquist_stable(c.L);
c.Le = []; c.MsMeas = NaN; c.fMsMeas = NaN;
if ~isempty(standE.f)
    Pe = loop_parts(standE.f, K);
    c.Le = standE.G .* Pe.zoh .* Pe.F .* (g(2) + g(3) * Pe.I + g(4) * Pe.D);
    [c.MsMeas, i] = max(1 ./ abs(1 + c.Le)); c.fMsMeas = standE.f(i);
end
% angle loop: angle = integral of the rate
T = standM.G .* P.zoh .* Cpi ./ (1 + c.L);
c.La = g(1) * T ./ P.s;
[c.fcA, c.pmA, c.gmA] = margins(c.La, c.f);
c.MsA = max(1 ./ abs(1 + c.La));
c.stableA = nyquist_stable(c.La);
end

function ok = nyquist_stable(L)
% open loop has no unstable poles (at most integrators): stable if the curve does not
% encircle -1. Count the net crossings of the real axis left of -1.
re = real(L); im = imag(L);
n = 0;
for i = 1:numel(L) - 1
    if im(i) * im(i + 1) < 0
        x = re(i) - im(i) * (re(i + 1) - re(i)) / (im(i + 1) - im(i));
        if x < -1, n = n + sign(im(i + 1) - im(i)); end
    end
end
ok = n == 0;
end

function [fc, pm, gm, fgm] = margins(L, f)
% worst phase margin over all gain crossovers, smallest gain margin over all phase crossovers
mag = abs(L); ph = rad2deg(unwrap(angle(L)));
fc = NaN; pm = Inf; gm = Inf; fgm = NaN;
for k = find((mag(1:end - 1) - 1) .* (mag(2:end) - 1) < 0)'
    p = abs(mod(ph(k), 360) - 180);                   % distance of the phase from -180 deg
    if p < pm, pm = p; fc = f(k); end
end
x = (ph + 180) / 360;
for k = find(floor(x(1:end - 1)) ~= floor(x(2:end)))'
    if 1 / mag(k) < gm, gm = 1 / mag(k); fgm = f(k); end
end
end

function print_check(c)
st = {'UNSTABLE', 'stable'};
xo = @(fc, pm) ternary(isnan(fc), 'no crossover (loop gain below 1 everywhere)', sprintf('crossover %.2f Hz, phase margin %.0f deg', fc, pm));
fprintf('rate loop : %s, %s, gain margin x%.1f (at %.0f Hz), Ms %.2f (peak at %.1f Hz)\n', ...
    st{c.stable + 1}, xo(c.fc, c.pm), c.gm, c.fgm, c.Ms, c.fMs);
if ~isnan(c.MsMeas)
    fprintf('            with the measured response: Ms %.2f at %.0f Hz%s\n', c.MsMeas, c.fMsMeas, ...
        ternary(c.MsMeas > 2.5, '   <-- the loop amplifies this frequency strongly (vibration / chatter)', ''));
end
fprintf('angle loop: %s, %s, gain margin x%.1f, Ms %.2f\n', ...
    st{c.stableA + 1}, xo(c.fcA, c.pmA), c.gmA, c.MsA);
end

function g = design_gains(standM, standE, K, MsMax, MsAMax)
% Largest integral gain with the rate-loop sensitivity below MsMax (model and measured
% response), searched along rays Ki = rho * Kp from zero gain (stays in the stable region).
P = loop_parts(standM.f, K);
P0 = standM.G .* P.zoh .* P.F;
hasE = ~isempty(standE.f);
if hasE, Pe = loop_parts(standE.f, K); P0e = standE.G .* Pe.zoh .* Pe.F; end
kps = logspace(-1.5, 2, 141);
bestKi = -1; g = [0 0 0 0];
for rho = logspace(-0.5, 2, 26)
    X = P0 .* (1 + rho * P.I);
    kpOk = 0;
    for kp = kps
        ms = max(1 ./ abs(1 + kp * X));
        if hasE, ms = max(ms, max(1 ./ abs(1 + kp * P0e .* (1 + rho * Pe.I)))); end
        if ms > MsMax, break; end
        kpOk = kp;
    end
    if kpOk * rho > bestKi, bestKi = kpOk * rho; g(2) = kpOk; g(3) = kpOk * rho; end
end
g(3) = min(g(3), 500);
g = design_angle(g, standM, K, MsAMax);
end

function g = design_angle(g, standM, K, MsAMax)
% largest angle gain with the angle-loop sensitivity below MsAMax, for the given rate gains
P = loop_parts(standM.f, K);
P0 = standM.G .* P.zoh .* P.F;
Cpi = g(2) + g(3) * P.I;
T = standM.G .* P.zoh .* Cpi ./ (1 + P0 .* Cpi) ./ P.s;
g(1) = 0.1;
for ka = logspace(-1, log10(20), 80)
    if max(1 ./ abs(1 + ka * T)) > MsAMax, break; end
    g(1) = ka;
end
g = [round(g(1), 2), round(g(2), 2), round(g(3), 2), 0];
end

function [g, S] = limit_chatter(g, plant, K, noise, step, lim, nl, maxSd, standM, MsAMax)
% lower the rate gains until the gyro vibration no longer shakes the cyclic amplitude too much
for it = 1:14
    S = sim_loop(plant, g, K, noise, step, lim, nl);
    if chatter_sd(S) <= maxSd, break; end
    g(2:3) = 0.8 * g(2:3);
    g = design_angle(g, standM, K, MsAMax);
end
end

function sd = chatter_sd(S)
i0 = find(S.sp > 0, 1);
uh = S.u(i0 + 1000:end);
sd = std(uh - movmean(uh, 200));
end

function N = df_gain(r)
% describing function of a dead zone: gain seen by a sine of amplitude A, r = dead zone / A
if r >= 1, N = 0; else, N = 1 - 2 / pi * (asin(r) + r * sqrt(1 - r^2)); end
end

% ====================================================================== time simulation
function plant = make_plant(sysc, Td, Ts)
sd = c2d(ss(sysc), Ts, 'zoh');
plant = struct('A', sd.A, 'B', sd.B, 'C', sd.C, 'D', sd.D, 'nd', max(0, round(Td / Ts)));
end

function S = sim_loop(plant, g, K, noise, step, lim, nl)
% The firmware cyclic loop (cycMode 3) on one axis: 1 kHz, same filters, PID and limits
Ts = K.Ts; m = K.meta; N = round(4 / Ts);
C = filt_coefs(K); nf = numel(C); zf = zeros(nf, 2);
x = zeros(size(plant.A, 1), 1); ubuf = zeros(plant.nd + 1, 1);
a = Ts / (Ts + 1 / (2 * pi * m.lpf));
ang = 0; integ = 0; dF = 0; prevRf = 0;
S = struct('t', (0:N - 1)' * Ts, 'ang', zeros(N, 1), 'rate', zeros(N, 1), 'u', zeros(N, 1), 'sp', zeros(N, 1));
nn = numel(noise);
for k = 1:N
    rate = plant.C * x + plant.D * ubuf(1);
    gyro = rate + noise(mod(k - 1, nn) + 1);
    ang = ang + rate * Ts;
    % filters
    rf = gyro;
    for i = 1:nf
        c = C{i};
        yb = c(1) * rf + zf(i, 1);
        zf(i, 1) = c(2) * rf - c(4) * yb + zf(i, 2);
        zf(i, 2) = c(3) * rf - c(5) * yb;
        rf = yb;
    end
    dF = dF + a * ((rf - prevRf) / Ts - dF); prevRf = rf;
    % angle P + rate PID
    sp = step * (k * Ts >= 0.5);
    rsp = min(max(g(1) * (sp - ang), -m.maxRate), m.maxRate);
    e = rsp - rf;
    raw = g(2) * e + integ - g(4) * dF;
    ni = min(max(integ + g(3) * e * Ts, -m.intMax), m.intMax);
    if ~(abs(raw) > lim && e * raw > 0), integ = ni; end
    uc = g(2) * e + integ - g(4) * dF;
    uc = uc + nl.comp * uc / (abs(uc) + nl.w);              % dead-zone compensation (controller side)
    ua = min(max(uc, -lim), lim);
    v = sign(ua) * max(abs(ua) - nl.dz, 0);                 % rotor dead zone
    % plant with delay
    ubuf = [ubuf(2:end); v];
    x = plant.A * x + plant.B * ubuf(1);
    S.ang(k) = ang; S.rate(k) = rate; S.u(k) = ua; S.sp(k) = sp;
end
end

function print_sim(label, S, step)
i0 = find(S.sp > 0, 1); y = S.ang(i0:end); t = S.t(i0:end) - S.t(i0);
fin = mean(y(end - 500:end));
r = find(y >= 0.9 * step, 1);
rise = NaN; if ~isempty(r), rise = t(r); end
fprintf('%s: reaches 90 %% in %s, overshoot %.0f %%, final %.1f deg, amplitude chatter sd %.0f (peak |amp| %.0f)\n', ...
    label, ternary(isnan(rise), 'never', sprintf('%.2f s', rise)), max(0, 100 * (max(y) - step) / step), fin, chatter_sd(S), max(abs(S.u)));
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end

% ====================================================================== demo recording
function files = make_demo()
% Synthetic stand: spring 1.2 Hz, lag 15 ms, delay 12 ms, a frame resonance at 34 Hz, rotor vibration.
% Two runs, as recommended on the real stand: slow chirp 0.3-8 Hz, fast chirp 6-45 Hz.
Ts = 0.001; rng(1);
b = 0.9; c = 6; k = (2 * pi * 1.2)^2; tau = 0.015; Td = 0.012; wr = 2 * pi * 34; zr = 0.04;
G = tf(b * [1 0], conv([1 c k], [tau 1])) * (1 + tf(1.5 * [2 * zr * wr 0], [1 2 * zr * wr wr^2]));
runs = [150 0.3 8; 250 6 45]; dur = 14; lead = 0.5; rpm = 3000; rev = rpm / 60;
files = cell(1, 2);
for r = 1:2
    amp = runs(r, 1); f0 = runs(r, 2); f1 = runs(r, 3);
    t = (0:Ts:dur + 2 * lead)'; te = t - lead;
    kk = f1 / f0; env = min(1, min(te, dur - te) / 0.2);
    exc = amp * env .* sin(2 * pi * f0 * dur / log(kk) * (kk.^(te / dur) - 1));
    exc(te < 0 | te >= dur) = 0;
    nd = round(Td / Ts);
    rate = lsim(G, [zeros(nd, 1); exc(1:end - nd)], t);
    ang = cumtrapz(t, rate);
    gyro = rate + 15 * sin(2 * pi * rev * t + 1) + 8 * sin(2 * pi * 2 * rev * t) + 2 * randn(size(t));
    files{r} = fullfile(tempdir, sprintf('ID_DEMO%d.CSV', r));
    fid = fopen(files{r}, 'w');
    fprintf(fid, ['# fw=demo axis=1 type=0 amp=%d f0=%.3f f1=%.3f dur=%.2f lead=%.2f mode=0 angKp=3.14 rateKp=35.6 rateKi=58.7 ' ...
        'rateKd=0 lpf=40 notch=1 notchQ=3 cycMax=800 baseFrac=0.8 intMax=400 maxRate=120 maxAngle=15 phase=-126\n'], amp, f0, f1, dur, lead);
    fprintf(fid, 't,u,exc,rate,ratef,angle,rsp,rate2,rpm,base\n');
    fprintf(fid, '%.4f,%d,%d,%.1f,%.1f,%.2f,%.1f,%.1f,%d,%d\n', ...
        [t, round(exc), round(exc), gyro, gyro, ang, zeros(numel(t), 2), rpm * ones(numel(t), 1), 1250 * ones(numel(t), 1)]');
    fclose(fid);
end
fprintf('demo recordings in %s (true b %.2f, stand %.1f Hz, lag %.0f ms, delay %.0f ms, resonance 34 Hz)\n', ...
    tempdir, b, 1.2, tau * 1000, Td * 1000);
end
