%% ROTOR_SYSID_DESIGN  System identification + roll controller design
%
% Swashplateless rotor roll rig (Teensy 4.1, roll_closed_loop firmware).
%
%  1. Loads the open-loop step CSVs saved by rotor_gui.py
%  2. Fits   P(s) = b*exp(-tau*s) / ((ta*s+1)(s^2 + c*s + k))
%     to every file and jointly to all files (amp -> measured roll, deg)
%  3. Designs controllers with pidtune and checks them on the exact
%     firmware loop structure:
%        u = (Kp + Ki/s)*(r - Fa*y) - Kd*Fr*(rate)
%        Fa = angle low-pass, Fr = notches(1x,2x rotor) * rate low-pass
%  4. Plots the fits, controller frequency responses, Bode with gain /
%     phase margins, closed-loop step responses and controller output.
%
% Compared: the gains in the CSV header (CURRENT) and the robust PID.
%
% Roll signal used for the fit:
%   The firmware roll estimate can be corrupted by vibration at high RPM
%   (accelerometer clipping pulls the complementary filter off). When the
%   gyro works and the integrated gyro disagrees with the estimate, the
%   integrated gyro (bias removed) is used as the true roll.
%
% Amplitude clipping:
%   The firmware clamps base + amp*cos() to 48 .. maxthr. A step larger
%   than the headroom is clipped, so its once-per-rev part is smaller than
%   commanded. The input is scaled to that effective amplitude.
%
% Requires: Control System Toolbox (base MATLAB fminsearch for the fit).

clear; clc; close all;

%% ---------------- USER SETTINGS ----------------

% Folder with the step CSVs. Environment variable ROTOR_STEP_DIR overrides it.
dataDir = fullfile(getenv('USERPROFILE'), 'Downloads');

if ~isempty(getenv('ROTOR_STEP_DIR'))
    dataDir = getenv('ROTOR_STEP_DIR');
end

dataFiles = dir(fullfile(dataDir, 'step_*.csv'));
dataFiles = dataFiles(~contains({dataFiles.name}, 'analysis'));

outDir = fullfile(dataDir, 'rotor_matlab_results');

rollSource     = 'auto'; % 'auto', 'gyro' or 'estimate'
targetStepDeg  = 5;      % closed-loop step size to simulate (reduced if out of reach)
pmMin          = 45;    % minimum phase margin on every model, deg
gmMinDb        = 6;     % minimum gain margin on every model, dB
MsMax          = 2.0;   % max |1/(1+L)| (robustness)
MtMax          = 1.3;   % max |target -> roll| (limits overshoot)
minR2          = 0.9;   % files whose own fit is worse are left out of the robustness set

if ~exist(outDir, 'dir'); mkdir(outDir); end

assert(~isempty(dataFiles), 'No step_*.csv files found in %s', dataDir);

%% ---------------- LOAD DATA ----------------

dt = 1e-3;
runs = struct([]);

for i = 1:numel(dataFiles)

    f = fullfile(dataFiles(i).folder, dataFiles(i).name);
    [meta, M] = readStepFile(f);

    t = M(:,1); amp = M(:,2); roll = M(:,3); rate = M(:,4); rpm = M(:,5);

    % Uniform 1 kHz grid: amp held (it is a step), roll interpolated
    tu = (t(1):dt:t(end))';

    r = struct();
    r.index = i;
    r.name = dataFiles(i).name;
    r.meta = meta;
    r.t    = tu - tu(1);
    r.u    = interp1(t, amp,  tu, 'previous', 'extrap');
    r.rateFlat = std(rate) < 0.1;
    r.rotorHz  = mean(abs(rpm)) / 60;

    rollEstimate = interp1(t, roll, tu, 'linear', 'extrap');
    rateU        = interp1(t, rate, tu, 'linear', 'extrap');

    on  = abs(r.u) > 0.5;
    pre = 1:find(on, 1) - 1;

    % True roll from the gyro: remove the bias seen while at rest, integrate
    rollGyro = cumsum(rateU - mean(rateU(pre))) * dt;
    rollGyro = rollGyro - mean(rollGyro(pre)) + mean(rollEstimate(pre));

    r.yEstimate = rollEstimate;
    r.yGyro     = rollGyro;
    r.mismatch  = sqrt(mean((rollEstimate - rollGyro).^2));

    useGyro = ~r.rateFlat && (strcmp(rollSource, 'gyro') || ...
              (strcmp(rollSource, 'auto') && r.mismatch > 3));

    if useGyro
        r.y = rollGyro;
        r.ySource = 'integrated gyro';
    else
        r.y = rollEstimate;
        r.ySource = 'firmware estimate';
    end

    r.y0 = mean(r.y(pre));

    % Clipping: once-per-rev part of a cosine clipped at the throttle limits
    commanded = abs(meta.amp);
    headroom  = min(meta.base - 48, meta.maxthr - meta.base);

    r.headroom  = headroom;
    r.clipRatio = clippedFundamental(commanded, meta.base - 48, meta.maxthr - meta.base) / commanded;

    r.u = r.u * r.clipRatio;

    if isempty(runs)
        runs = r;
    else
        runs(i) = r;
    end

    fprintf('Loaded %-30s amp %+5.0f  base %4.0f  %4.0f RPM  phase0 %.0f  sign %+d\n', ...
            r.name, meta.amp, meta.base, r.rotorHz * 60, meta.phase0, meta.sign);

    if r.clipRatio < 0.999
        fprintf('       amp %.0f > headroom %.0f: clipped, effective once-per-rev amp %.0f (%.0f%%)\n', ...
                commanded, headroom, commanded * r.clipRatio, 100 * r.clipRatio);
    end

    fprintf('       roll used: %s (estimate vs gyro RMS difference %.1f deg)\n', ...
            r.ySource, r.mismatch);
end

if any([runs.rateFlat])
    fprintf(['\n*** Gyro rate column is flat in the data: readMPU6050() must request 10 bytes\n' ...
             '    (accel 6 + temperature 2 + gyro X 2). The measured roll is accelerometer-only,\n' ...
             '    so the identified model includes that extra sensor lag. ***\n']);
end

if any([runs.mismatch] > 3 & ~[runs.rateFlat])
    fprintf(['\n*** The firmware roll estimate disagrees with the integrated gyro (RMS > 3 deg).\n' ...
             '    Vibration is corrupting the accelerometer part of the estimate. Fix that\n' ...
             '    before closing the loop (alpha closer to 1, larger accel range, DLPF 3-4,\n' ...
             '    soft-mount the IMU). The design below assumes the TRUE roll. ***\n']);
end

%% ---------------- SYSTEM IDENTIFICATION ----------------

fprintf('\nFitting individual models ...\n');

for i = 1:numel(runs)
    runs(i).fit = fitModel(runs(i), dt);
    printModel(runs(i).name, runs(i).fit);
end

fprintf('\nFitting one joint model to all files ...\n');

joint = fitModel(runs, dt);
printModel('JOINT (used for design)', joint);

s = tf('s');

% Settings of the most recent file (filters, gains, sign, limits)
[~, newest] = max([dataFiles.datenum]);
meta0   = runs(newest).meta;
rotorHz = mean([runs.rotorHz]);

% The controller sees  sign * P  (the firmware multiplies its output by sign).
% It must push the right way: sign * b > 0.
controlSign = meta0.sign;

if controlSign * joint.b < 0
    fprintf(['\n*** With control sign %+d a positive controller output rolls the rig the WRONG\n' ...
             '    way - type ''flip'' in the firmware. The design below assumes you did. ***\n'], ...
            controlSign);
    controlSign = -controlSign;
end

Pjoint = controlSign * plantTf(joint);

% Robustness set: the joint model plus every file whose own fit is good.
% A badly fitted file (drift, disturbance) would only distort the design.
goodFit = arrayfun(@(r) r.fit.r2 >= minR2, runs);

for i = find(~goodFit)
    fprintf('Excluded from the robustness set (R^2 %.2f < %.2f): %s\n', ...
            runs(i).fit.r2, minR2, runs(i).name);
end

Pall = [{Pjoint}, arrayfun(@(r) controlSign * plantTf(r.fit), runs(goodFit), 'UniformOutput', false)];
modelNames = [{'joint model'}, {runs(goodFit).name}];

%% ---------------- AMPLITUDE LIMITS ----------------

% Usable amplitude: amax and the throttle headroom around the base
headroom = min(meta0.base - 48, meta0.maxthr - meta0.base);
ampLimit = min(meta0.amax, headroom);

staticGain = abs(joint.b / joint.k);              % deg per amp (k > 0: pendulum rig)
reachable  = ampLimit * staticGain;

fprintf('\n================ AMPLITUDE LIMITS ================\n');
fprintf('Base %g, max throttle %g -> headroom +/-%.0f; amax %g -> usable amp +/-%.0f\n', ...
        meta0.base, meta0.maxthr, headroom, meta0.amax, ampLimit);
fprintf('Largest steady roll that amplitude can hold: about %.1f deg\n', reachable);

stepAmps = arrayfun(@(r) r.meta.amp, runs);

if any(abs(stepAmps) > headroom)
    fprintf('Step tests used amp up to %.0f: above the headroom, so they were clipped.\n', ...
            max(abs(stepAmps)));
    fprintf('Keep |amp| <= %.0f at base %g (or lower the base) for clean steps.\n', ...
            headroom, meta0.base);
end

if targetStepDeg > 0.6 * reachable
    targetStepDeg = round(0.6 * reachable, 1);
    fprintf('Simulated target step reduced to %.1f deg (60%% of the reachable roll).\n', targetStepDeg);
end

%% ---------------- FIRMWARE FILTERS ----------------

Fa = butter2(meta0.anglpf);                       % angle low-pass (P and I path)

%% ---------------- CONTROLLER DESIGN ----------------

% Robust search on the exact firmware loop: maximise tracking bandwidth
% while EVERY identified model keeps peak sensitivity <= MsMax, tracking
% peak <= MtMax, PM >= pmMin and GM >= gmMinDb. (pidtune returns pure-I
% designs for this lightly damped, delayed plant, so it is not used.)

fprintf('\nDesigning controllers (robust over all %d test models) ...\n', numel(Pall));

gyroWorks = ~any([runs.rateFlat]);

% --- Robust PID (PI only if the gyro does not work) ---
pid = designRobust(gyroWorks, Pall, Fa, rotorHz, meta0.ratelpf, MsMax, MtMax, pmMin, gmMinDb);

% --- CURRENT gains from the CSV header (Kd only acts with a working gyro) ---
cur = struct('Kp', meta0.kp, 'Ki', meta0.ki, 'Kd', meta0.kd * gyroWorks, 'ratelpf', meta0.ratelpf);

designs = {cur, pid};
names   = {sprintf('Current (kp %.3g ki %.3g kd %.3g)', cur.Kp, cur.Ki, cur.Kd), ...
           sprintf('Robust PID (kp %.3g ki %.3g kd %.3g)', pid.Kp, pid.Ki, pid.Kd)};
colors  = {[0.55 0.55 0.55], [0 0.45 0.74]};

%% ---------------- ANALYSIS OF EACH DESIGN ----------------

fprintf('\n================ CONTROLLER RESULTS ================\n');

res = cell(size(designs));

for i = 1:numel(designs)

    d = designs{i};

    [L, Cr, Cy] = firmwareLoop(d, Pjoint, Fa, rotorHz);

    m = allmargin(L);

    [gm, pm, wcg, wcp] = margin(L);

    Tr = feedback(Pjoint, Cy) * Cr;                   % target -> roll
    Ur = Cr * feedback(1, Cy * Pjoint);              % target -> amp

    % Worst case over the individual test models
    worstPm = inf; worstGm = inf; allStable = true;

    for j = 1:numel(Pall)
        [gmj, pmj] = margin(firmwareLoop(d, Pall{j}, Fa, rotorHz));
        mj = allmargin(firmwareLoop(d, Pall{j}, Fa, rotorHz));
        worstPm = min(worstPm, pmj);
        worstGm = min(worstGm, 20*log10(gmj));
        allStable = allStable && mj.Stable;
    end

    res{i} = struct('L', L, 'Tr', Tr, 'Ur', Ur, 'Cy', Cy, 'stable', m.Stable, ...
                    'gmDb', 20*log10(gm), 'pm', pm, 'wcpHz', wcp/(2*pi), ...
                    'wcgHz', wcg/(2*pi), 'worstPm', worstPm, 'worstGm', worstGm, ...
                    'allStable', allStable);

    fprintf('\n%s\n', names{i});
    fprintf('  closed loop: %s (all %d test models: %s)\n', ...
            stableText(m.Stable), numel(Pall), stableText(allStable));
    fprintf('  phase margin %.1f deg at %.2f Hz   gain margin %.1f dB at %.2f Hz\n', ...
            pm, wcp/(2*pi), 20*log10(gm), wcg/(2*pi));
    fprintf('  worst case over test models: PM %.1f deg, GM %.1f dB\n', worstPm, worstGm);

    if m.Stable
        si = stepinfo(Tr * targetStepDeg, 'SettlingTimeThreshold', 0.05);
        [u, ~] = step(Ur * targetStepDeg, 6);
        fprintf('  %g deg step: rise %.2f s, overshoot %.0f%%, settle (5%%) %.2f s\n', ...
                targetStepDeg, si.RiseTime, si.Overshoot, si.SettlingTime);
        fprintf('  controller output: max %+.0f  min %+.0f  (limit +/-%.0f)%s\n', ...
                max(u), min(u), ampLimit, ternary(max(abs(u)) > ampLimit, '  SATURATES', ''));
        fprintf('  largest target step without saturating: about %.1f deg\n', ...
                targetStepDeg * ampLimit / max(abs(u)));
        res{i}.uMax = max(u);
        res{i}.uMin = min(u);
    end
end

fprintf('\n================ FIRMWARE COMMANDS ================\n');
fprintf('Robust PID:  kp %.3f   ki %.3f   kd %.3f   (ratelpf %.0f, anglpf %.0f)\n', ...
        pid.Kp, pid.Ki, pid.Kd, pid.ratelpf, meta0.anglpf);
fprintf('Amp limits:  amax %.0f   ilim %.0f   (at base %g)\n', ampLimit, ampLimit, meta0.base);

%% ---------------- PLOTS ----------------

% 1. Identification
fig1 = figure('Name', 'System identification', 'Position', [60 60 1100 300*numel(runs)]);
tl = tiledlayout(numel(runs), 1, 'TileSpacing', 'compact');

for i = 1:numel(runs)
    nexttile; hold on; grid on;
    yJ = simulateModel(joint, runs(i), dt);
    yI = simulateModel(runs(i).fit, runs(i), dt);
    if strcmp(runs(i).ySource, 'integrated gyro')
        plot(runs(i).t, runs(i).yEstimate, 'Color', [0.85 0.6 0.6], ...
             'DisplayName', 'firmware roll estimate (not used)');
    end
    plot(runs(i).t, runs(i).y, 'Color', [0.45 0.45 0.45], 'DisplayName', ['measured: ' runs(i).ySource]);
    plot(runs(i).t, yI, 'LineWidth', 1.4, 'DisplayName', sprintf('own fit (R^2 %.3f)', runs(i).fit.r2));
    plot(runs(i).t, yJ, '--', 'LineWidth', 1.4, 'DisplayName', 'joint model');
    ylabel('roll [deg]');
    yyaxis right; plot(runs(i).t, runs(i).u, ':k', 'DisplayName', 'effective amp'); ylabel('amp');
    title(sprintf('%s   (amp %+g, base %g)', runs(i).name, runs(i).meta.amp, runs(i).meta.base), ...
          'Interpreter', 'none');
    legend('Location', 'best');
end

xlabel(tl, 'time [s]');
title(tl, sprintf(['Joint model: f_n %.2f Hz, \\zeta %.2f, gain %.4f deg/amp, ' ...
                   '\\tau %.0f ms, t_a %.0f ms'], joint.fn, joint.zeta, joint.b/joint.k, ...
                   joint.tau*1e3, joint.ta*1e3));

% 2. Controller frequency responses (feedback path Cy)
fig2 = figure('Name', 'Controller frequency response', 'Position', [80 80 900 650]);
bopt = bodeoptions; bopt.FreqUnits = 'Hz'; bopt.Grid = 'on'; bopt.XLim = [0.05 100];
hold on;
for i = 1:numel(designs)
    bodeplot(res{i}.Cy, bopt);
end
legend(names, 'Location', 'southwest');
title('Controller C_y(s): (K_p + K_i/s) F_a + K_d s F_r   (amp per deg)');

% 3-5. Margins (one figure per design, MATLAB margin plot)
marginFigs = gobjects(numel(designs), 1);
for i = 1:numel(designs)
    marginFigs(i) = figure('Name', ['Margins - ' names{i}], 'Position', [100+30*i 100 900 650]);
    % 0.1 - 200 rad/s: above that the phase is only the delay winding down
    margin(res{i}.L, {0.1, 200});
    grid on;
    annotation(marginFigs(i), 'textbox', [0.05 0.0 0.9 0.04], 'EdgeColor', 'none', ...
               'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'String', ...
               sprintf('%s  |  GM %.1f dB @ %.2f Hz, PM %.1f deg @ %.2f Hz, %s', names{i}, ...
                       res{i}.gmDb, res{i}.wcgHz, res{i}.pm, res{i}.wcpHz, stableText(res{i}.stable)));
end

% 6. Open-loop Bode comparison
fig6 = figure('Name', 'Open-loop comparison', 'Position', [120 120 900 650]);

% Plain axes over the loop-shaping range (the delay makes the phase run
% off far above it, which hides the crossover region)
fLoop = logspace(log10(0.05), log10(20), 800);

tl = tiledlayout(2, 1, 'TileSpacing', 'compact');
axMag = nexttile; hold on; grid on;
axPh  = nexttile; hold on; grid on;

for i = 1:numel(designs)
    Lr = squeeze(freqresp(res{i}.L, 2*pi*fLoop));
    semilogx(axMag, fLoop, 20*log10(abs(Lr)), 'LineWidth', 1.5, 'Color', colors{i});
    semilogx(axPh, fLoop, unwrap(angle(Lr))*180/pi, 'LineWidth', 1.5, 'Color', colors{i});
    xline(axMag, res{i}.wcpHz, ':', 'Color', colors{i}, 'HandleVisibility', 'off');
end

set([axMag axPh], 'XScale', 'log', 'XLim', [0.05 20]);
yline(axMag, 0, 'k', 'HandleVisibility', 'off');
yline(axPh, -180, 'k', '-180', 'HandleVisibility', 'off');
ylim(axMag, [-60 60]);
ylabel(axMag, '|L| [dB]'); ylabel(axPh, 'phase L [deg]');
xlabel(axPh, 'frequency [Hz]');
legend(axMag, names, 'Location', 'southwest');
title(tl, 'Open loop L = C_y P  (dotted: gain crossover; phase margin = distance above -180)');

% 7. Closed-loop step + controller output
fig7 = figure('Name', 'Closed-loop response', 'Position', [140 140 1000 700]);
tl = tiledlayout(2, 1, 'TileSpacing', 'compact');

tSim = (0:dt:6)';

nexttile; hold on; grid on;
for i = 1:numel(designs)
    if res{i}.stable
        y = step(res{i}.Tr * targetStepDeg, tSim);
        plot(tSim, y, 'LineWidth', 1.6, 'Color', colors{i}, 'DisplayName', names{i});
    else
        plot(nan, nan, 'Color', colors{i}, 'DisplayName', [names{i} ' - UNSTABLE']);
    end
end
yline(targetStepDeg, ':k', 'target', 'HandleVisibility', 'off');
ylabel('roll [deg]'); legend('Location', 'southeast');
title(sprintf('Closed-loop response to a %g deg target step (linear model)', targetStepDeg));

nexttile; hold on; grid on;
for i = 1:numel(designs)
    if res{i}.stable
        u = step(res{i}.Ur * targetStepDeg, tSim);
        plot(tSim, u, 'LineWidth', 1.6, 'Color', colors{i});
    end
end
yline([ampLimit -ampLimit], '--r', sprintf('amp limit +/-%.0f', ampLimit));
ylabel('controller output amp'); xlabel(tl, 'time [s]');
title(sprintf('Controller output (cyclic amplitude), robust PID: max %+.0f, min %+.0f', ...
              res{end}.uMax, res{end}.uMin));

% 8. Robustness: PID on every individual test model
fig8 = figure('Name', 'Robustness', 'Position', [160 160 900 450]);
hold on; grid on;
for j = 1:numel(Pall)
    [~, Cr, Cy] = firmwareLoop(pid, Pall{j}, Fa, rotorHz);
    y = step(feedback(Pall{j}, Cy) * Cr * targetStepDeg, tSim);
    plot(tSim, y, 'LineWidth', 1.4, 'DisplayName', modelNames{j});
end
yline(targetStepDeg, ':k', 'HandleVisibility', 'off');
legend('Location', 'southeast', 'Interpreter', 'none');
xlabel('time [s]'); ylabel('roll [deg]');
title('Robust PID on every model in the robustness set');

% Save
figs  = [fig1, fig2, marginFigs', fig6, fig7, fig8];
fname = [{'1_identification', '2_controller_bode'}, ...
         arrayfun(@(i) sprintf('3_margins_%d', i), 1:numel(designs), 'UniformOutput', false), ...
         {'4_open_loop_compare', '5_closed_loop_step', '6_robustness'}];

for i = 1:numel(figs)
    exportgraphics(figs(i), fullfile(outDir, [fname{i} '.png']), 'Resolution', 130);
end

fprintf('\nFigures saved to %s\n', outDir);

%% ================= LOCAL FUNCTIONS =================

function out = ternary(c, a, b)
    if c; out = a; else; out = b; end
end

function a1 = clippedFundamental(A, roomBelow, roomAbove)
% Once-per-rev amplitude of A*cos() after clipping at -roomBelow / +roomAbove
    theta = linspace(0, 2*pi, 4001);
    theta(end) = [];
    w = min(max(A * cos(theta), -roomBelow), roomAbove);
    a1 = 2 * mean(w .* cos(theta));
end

function txt = stableText(flag)
    if flag; txt = 'STABLE'; else; txt = 'UNSTABLE'; end
end

function [meta, M] = readStepFile(f)
% Header "# STEP_BEGIN,amp=..,base=..,..." then "t_s,amp,roll_deg,rate_dps,rpm"

    fid = fopen(f, 'r');
    header = fgetl(fid);
    fclose(fid);

    meta = struct('amp', nan, 'base', 600, 'phase0', nan, 'anglpf', 10, ...
                  'ratelpf', 20, 'kp', 0, 'ki', 0, 'kd', 0, 'sign', 1, ...
                  'maxthr', 1800, 'amax', 300);

    tokens = regexp(header, '(\w+)=([-\d.]+)', 'tokens');

    for k = 1:numel(tokens)
        meta.(tokens{k}{1}) = str2double(tokens{k}{2});
    end

    M = readmatrix(f, 'NumHeaderLines', 2);
    M = M(all(isfinite(M), 2), :);
end

function P = plantTf(m)
    s = tf('s');
    P = m.b / ((m.ta*s + 1) * (s^2 + m.c*s + m.k));
    P.InputDelay = m.tau;
end

function F = butter2(fc)
% Same 2nd-order Butterworth as the firmware (0 = off)
    s = tf('s');
    if fc <= 0
        F = tf(1);
    else
        w = 2*pi*fc;
        F = w^2 / (s^2 + sqrt(2)*w*s + w^2);
    end
end

function N = notch(f0)
% Same notch as the firmware (Q = 2, off below 5 Hz)
    s = tf('s');
    if f0 < 5
        N = tf(1);
    else
        w = 2*pi*f0;
        N = (s^2 + w^2) / (s^2 + w/2*s + w^2);
    end
end

function [L, Cr, Cy] = firmwareLoop(d, P, Fa, rotorHz)
% Firmware: u = (Kp + Ki/s)(r - Fa*y) - Kd*Fr*rate,  rate = s*y
    s  = tf('s');
    Fr = notch(rotorHz) * notch(2*rotorHz) * butter2(d.ratelpf);
    Cr = d.Kp + d.Ki/s;
    Cy = Cr * Fa + d.Kd * s * Fr;
    L  = Cy * P;
end

function best = designRobust(useD, Pall, Fa, rotorHz, ratelpf, MsMax, MtMax, pmMin, gmMinDb)
% Grid search on frequency responses, then exact margin checks.
% Objective: highest worst-case tracking bandwidth (|T| = 0.707).

    f = logspace(-2, 2, 600);
    w = 2*pi*f;
    s = 1i*w;

    Fr = notch(rotorHz) * notch(2*rotorHz) * butter2(ratelpf);

    FaR = squeeze(freqresp(Fa, w)).';
    FrR = squeeze(freqresp(Fr, w)).';

    PR = cellfun(@(P) squeeze(freqresp(P, w)).', Pall, 'UniformOutput', false);

    kpGrid = logspace(-0.5, 2, 45);
    cornerHz = [0.05 0.1 0.2 0.4 0.8 1.5];

    if useD
        kdGrid = logspace(-2, 1.3, 45).';
    else
        kdGrid = 0;
    end

    candidates = zeros(0, 4);

    for kp = kpGrid
        for corner = cornerHz

            ki = kp * 2*pi*corner;
            Cr = kp + ki ./ s;

            worstBw = inf(numel(kdGrid), 1);
            ok = true(numel(kdGrid), 1);

            for j = 1:numel(PR)

                L = Cr .* FaR .* PR{j} + kdGrid .* s .* FrR .* PR{j};
                S = 1 ./ (1 + L);
                T = Cr .* PR{j} ./ (1 + L);

                ok = ok & max(abs(S), [], 2) <= MsMax & max(abs(T), [], 2) <= MtMax;

                below = abs(T) < 0.707;
                [hasBw, idx] = max(below, [], 2);
                bw = f(idx).';
                bw(~hasBw) = 0;

                worstBw = min(worstBw, bw);
            end

            keep = find(ok & worstBw > 0);

            candidates = [candidates; ...
                          worstBw(keep), repmat([kp ki], numel(keep), 1), kdGrid(keep)]; %#ok<AGROW>
        end
    end

    candidates = sortrows(candidates, -1);

    for c = 1:min(size(candidates, 1), 2000)

        d = struct('Kp', candidates(c, 2), 'Ki', candidates(c, 3), ...
                   'Kd', candidates(c, 4), 'ratelpf', ratelpf);

        ok = true;

        for j = 1:numel(Pall)

            L = firmwareLoop(d, Pall{j}, Fa, rotorHz);

            % Stability first: margin() warns on unstable loops
            if ~allmargin(L).Stable
                ok = false;
                break;
            end

            [gm, pm] = margin(L);

            ok = pm >= pmMin && 20*log10(gm) >= gmMinDb;

            if ~ok; break; end
        end

        if ok
            best = d;
            best.bwHz = candidates(c, 1);
            return;
        end
    end

    error('No robust controller found - relax pmMin / gmMinDb / MsMax');
end

function y = simulateModel(m, runs, dt)
% Model response with the step held at 0 before t = 0; adds the offset
    t = runs.t; u = runs.u;
    ud = interp1(t, u, t - m.tau, 'previous', 0);
    ud(isnan(ud)) = 0;
    sysd = c2d(tf(m.b, conv([m.ta 1], [1 m.c m.k])), dt, 'zoh');
    [nd, dd] = tfdata(sysd, 'v');
    if isfield(m, 'offsets') && numel(m.offsets) > 1
        y0 = m.offsets(runs.index);
    else
        y0 = m.offsets(1);
    end
    y = filter(nd, dd, ud) + y0;
end

function m = fitModel(runs, dt)
% Least squares fit with fminsearch. Shared k, c, b, tau, ta; one roll
% offset per file. Parameters are transformed so they stay physical.

    for i = 1:numel(runs); runs(i).index = i; end

    % Fit on a 200 Hz copy (5x faster, plenty for a ~1 Hz system)
    decim = 5;
    fitRuns = runs;

    for i = 1:numel(runs)
        fitRuns(i).t = runs(i).t(1:decim:end);
        fitRuns(i).u = runs(i).u(1:decim:end);
        fitRuns(i).y = runs(i).y(1:decim:end);
    end

    dtFit = dt * decim;

    % Initial guesses from the steady response of the first run
    r1 = runs(1);
    on = abs(r1.u) > 0.5;
    i0 = find(on, 1); i1 = find(on, 1, 'last');
    gain0 = (mean(r1.y(max(i0, i1-500):i1)) - r1.y0) / r1.u(i0);

    cost = @(x) fitCost(x, fitRuns, dtFit);

    o = optimset('MaxFunEvals', 2500, 'MaxIter', 2500, 'TolX', 1e-6, ...
                 'TolFun', 1e-9, 'Display', 'off');

    best = struct('cost', inf);

    for fn0 = [0.9 1.5]
        for zeta0 = [0.15 0.5]
            for ta0 = [0.01 0.06]

                k0 = (2*pi*fn0)^2;
                x0 = [log(fn0), log(zeta0), k0*gain0, log(0.05), log(ta0), [runs.y0]];

                [x, fval] = fminsearch(cost, x0, o);

                if fval < best.cost
                    best.cost = fval; best.x = x;
                end
            end
        end
    end

    % Restarts polish the simplex of the best start
    for k = 1:3
        [best.x, best.cost] = fminsearch(cost, best.x, o);
    end

    m = unpack(best.x, numel(runs));

    % Goodness of fit over all runs
    ssRes = 0; ssTot = 0;
    for i = 1:numel(runs)
        y = simulateModel(m, runs(i), dt);
        ssRes = ssRes + sum((runs(i).y - y).^2);
        ssTot = ssTot + sum((runs(i).y - mean(runs(i).y)).^2);
    end
    m.r2 = 1 - ssRes / ssTot;
end

function c = fitCost(x, runs, dt)
    m = unpack(x, numel(runs));
    if m.tau > 0.3 || m.ta > 0.5 || m.zeta > 5
        c = 1e12; return;
    end
    c = 0;
    for i = 1:numel(runs)
        y = simulateModel(m, runs(i), dt);
        e = runs(i).y - y;
        c = c + sum(e.^2) / numel(e);
    end
    if ~isfinite(c); c = 1e12; end
end

function m = unpack(x, nRuns)
    m.fn   = exp(x(1));
    m.zeta = exp(x(2));
    m.k    = (2*pi*m.fn)^2;
    m.c    = 2*m.zeta*sqrt(m.k);
    m.b    = x(3);
    m.tau  = exp(x(4));
    m.ta   = exp(x(5));
    m.offsets = x(6:5+nRuns);
end

function printModel(name, m)
    fprintf('  %-30s fn %.2f Hz  zeta %.3f  gain %.4f deg/amp  b %.3f  tau %4.0f ms  ta %4.0f ms  R2 %.3f\n', ...
            name, m.fn, m.zeta, m.b/m.k, m.b, m.tau*1e3, m.ta*1e3, m.r2);
end
