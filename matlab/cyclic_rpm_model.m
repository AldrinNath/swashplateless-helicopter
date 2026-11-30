function R = cyclic_rpm_model(files, varargin)
%CYCLIC_RPM_MODEL  Pitch-stand model at several rotor speeds -> firmware simulation -> gains per RPM.
%
%   R = cyclic_rpm_model({'ID010.CSV', 'ID011.CSV', 'ID012.CSV', 'ID013.CSV'})
%   R = cyclic_rpm_model(files, 'Validate', {'LOG115.CSV'})
%   R = cyclic_rpm_model(files, 'Validate', {'LOG115.CSV'}, 'ValidateComp', 0.15, 'DeadComp', 0.15)
%
% Identification data (any mix, any number of rotor speeds):
%   IDnnn.CSV   'cycid pitch square <amp> 0.25 1 12' (1 kHz, cyclic mode Off = open loop)
%   LOGnnn.CSV  open-loop amplitude steps from the GUI (cyclic mode "Open loop", 100 Hz)
% Runs within 5 % of each other's rotor speed are fitted together. Use TWO amplitudes
% per speed (e.g. 0.3 and 0.45 x the main command): with one amplitude the dead zone
% and the control power cannot be told apart.
%
% Model per rotor speed (pitch stand):
%   theta'' = b * DZ(u(t - Td)) - c * theta' - k * (theta - theta0)
%   DZ(u)  = sign(u) * max(|u| - dz, 0)     rotor dead zone
%   b      control power beyond the dead zone (deg/s^2 per amplitude)
%   c, k   stand damping and spring (k = 0 in free flight), theta0 stand rest angle (per run)
%   Td     delay (ESC, motor, rotor)
%
% Then, at every rotor speed:
%   - simulates the firmware cascade (angle P -> rate PI(D), 1/rev + 2/rev notches, low-pass,
%     integral limit + anti-windup, dead-zone compensation, amplitude limit) at 1 kHz,
%   - checks the current gains (from the ID file header or 'Gains'),
%   - searches gains that are fast but robust: control power +-25 %, rate-loop Ms limit,
%     angle-loop Ms limit, amplitude chatter limit (when 1 kHz gyro noise is available),
%   - gives a free-flight guess (stand spring and damping removed; no gyroscopic coupling!).
% 'Validate' replays closed-loop logs (cyclic mode Angle) through the simulation with the
% same setpoints, limits and gains, to check that the model predicts the real stand.
%
% Options (name, value):
%   'Validate'      {}     closed-loop LOG files to replay
%   'ValidateComp'  0      dead-zone compensation (cycDeadFrac) used in each validated log
%   'NoiseFiles'    {}     extra ID files used only for the gyro vibration (same rpm)
%   'Gains'         []     [AngKp RateKp RateKi RateKd] in use (default: ID file header)
%   'BaseFrac'      0.45   amplitude limit for the design, x (main command - 48)
%   'DeadComp'      0      dead-zone compensation (cycDeadFrac) for the design
%   'Step'          5      design step (deg); smaller on the stand if the limit does not allow it
%   'Ms'            1.7    rate-loop peak sensitivity limit
%   'MsAngle'       1.4    angle-loop peak sensitivity limit
%   'Chatter'       40     allowed amplitude chatter (sd) from the gyro vibration
%   'DeadZoneFrac'  0.19   dead zone (x main command) assumed when it cannot be identified
%   'MinDelay'      0.008  delay (s) used for the design at least (100 Hz logs cannot resolve it)
%   'Design'        true
%   'Plot'          true

ip = inputParser;
ip.addParameter('Validate', {});
ip.addParameter('ValidateComp', []);
ip.addParameter('NoiseFiles', {});
ip.addParameter('Gains', []);
ip.addParameter('BaseFrac', 0.45);
ip.addParameter('DeadComp', 0);
ip.addParameter('Step', 5);
ip.addParameter('Ms', 1.7);
ip.addParameter('MsAngle', 1.4);
ip.addParameter('Chatter', 40);
ip.addParameter('DeadZoneFrac', 0.19);
ip.addParameter('MinDelay', 0.008);
ip.addParameter('Design', true);
ip.addParameter('Plot', true);
ip.parse(varargin{:});
o = ip.Results;
files = tocell(files); o.Validate = tocell(o.Validate); o.NoiseFiles = tocell(o.NoiseFiles);
if isempty(o.ValidateComp), o.ValidateComp = zeros(1, numel(o.Validate)); end
if isscalar(o.ValidateComp), o.ValidateComp = o.ValidateComp * ones(1, numel(o.Validate)); end

% ------------------------------------------------------------------ data
set = struct('lpf', 20, 'notch', 1, 'notchQ', 3, 'intMax', 600, 'maxRate', 120, 'deadW', 40);
gains = [];
rc = {};
for i = 1:numel(files)
    [r, meta] = load_runs(files{i});
    if ~isempty(meta)
        set = merge_meta(set, meta);
        if isempty(gains), gains = [meta.angKp meta.rateKp meta.rateKi meta.rateKd]; end
    end
    rc = [rc, r]; %#ok<AGROW>
end
if isempty(rc), error('No usable open-loop data in these files.'); end
runs = [rc{:}];
if ~isempty(o.Gains), gains = o.Gains; end
if isempty(gains)
    gains = [3.14 22 69 0];
    fprintf('No gains given and no ID file header: assuming AngKp 3.14, RateKp 22, RateKi 69, RateKd 0.\n');
end
noiseExtra = {};
for i = 1:numel(o.NoiseFiles)
    [meta, d] = read_id(o.NoiseFiles{i});
    noiseExtra{end + 1} = struct('rpm', mean(d.rpm), 'noise', d.rate - movmean(d.rate, 300)); %#ok<AGROW>
    set = merge_meta(set, meta);
end

fprintf('\n=== %d identification runs ===\n', numel(runs));
for r = runs
    fprintf('  %-28s %5.0f rpm  main %4.0f  %5.1f s  levels %s%s\n', r.name, r.rpm, r.base, r.t(end), ...
        mat2str(r.levels), ternary(r.chirp, '  (chirp)', ''));
end

% ------------------------------------------------------------------ group by rotor speed, fit
rpms = [runs.rpm];
[~, order] = sort(rpms);
groups = {}; cur = order(1);
for j = order(2:end)
    if rpms(j) <= 1.05 * mean(rpms(cur)), cur(end + 1) = j; %#ok<AGROW>
    else, groups{end + 1} = cur; cur = j; end %#ok<AGROW>
end
groups{end + 1} = cur;

models = [];
for gi = 1:numel(groups)
    M = fit_group(runs(groups{gi}), o);
    % gyro vibration at this speed (1 kHz recordings only)
    nz = {};
    for r = runs(groups{gi}), if ~isempty(r.noise), nz{end + 1} = r.noise; end, end %#ok<AGROW>
    for e = noiseExtra
        if abs(e{1}.rpm / M.rpm - 1) < 0.05, nz{end + 1} = e{1}.noise; end %#ok<AGROW>
    end
    M.noise = vertcat(nz{:});
    models = [models, M]; %#ok<AGROW>
end

fprintf('\n=== stand model per rotor speed:  theta'''' = b*DZ(u(t-Td)) - c*theta'' - k*(theta-theta0) ===\n');
fprintf('   rpm  main |  b (deg/s^2/amp)  dead zone  (x main) |  stand fn  zeta |  delay | fit %% per run\n');
for M = models
    fprintf('  %5.0f %5.0f |     %6.3f         %4.0f      (%.2f)%s |  %4.2f Hz  %4.2f | %4.1f ms | %s\n', ...
        M.rpm, M.base, M.b, M.dz, M.dzFrac, ternary(M.fixDz, '*', ' '), M.fn, M.zeta, M.Td * 1000, ...
        sprintf('%.0f ', M.fit));
end
if any([models.fixDz])
    fprintf('  * dead zone not identifiable (one amplitude only): assumed %.2f x main command.\n', o.DeadZoneFrac);
end
if any([models.Td] < o.MinDelay)
    fprintf('  delay below %.0f ms (not resolved by the data): %.0f ms is used for the margins and the design.\n', ...
        1000 * o.MinDelay, 1000 * o.MinDelay);
end
fprintf('  b x main command  (does the control power follow the throttle?): %s\n', sprintf('%.0f ', [models.b] .* [models.base]));
if numel(models) >= 2
    pb = polyfit([models.rpm], [models.b], 1); pd = polyfit([models.rpm], [models.dzFrac], 1);
    fprintf('  trend per 1000 rpm: b %+.3f, dead zone %+.3f x main, stand fn %+.2f Hz\n', ...
        1000 * pb(1), 1000 * pd(1), 1000 * polyfit([models.rpm], [models.fn], 1) * [1; 0]);
end

% ------------------------------------------------------------------ current gains and design
R = struct('runs', runs, 'models', models, 'gains', gains, 'settings', set);
if o.Design
    fprintf('\n=== gains in use: AngKp %.3g  RateKp %.3g  RateKi %.3g  RateKd %.3g  (LPF %.0f Hz, Int limit %.0f) ===\n', ...
        gains, set.lpf, set.intMax);
    fprintf('design: amplitude limit %.2f x main, dead-zone compensation %.2f, rate Ms <= %.1f, angle Ms <= %.1f, chatter sd <= %.0f\n', ...
        o.BaseFrac, o.DeadComp, o.Ms, o.MsAngle, o.Chatter);
    D = [];
    for M = models
        D = [D, design_at(M, gains, set, o)]; %#ok<AGROW>
    end
    R.design = D;
    fprintf('\n--- stand: current gains vs suggested (step = the -S/0/+S/0 sequence) ---\n');
    fprintf('   rpm  step |            AngKp  RateKp  RateKi | 90%% time  overshoot  final err  chatter | Ms rate  Ms angle\n');
    for d = D
        print_row(d.rpm, d.S, 'in use   ', d.cur);
        print_row(d.rpm, d.S, 'suggested', d.sug);
    end
    fprintf('\n--- free-flight GUESS (no stand spring/damping, NO gyroscopic coupling: start at half the rate gains) ---\n');
    for d = D
        print_row(d.rpm, d.Sf, 'flight   ', d.flt);
    end
    if numel(D) >= 2
        kb = arrayfun(@(d) d.sug.g(2), D) .* [models.b];
        fprintf('\nRateKp x b (rate-loop speed) per rpm: %s  -> %s\n', sprintf('%.1f ', kb), ...
            ternary(max(kb) / min(kb) < 1.3, 'nearly constant: one set of gains scaled by 1/b(rpm) fits all speeds', ...
            'not constant: the gains really need a schedule over rpm'));
    end
end

% ------------------------------------------------------------------ validation
V = [];
for i = 1:numel(o.Validate)
    V = [V, validate_log(o.Validate{i}, models, gains, set, o.ValidateComp(i))]; %#ok<AGROW>
end
R.validation = V;
if ~isempty(V)
    fprintf('\n=== validation: closed-loop logs replayed through the model (same setpoints, limits, gains) ===\n');
    fprintf('  %-26s  rpm   model at |  theta0  | angle fit %%  (steady rpm only) | amplitude fit %%\n', 'log');
    for v = V
        fprintf('  %-26s %5.0f  %5.0f    | %+5.1f   |    %4.0f           (%4.0f)        |   %4.0f\n', ...
            v.name, v.rpm, v.modelRpm, v.theta0, v.fit, v.fitSteady, v.fitU);
    end
    fprintf('  angle fit 100 %% = perfect, 0 %% = no better than a constant. Large differences where the rpm\n');
    fprintf('  sagged mean the rotor lost speed (not in the model).\n');
end

if o.Plot, make_plots(R, o); end
end

% ====================================================================== data loading
function c = tocell(x)
if isempty(x), c = {}; elseif ischar(x) || isstring(x), c = cellstr(x); else, c = x; end
end

function set = merge_meta(set, meta)
map = {'lpf', 'lpf'; 'notch', 'notch'; 'notchQ', 'notchQ'; 'intMax', 'intMax'; 'maxRate', 'maxRate'; 'deadW', 'deadW'};
for i = 1:size(map, 1)
    if isfield(meta, map{i, 1}) && isfinite(meta.(map{i, 1})), set.(map{i, 2}) = meta.(map{i, 1}); end
end
end

function r = make_run(name, kind, t, u, th, w, hasRate, rpm, base, chirp, noise)
dt = 0.005;
r = struct('name', name, 'kind', kind, 't', t(:), 'u', u(:), 'th', th(:), 'w', w(:), 'hasRate', hasRate, ...
    'rpm', rpm, 'base', base, 'chirp', chirp, 'levels', plateau_levels(u(:), dt), 'noise', noise(:), ...
    'dt', dt, 'smoothN', 10);
end

function [rc, meta] = load_runs(f)
rc = {}; meta = [];
fid = fopen(f, 'r'); if fid < 0, error('cannot open %s', f); end
l1 = fgetl(fid); fclose(fid);
[~, nm, ext] = fileparts(f); nm = [nm ext];
dt = 0.005;
if ischar(l1) && ~isempty(l1) && l1(1) == '#'
    % ---- cycid recording (1 kHz)
    [meta, d] = read_id(f);
    t = d.t - d.t(1); rpm = mean(d.rpm); base = mean(d.base);
    nrev = max(3, round(60 / max(rpm, 300) / 0.001));     % one revolution: removes 1/rev, 2/rev
    w1k = movmean(d.rate, nrev);
    tt = (0:dt:t(end))';
    u = interp1(t, d.u, tt, 'previous', 'extrap');
    th = interp1(t, d.angle, tt, 'linear', 'extrap');
    w = interp1(t, w1k, tt, 'linear', 'extrap');
    noise = [];
    if meta.type == 1                                    % square wave: vibration from the plateaus
        hp = d.rate - movmean(d.rate, 300);
        bad = false(size(t));
        for e = find([true; abs(diff(d.exc)) > 0])'
            bad(t >= t(e) - 0.2 & t < t(e) + 0.6) = true;
        end
        noise = hp(~bad);
    end
    if meta.mode >= 2
        fprintf('NOTE %s was recorded in closed loop (cycMode %d): fine for the model, the applied amplitude is used.\n', nm, meta.mode);
    end
    rc{1} = make_run(nm, 'id', tt, u, th, w, true, rpm, base, meta.type == 0, noise);
    return
end
% ---- SD log (100 Hz): open-loop parts at a steady rotor speed
d = read_log(f);
if ~all(ismember({'cact', 'cmode', 'swp', 'cycp', 'pitch', 'rpm', 'mainc'}, d.Properties.VariableNames))
    fprintf('%s: not a heli_bringup log with cyclic columns - skipped\n', nm); return
end
m = d.cact > 0.5 & round(d.cmode) == 1 & d.swp < 0.5 & d.rpm > 1500 & isfinite(d.pitch);
for blk = blocks(m)'
    for ch = rpm_chunks(d.rpm(blk(1):blk(2)), 0.04)'
        a = blk(1) + ch(1) - 1; b = blk(1) + ch(2) - 1;
        if d.t(b) - d.t(a) < 4, continue; end
        u = d.cycp(a:b);
        if ismember('clim', d.Properties.VariableNames), u = sign(u) .* min(abs(u), d.clim(a:b)); end
        if std(u) < 20, continue; end
        if max(abs(d.cycr(a:b))) > 30
            fprintf('NOTE %s %.0f-%.0f s: roll amplitude up to %.0f (the dead zone acts on the total).\n', nm, d.t(a), d.t(b), max(abs(d.cycr(a:b))));
        end
        t0 = d.t(a:b) - d.t(a);
        tt = (0:dt:t0(end))';
        rc{end + 1} = make_run(sprintf('%s %.0f-%.0fs', nm, d.t(a), d.t(b)), 'log', tt, ...
            interp1(t0, u, tt, 'previous', 'extrap'), interp1(t0, d.pitch(a:b), tt, 'linear', 'extrap'), ...
            interp1(t0, d.qf(a:b), tt, 'linear', 'extrap'), false, mean(d.rpm(a:b)), median(d.mainc(a:b)), false, []); %#ok<AGROW>
    end
end
if isempty(rc), fprintf('%s: no open-loop part (cyclic mode "Open loop", >= 4 s at a steady rpm) - skipped\n', nm); end
end

function [meta, d] = read_id(file)
fid = fopen(file, 'r');
if fid < 0, error('cannot open %s', file); end
l1 = fgetl(fid); fclose(fid);
if isempty(l1) || l1(1) ~= '#', error('%s is not a cycid recording (IDnnn.CSV).', file); end
tok = regexp(l1, '(\w+)=([-+\d.eE]+)', 'tokens');
meta = struct();
for i = 1:numel(tok), meta.(tok{i}{1}) = str2double(tok{i}{2}); end
d = readtable(file, 'NumHeaderLines', 1, 'ReadVariableNames', true, 'Delimiter', ',');
d = d([true; diff(d.t) > 0], :);
end

function d = read_log(f)
opts = detectImportOptions(f, 'FileType', 'text', 'Delimiter', ',');
opts = setvartype(opts, opts.VariableNames, 'double');
opts.ImportErrorRule = 'omitrow';
opts.MissingRule = 'omitrow';
d = readtable(f, opts);
d = d(isfinite(d.ms), :);
d = d([true; d.ms(2:end) > cummax(d.ms(1:end - 1))], :);
d.t = (d.ms - d.ms(1)) / 1000;
d.rpm = abs(d.rpm);
end

function B = blocks(m)
dm = diff([0; m(:); 0]);
B = [find(dm == 1), find(dm == -1) - 1];
end

function C = rpm_chunks(r, tol)
% contiguous pieces whose rpm stays within tol of the piece's running mean
C = []; s = 1; acc = r(1); n = 1;
for i = 2:numel(r)
    mu = acc / n;
    if abs(r(i) - mu) > tol * mu
        C = [C; s, i - 1]; s = i; acc = r(i); n = 1; %#ok<AGROW>
    else
        acc = acc + r(i); n = n + 1;
    end
end
C = [C; s, numel(r)];
end

function lv = plateau_levels(u, dt)
% |u| levels held for at least 1 s
lv = [];
ch = [true; abs(diff(u)) > 2];
idx = [find(ch); numel(u) + 1];
for i = 1:numel(idx) - 1
    a = idx(i); b = idx(i + 1) - 1;
    if (b - a + 1) * dt >= 1 && abs(u(a)) > 30, lv(end + 1) = round(abs(u(a)) / 10) * 10; end %#ok<AGROW>
end
lv = unique(lv);
end

function n = distinct_levels(lv)
lv = sort(lv); n = 0; last = -inf;
for x = lv, if x > 1.12 * last, n = n + 1; last = x; end, end
end

% ====================================================================== model fit
function M = fit_group(G, o)
rpm = mean([G.rpm]); base = mean([G.base]);
fixDz = distinct_levels([G.levels]) < 2 && ~any([G.chirp]);
dzPrior = o.DeadZoneFrac * (base - 48);
dzs = [0.05 0.15 0.25] * (base - 48);
if fixDz, dzs = dzPrior; end
best = struct('J', inf, 'q', []);
opt = optimset('Display', 'off', 'MaxFunEvals', 400, 'MaxIter', 400, 'TolX', 1e-4, 'TolFun', 1e-7);
for fn = [0.6 1.0]
    for dz0 = dzs
        q0 = [dz0 / 100, 0.8, log(3), log((2 * pi * fn)^2)];
        f = @(q) group_cost(q, G, fixDz, dzPrior);
        q = fminsearch(f, q0, opt);
        J = f(q);
        if J < best.J, best.J = J; best.q = q; end
    end
end
[~, s] = group_cost(best.q, G, fixDz, dzPrior);
M = struct('rpm', rpm, 'base', base, 'b', s.b, 'dz', s.dz, 'dzFrac', s.dz / max(base - 48, 1), ...
    'c', s.c, 'k', s.k, 'fn', sqrt(s.k) / (2 * pi), 'zeta', s.c / (2 * sqrt(s.k)), 'Td', s.Td, ...
    'theta0', 0, 'theta0Runs', s.theta0, 'fit', s.fit, 'fixDz', fixDz, 'runNames', {{G.name}}, ...
    'sim', {s.sim}, 'noise', []);
end

function [Ad, Bd] = disc(k, c, dt)
E = expm([0 1 0; -k -c 1; 0 0 0] * dt);
Ad = E(1:2, 1:2); Bd = E(1:2, 3);
end

function [J, s] = group_cost(q, G, fixDz, dzPrior)
% outer: dead zone, delay, damping, spring; inner (linear least squares): b and per run
% the rest angle and the initial angle / rate
dz = q(1) * 100; Td = q(2) / 100; c = exp(q(3)); k = exp(q(4));
if fixDz, dz = dzPrior; end
pen = 0;
if dz < 0, pen = pen + (dz / 50)^2; dz = 0; end
if Td < 0, pen = pen + (Td * 100)^2; Td = 0; end
if Td > 0.05, pen = pen + ((Td - 0.05) * 100)^2; Td = 0.05; end
if k > 3000 || k < 0.05 || c > 300 || c < 1e-3, J = 1e9; s = []; return; end
[Ad, Bd] = disc(k, c, G(1).dt);
nR = numel(G); nU = 1 + 3 * nR;
X = {}; Y = {}; parts = cell(nR, 1);
for i = 1:nR
    r = G(i); N = numel(r.t);
    ud = interp1(r.t, r.u, r.t - Td, 'previous', r.u(1));
    v = sign(ud) .* max(abs(ud) - dz, 0);
    Sv = ltitr(Ad, Bd, v, [0; 0]);
    S0 = ltitr(Ad, Bd, k * ones(N, 1), [0; 0]);
    Sa = ltitr(Ad, Bd, zeros(N, 1), [1; 0]);
    Sb = ltitr(Ad, Bd, zeros(N, 1), [0; 1]);
    sm = @(x) movmean(x, r.smoothN);
    ci = 1 + 3 * (i - 1) + (1:3);
    A1 = zeros(N, nU); A1(:, 1) = sm(Sv(:, 1)); A1(:, ci) = [sm(S0(:, 1)), sm(Sa(:, 1)), sm(Sb(:, 1))];
    y1 = sm(r.th);
    wt = 1 / max(std(r.th), 0.2);
    Xi = A1 * wt; Yi = y1 * wt;
    if r.hasRate
        A2 = zeros(N, nU); A2(:, 1) = sm(Sv(:, 2)); A2(:, ci) = [sm(S0(:, 2)), sm(Sa(:, 2)), sm(Sb(:, 2))];
        ww = 0.3 / max(std(r.w), 1);
        Xi = [Xi; A2 * ww]; Yi = [Yi; sm(r.w) * ww]; %#ok<AGROW>
    end
    X{i} = Xi; Y{i} = Yi; parts{i} = struct('A', A1, 'y', y1, 'ci', ci); %#ok<AGROW>
end
Xa = vertcat(X{:}); Ya = vertcat(Y{:});
p = Xa \ Ya;
res = Ya - Xa * p;
J = sum(res.^2) / numel(Ya) + pen;
if nargout > 1
    s = struct('b', p(1), 'dz', dz, 'Td', Td, 'c', c, 'k', k, 'theta0', zeros(1, nR), 'fit', zeros(1, nR));
    s.sim = cell(1, nR);
    for i = 1:nR
        yh = parts{i}.A * p;
        y = parts{i}.y;
        s.fit(i) = 100 * (1 - norm(y - yh) / max(norm(y - mean(y)), 1e-9));
        s.theta0(i) = p(parts{i}.ci(1));
        s.sim{i} = yh;
    end
end
end

function M = model_at(models, rpm)
% plant at a given rpm: linear interpolation between the identified speeds (nearest outside)
r = [models.rpm];
[r, i] = sort(r); models = models(i);
if numel(models) == 1 || rpm <= r(1), M = models(1); return; end
if rpm >= r(end), M = models(end); return; end
j = find(r <= rpm, 1, 'last'); w = (rpm - r(j)) / (r(j + 1) - r(j));
M = models(j);
for f = {'base', 'b', 'dz', 'c', 'k', 'Td'}
    M.(f{1}) = (1 - w) * models(j).(f{1}) + w * models(j + 1).(f{1});
end
M.rpm = rpm; M.dzFrac = M.dz / (M.base - 48); M.fn = sqrt(M.k) / (2 * pi); M.zeta = M.c / (2 * sqrt(M.k));
if numel(models(j).noise) >= numel(models(j + 1).noise), M.noise = models(j).noise; else, M.noise = models(j + 1).noise; end
end

% ====================================================================== firmware simulation
function c = bq_notch(f0, fs, q)
w = 2 * pi * f0 / fs; al = sin(w) / (2 * q); cw = cos(w); a0 = 1 + al;
c = [1 / a0, -2 * cw / a0, 1 / a0, -2 * cw / a0, (1 - al) / a0];
end

function c = bq_lowpass(f0, fs)
w = 2 * pi * f0 / fs; al = sin(w) / (2 * 0.7071); cw = cos(w); a0 = 1 + al;
c = [(1 - cw) / 2 / a0, (1 - cw) / a0, (1 - cw) / 2 / a0, -2 * cw / a0, (1 - al) / a0];
end

function C = filter_coefs(rpm, set)
fs = 1000; f1 = rpm / 60; C = [];
if set.notch > 0.5 && f1 > 8
    if f1 < 0.45 * fs, C = [C; bq_notch(f1, fs, set.notchQ)]; end
    if 2 * f1 < 0.45 * fs, C = [C; bq_notch(2 * f1, fs, set.notchQ)]; end
end
C = [C; bq_lowpass(min(max(set.lpf, 5), 0.45 * fs), fs)];
end

function S = sim_cascade(M, g, set, sp, lim, comp, noise, x0, integ0)
% cycMode 3 on one axis, as cyclic.h: angle P -> rate PI(D) on the notched + low-passed gyro,
% integral limit, anti-windup (hold while the compensated amplitude is over the limit),
% dead-zone compensation u + comp*u/(|u|+W), amplitude limit; plant = rotor dead zone,
% delay and the stand. comp = cycDeadFrac * (main - 48), in amplitude.
dt = 0.001; N = numel(sp);
if isscalar(lim), lim = lim * ones(N, 1); end
[Ad, Bd] = disc(M.k, M.c, dt);
a11 = Ad(1, 1); a12 = Ad(1, 2); a21 = Ad(2, 1); a22 = Ad(2, 2); b1 = Bd(1); b2 = Bd(2);
cf = filter_coefs(M.rpm, set); nf = size(cf, 1);
x1 = x0(1); x2 = x0(2);
zf = zeros(nf, 2);
for i = 1:nf, zf(i, 2) = (cf(i, 3) - cf(i, 5)) * x2; zf(i, 1) = (cf(i, 2) - cf(i, 4)) * x2 + zf(i, 2); end
ad = dt / (dt + 1 / (2 * pi * set.lpf)); dF = 0; prevRf = x2;
nd = max(0, round(M.Td / dt)); buf = zeros(nd + 1, 1); bi = 1;
hasN = ~isempty(noise); nn = numel(noise);
ka = g(1); kp = g(2); ki = g(3); kd = g(4); mr = set.maxRate; im = set.intMax; W = set.deadW;
b = M.b; dz = M.dz; kth0 = M.k * M.theta0;
integ = integ0;
th = zeros(N, 1); w = th; uc = th; ua = th;
for n = 1:N
    rf = x2;
    if hasN, rf = rf + noise(mod(n - 1, nn) + 1); end
    for i = 1:nf
        y = cf(i, 1) * rf + zf(i, 1);
        zf(i, 1) = cf(i, 2) * rf - cf(i, 4) * y + zf(i, 2);
        zf(i, 2) = cf(i, 3) * rf - cf(i, 5) * y;
        rf = y;
    end
    dF = dF + ad * ((rf - prevRf) / dt - dF); prevRf = rf;
    rsp = ka * (sp(n) - x1);
    if rsp > mr, rsp = mr; elseif rsp < -mr, rsp = -mr; end
    e = rsp - rf;
    raw = kp * e + integ - kd * dF;
    m = abs(raw);
    ni = integ + ki * e * dt;
    if ni > im, ni = im; elseif ni < -im, ni = -im; end
    if ~(m + comp * m / (m + W) > lim(n) && e * raw > 0), integ = ni; end
    u = kp * e + integ - kd * dF;
    a = u + comp * u / (abs(u) + W);
    if a > lim(n), a = lim(n); elseif a < -lim(n), a = -lim(n); end
    buf(bi) = a; bi = bi + 1; if bi > nd + 1, bi = 1; end
    ud = buf(bi);
    if ud > dz, v = ud - dz; elseif ud < -dz, v = ud + dz; else, v = 0; end
    f = b * v + kth0;
    nx1 = a11 * x1 + a12 * x2 + b1 * f;
    x2 = a21 * x1 + a22 * x2 + b2 * f;
    x1 = nx1;
    th(n) = x1; w(n) = x2; uc(n) = u; ua(n) = a;
end
S = struct('t', (0:N - 1)' * dt, 'th', th, 'w', w, 'uc', uc, 'ua', ua, 'sp', sp(:));
end

function [MsR, MsA, stable] = loop_margins(M, g, set, bScale)
% linear loop (dead zone ignored = full gain = worst case for stability)
f = logspace(log10(0.03), log10(450), 1200)'; Ts = 0.001; s = 1j * 2 * pi * f; z1 = exp(-s * Ts);
G = bScale * M.b * s .* exp(-s * M.Td) ./ (s.^2 + M.c * s + M.k);
F = ones(size(f));
cf = filter_coefs(M.rpm, set);
for i = 1:size(cf, 1)
    F = F .* (cf(i, 1) + cf(i, 2) * z1 + cf(i, 3) * z1.^2) ./ (1 + cf(i, 4) * z1 + cf(i, 5) * z1.^2);
end
x = pi * f * Ts; zoh = exp(-1j * x) .* sin(x) ./ x;
I = Ts ./ (1 - z1);
a = Ts / (Ts + 1 / (2 * pi * set.lpf)); D = a * (1 - z1) / Ts ./ (1 - (1 - a) * z1);
Cpi = g(2) + g(3) * I;
L = G .* zoh .* F .* (Cpi + g(4) * D);
MsR = max(1 ./ abs(1 + L));
T = G .* zoh .* Cpi ./ (1 + L);
La = g(1) * T ./ s;
MsA = max(1 ./ abs(1 + La));
stable = nyq_ok(L) && nyq_ok(La);
end

function ok = nyq_ok(L)
re = real(L); im = imag(L); n = 0;
for i = 1:numel(L) - 1
    if im(i) * im(i + 1) < 0
        xr = re(i) - im(i) * (re(i + 1) - re(i)) / (im(i + 1) - im(i));
        if xr < -1, n = n + sign(im(i + 1) - im(i)); end
    end
end
ok = n == 0;
end

% ====================================================================== design
function sp = step_profile(S)
dt = 0.001;
seg = [0 1; -S 4; 0 4; S 4; 0 3];
sp = [];
for i = 1:size(seg, 1), sp = [sp; seg(i, 1) * ones(round(seg(i, 2) / dt), 1)]; end %#ok<AGROW>
end

function m = step_metrics(S)
% per setpoint change: 90 % time, overshoot, final error, ITAE; chatter on the holds
dt = 0.001; sp = S.sp; th = S.th;
ch = find(abs(diff(sp)) > 1e-9) + 1;
ends = [ch(2:end) - 1; numel(sp)];
m = struct('t90', [], 'over', [], 'err', [], 'itae', 0, 'chatter', 0);
cs = [];
for i = 1:numel(ch)
    a = ch(i); b = ends(i);
    s0 = sp(a - 1); s1 = sp(a); st = s1 - s0;
    y = th(a:b); tt = (0:numel(y) - 1)' * dt; T = tt(end);
    r = find(sign(st) * (y - s0) >= 0.9 * abs(st), 1);
    m.t90(end + 1) = ternary(isempty(r), NaN, r * dt);
    m.over(end + 1) = max(0, 100 * max(sign(st) * (y - s1)) / abs(st));
    m.err(end + 1) = mean(y(end - 499:end)) - s1;
    m.itae = m.itae + trapz(tt, (tt / T) .* abs(y - s1)) / (abs(st) * T);
    uh = S.uc(a + round((b - a) / 2):b);
    cs(end + 1) = std(uh - movmean(uh, 200)); %#ok<AGROW>
end
m.itae = m.itae / numel(ch);
m.chatter = max(cs);
end

function [J, r] = design_cost(x, M, set, o, S, lim, comp, noise)
g = [exp(x(1)) exp(x(2)) exp(x(3)) 0];
pen = 0;
lo = [0.3 0.5 0.2]; hi = [20 120 600];
for i = 1:3
    if g(i) < lo(i), pen = pen + 10 * log(lo(i) / g(i))^2; g(i) = lo(i); end
    if g(i) > hi(i), pen = pen + 10 * log(g(i) / hi(i))^2; g(i) = hi(i); end
end
sp = step_profile(S);
J = 0; r = [];
for bs = [0.75 1 1.25]
    [MsR, MsA, st] = loop_margins(M, g, set, bs);
    Mb = M; Mb.b = M.b * bs;
    Sim = sim_cascade(Mb, g, set, sp, lim, comp, noise, [0; 0], 0);
    m = step_metrics(Sim);
    Jb = m.itae + pen + 10 * ~st + 3 * max(0, MsR - o.Ms) + 3 * max(0, MsA - o.MsAngle) ...
        + 0.01 * max(0, max(m.over) - 15) + any(isnan(m.t90)) * 0.3;
    if ~isempty(noise), Jb = Jb + 0.01 * max(0, m.chatter - o.Chatter); end
    if ~all(isfinite(Sim.th)) || max(abs(Sim.th)) > 60, Jb = Jb + 10; end
    if bs == 1, r = struct('g', g, 'm', m, 'MsR', MsR, 'MsA', MsA, 'stable', st, 'sim', Sim); end
    J = max(J, Jb);
end
end

function d = design_at(M, gains, set, o)
M.Td = max(M.Td, o.MinDelay);
lim = o.BaseFrac * (M.base - 48);
comp = o.DeadComp * (M.base - 48);
% stand: largest step the limit allows (theta0 = 0: stand balanced)
Smax = 0.8 * (lim - M.dz) * M.b / M.k;
S = min(o.Step, floor(2 * Smax) / 2);
if S < 1, S = 1; fprintf('NOTE %.0f rpm: the amplitude limit allows less than 1 deg on this stand.\n', M.rpm); end
noise = M.noise;
if isempty(noise), fprintf('NOTE %.0f rpm: no 1 kHz gyro recording, chatter not checked (use ID square runs).\n', M.rpm); end
[~, cur] = design_cost(log(max(gains(1:3), [0.3 0.5 0.2])), M, set, o, S, lim, comp, noise);
cur.g(4) = gains(4);
sug = search(M, set, o, S, lim, comp, noise, gains);
% free flight guess
Mf = M; Mf.k = 0; Mf.c = 0; Mf.theta0 = 0;
flt = search(Mf, set, o, o.Step, lim, comp, noise, gains);
d = struct('rpm', M.rpm, 'S', S, 'Sf', o.Step, 'lim', lim, 'comp', comp, 'cur', cur, 'sug', sug, 'flt', flt);
end

function best = search(M, set, o, S, lim, comp, noise, gains)
kpH = 2 * pi * 1.5 / max(M.b, 1e-3);
starts = [log(max(gains(1:3), [0.3 0.5 0.2])); log([3, kpH, kpH * 2 * pi * 0.5]); log([2, 0.6 * kpH, 0.6 * kpH * 2])];
opt = optimset('Display', 'off', 'MaxFunEvals', 110, 'MaxIter', 110, 'TolX', 1e-3, 'TolFun', 1e-4);
bestJ = inf; best = [];
for i = 1:size(starts, 1)
    f = @(x) design_cost(x, M, set, o, S, lim, comp, noise);
    x = fminsearch(f, starts(i, :), opt);
    [J, r] = f(x);
    if J < bestJ, bestJ = J; best = r; best.J = J; end
end
best.g = [round(best.g(1), 2), round(best.g(2), 1), round(best.g(3), 1), 0];
end

function print_row(rpm, S, label, r)
fprintf('  %5.0f  %4.1f | %s  %5.2f  %6.1f  %6.1f | %5s s  %6.0f %%   %+5.2f    %6.0f   |  %4.2f    %4.2f%s\n', ...
    rpm, S, label, r.g(1), r.g(2), r.g(3), num2str(max(r.m.t90), '%.2f'), max(r.m.over), max(abs(r.m.err)), ...
    r.m.chatter, r.MsR, r.MsA, ternary(r.stable, '', '  UNSTABLE'));
end

% ====================================================================== validation
function V = validate_log(f, models, gains, set, compFrac)
[~, nm, ext] = fileparts(f); nm = [nm ext];
d = read_log(f);
m = d.cact > 0.5 & round(d.cmode) == 3 & d.swp < 0.5 & d.rpm > 1500;
V = [];
for blk = blocks(m)'
    for ch = rpm_chunks(d.rpm(blk(1):blk(2)), 0.12)'
        a = blk(1) + ch(1) - 1; b = blk(1) + ch(2) - 1;
        if d.t(b) - d.t(a) < 6, continue; end
        if max(d.pitchsp(a:b)) - min(d.pitchsp(a:b)) < 1, continue; end      % no step: nothing to compare
        rpm = median(d.rpm(a:b)); base = median(d.mainc(a:b));
        M = model_at(models, rpm);
        M.rpm = rpm;
        t0 = d.t(a:b) - d.t(a); t1 = (0:0.001:t0(end))';
        sp = interp1(t0, d.pitchsp(a:b), t1, 'previous', 'extrap');
        if ismember('clim', d.Properties.VariableNames)
            lim = interp1(t0, d.clim(a:b), t1, 'previous', 'extrap');
        else
            lim = 800 * ones(size(t1));
        end
        x0 = [d.pitch(a); d.qf(a)];
        integ0 = d.cycp(a) - gains(2) * (d.qrsp(a) - d.qf(a));
        comp = compFrac * (base - 48);
        steady = abs(d.rpm(a:b) / rpm - 1) < 0.03;
        % stand rest angle: fitted where the rotor speed was steady (a speed sag is not in the model)
        err = @(th0) val_err(M, th0, gains, set, sp, lim, comp, x0, integ0, t0(steady), t1, d.pitch(a - 1 + find(steady)));
        th0 = fminbnd(err, -8, 8, optimset('TolX', 0.05));
        M.theta0 = th0;
        S = sim_cascade(M, gains, set, sp, lim, comp, [], x0, integ0);
        thS = interp1(t1, S.th, t0); uS = interp1(t1, S.uc, t0);
        y = d.pitch(a:b); u = d.cycp(a:b);
        fitf = @(y, yh) 100 * (1 - norm(y - yh) / max(norm(y - mean(y)), 1e-9));
        v = struct('name', sprintf('%s %.0f-%.0fs', nm, d.t(a), d.t(b)), 'rpm', rpm, 'modelRpm', M.rpm, ...
            'theta0', th0, 'fit', fitf(y, thS), 'fitSteady', fitf(y(steady), thS(steady)), 'fitU', fitf(u, uS), ...
            't', t0, 'pitch', y, 'pitchSim', thS, 'sp', d.pitchsp(a:b), 'u', u, 'uSim', uS, ...
            'rpmLog', d.rpm(a:b), 'lim', d.clim(a:b));
        V = [V, v]; %#ok<AGROW>
    end
end
if isempty(V), fprintf('%s: no closed-loop (cyclic mode Angle) part of 6 s or more - skipped\n', nm); end
end

function e = val_err(M, th0, g, set, sp, lim, comp, x0, integ0, t0, t1, y)
M.theta0 = th0;
S = sim_cascade(M, g, set, sp, lim, comp, [], x0, integ0);
e = mean((interp1(t1, S.th, t0) - y).^2);
end

% ====================================================================== plots
function make_plots(R, o)
runs = R.runs; models = R.models;
% model fits
f1 = figure('Name', 'stand model fits', 'Color', 'w', 'Position', [30 30 1400 900]);
n = numel(runs); nc = min(2, n); nr = ceil(n / nc);
tl = tiledlayout(f1, nr, nc, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'measured angle (black) vs model (red); applied amplitude (blue, right axis)');
for M = models
    for i = 1:numel(M.runNames)
        r = runs(strcmp({runs.name}, M.runNames{i}));
        nexttile(tl); hold on
        yyaxis right; plot(r.t, r.u, 'Color', [0.55 0.7 1]); ylabel('amplitude');
        yyaxis left; plot(r.t, movmean(r.th, r.smoothN), 'k'); plot(r.t, M.sim{i}, 'r', 'LineWidth', 1.1); ylabel('pitch (deg)');
        grid on; title(sprintf('%s  %.0f rpm  fit %.0f %%', r.name, r.rpm, M.fit(i)), 'Interpreter', 'none');
    end
end
% parameters vs rpm
if numel(models) >= 1
    f2 = figure('Name', 'model vs rpm', 'Color', 'w', 'Position', [60 60 1100 650]);
    t2 = tiledlayout(f2, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    title(t2, 'stand model parameters vs rotor speed');
    rp = [models.rpm];
    nexttile(t2); plot(rp, [models.b], 'ko-', 'LineWidth', 1.5); grid on; ylabel('b (deg/s^2 per amp)'); title('control power beyond the dead zone');
    nexttile(t2); yyaxis left; plot(rp, [models.dz], 'ko-', 'LineWidth', 1.5); ylabel('dead zone (amp)');
    yyaxis right; plot(rp, [models.dzFrac], 's--', 'LineWidth', 1.2); ylabel('x main command'); grid on; title('dead zone');
    nexttile(t2); yyaxis left; plot(rp, [models.fn], 'ko-', 'LineWidth', 1.5); ylabel('fn (Hz)');
    yyaxis right; plot(rp, [models.zeta], 's--', 'LineWidth', 1.2); ylabel('zeta'); grid on; title('stand spring / damping'); xlabel('rpm');
    nexttile(t2); plot(rp, 1000 * [models.Td], 'ko-', 'LineWidth', 1.5); grid on; ylabel('ms'); title('delay'); xlabel('rpm');
end
% design
if isfield(R, 'design') && ~isempty(R.design)
    D = R.design;
    f3 = figure('Name', 'gains per rpm', 'Color', 'w', 'Position', [90 90 1400 850]);
    t3 = tiledlayout(f3, 2, numel(D), 'TileSpacing', 'compact', 'Padding', 'compact');
    title(t3, 'simulated steps on the stand model (black: gains in use, green: suggested) and free-flight guess (blue)');
    for d = D
        nexttile(t3); hold on
        plot(d.cur.sim.t, d.cur.sim.sp, '--', 'Color', [0.5 0.5 0.5]);
        plot(d.cur.sim.t, d.cur.sim.th, 'k', 'LineWidth', 1.2); plot(d.sug.sim.t, d.sug.sim.th, 'Color', [0 0.6 0.2], 'LineWidth', 1.3);
        grid on; ylabel('pitch (deg)');
        title(sprintf('%.0f rpm  suggested %.2f / %.1f / %.1f', d.rpm, d.sug.g(1:3)));
    end
    for d = D
        nexttile(t3); hold on
        plot(d.flt.sim.t, d.flt.sim.sp, '--', 'Color', [0.5 0.5 0.5]); plot(d.flt.sim.t, d.flt.sim.th, 'Color', [0.1 0.4 0.9], 'LineWidth', 1.3);
        yyaxis right; plot(d.flt.sim.t, d.flt.sim.ua, 'Color', [0.75 0.8 1]); ylabel('amplitude');
        yyaxis left; grid on; ylabel('pitch (deg)'); xlabel('time (s)');
        title(sprintf('free-flight guess %.2f / %.1f / %.1f', d.flt.g(1:3)));
    end
end
% validation
V = R.validation;
if ~isempty(V)
    f4 = figure('Name', 'validation', 'Color', 'w', 'Position', [120 120 1400 900]);
    t4 = tiledlayout(f4, 3, numel(V), 'TileSpacing', 'compact', 'Padding', 'compact');
    title(t4, 'closed-loop logs (black) vs the model replaying the same setpoints (red)');
    for v = V
        nexttile(t4); hold on
        plot(v.t, v.sp, '--', 'Color', [0.5 0.5 0.5]); plot(v.t, v.pitch, 'k'); plot(v.t, v.pitchSim, 'r', 'LineWidth', 1.1);
        grid on; ylabel('pitch (deg)'); title(sprintf('%s  fit %.0f %%', v.name, v.fit), 'Interpreter', 'none');
    end
    for v = V
        nexttile(t4); hold on
        plot(v.t, v.u, 'k'); plot(v.t, v.uSim, 'r'); plot(v.t, v.lim, ':', 'Color', [0.8 0.2 0.2]); plot(v.t, -v.lim, ':', 'Color', [0.8 0.2 0.2]);
        grid on; ylabel('cyclic amplitude'); title('controller output (before limit)');
    end
    for v = V
        nexttile(t4); plot(v.t, v.rpmLog, 'k'); grid on; ylabel('rpm'); xlabel('time (s)'); title('rotor speed');
    end
end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
