function compare_thrust(file, win, mass_g, savePng)
%COMPARE_THRUST  Stock 1555 prop bench test vs our 431 mm hinged rotor in flight.
%
%   compare_thrust('C:\Users\Snart\Downloads\LOG021.CSV', [18.6 30.5], 610, true)
%
% Reference: static thrust-stand test (standard PWM, ~25 V), stock prop.
% Ours: in free flight the IMU shaft axis reads thrust/weight, so
%       thrust = -az * mass   (window = free-flight part of the log).

if nargin < 1 || isempty(file), file = 'C:\Users\Snart\Downloads\LOG021.CSV'; end
if nargin < 2 || isempty(win), win = [18.6 30.5]; end
if nargin < 3 || isempty(mass_g), mass_g = 610; end
if nargin < 4, savePng = false; end

% ---------------------------------------------------------------- reference table
%        rpm     thrust kgf   elec W
ref = [ 6610    1.819        317.3
        6585    1.792        314.9
        6130    1.538        254.0
        5474    1.032        197.6
        4981    1.041        134.3
        4375    0.8102        89.94
        3658    0.5877        54.96
        2808    0.3556        27.97
        2078    0.2110        12.68
        1239    0.0989         3.853 ];
rpmR = ref(:, 1); gR = ref(:, 2) * 1000; pR = ref(:, 3);
kR = (rpmR .^ 2)' * gR / sum(rpmR .^ 4);           % g per rpm^2, fit through zero
kR_N = kR * 9.81e-3;

% ---------------------------------------------------------------- our flight
d = readtable(file);
[folder, name] = fileparts(file);
t = (d.ms - d.ms(1)) / 1000;
dt = median(diff(t));
n = max(1, round(0.25 / dt));
W = movmean(abs(d.rpm), n);
fz = movmean(-d.az, n);
m = t >= win(1) & t <= win(2) & W > 1000;
gO = fz(m) * mass_g;                               % thrust in grams
rpmO = W(m);
kO = (rpmO .^ 2)' * gO / sum(rpmO .^ 4);
kO_N = kO * 9.81e-3;

hovR = sqrt(mass_g / kR); hovO = sqrt(mass_g / kO);
pHovR = interp1(gR, pR, mass_g, 'pchip');          % stock prop electrical power at 610 g

fprintf('\nstock 1555 (bench) : K_T = %.3g N/rpm^2  -> %.0f g needs %.0f rpm, %.0f W (%.1f gf/W)\n', ...
    kR_N, mass_g, hovR, pHovR, mass_g / pHovR);
fprintf('ours 431 mm hinged : K_T = %.3g N/rpm^2  -> hover %.0f rpm\n', kO_N, hovO);
fprintf('ours / stock       : %.2fx thrust at the same rpm, hover %.0f rpm lower\n', kO / kR, hovR - hovO);
fprintf('(D^4 scaling 431/381 would be %.2fx, blades moved out on hinges ~1.45x)\n', (431 / 381)^4);

% ---------------------------------------------------------------- plot
f = figure('Name', 'thrust comparison', 'Color', 'w', 'Position', [60 60 1350 600]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Stock 1555 prop (bench) vs our 431 mm hinged rotor (%s, free flight)', name), 'Interpreter', 'none');

nexttile(tl); hold on
ww = linspace(0, 7000, 200);
scatter(rpmO, gO, 8, [0.85 0.33 0.1], 'filled', 'MarkerFaceAlpha', 0.25);
plot(ww, kO * ww.^2, '-', 'Color', [0.85 0.33 0.1], 'LineWidth', 2.5);
plot(rpmR, gR, 'ko', 'MarkerFaceColor', [0.3 0.3 0.3], 'MarkerSize', 7);
plot(ww, kR * ww.^2, 'k--', 'LineWidth', 1.8);
plot(ww, kR * (431 / 381)^4 * ww.^2, ':', 'Color', [0.2 0.5 0.9], 'LineWidth', 1.5);
yline(mass_g, 'g-', sprintf('%d g (weight)', mass_g), 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left');
xline(hovO, '-', sprintf('ours %.0f', hovO), 'Color', [0.85 0.33 0.1], 'LabelVerticalAlignment', 'bottom');
xline(hovR, 'k--', sprintf('stock %.0f', hovR), 'LabelVerticalAlignment', 'bottom');
xlabel('rpm'); ylabel('thrust (g)'); grid on; xlim([0 7000]); ylim([0 2000]);
legend('ours: flight samples (-az x mass)', sprintf('ours: K_T %.2e N/rpm^2', kO_N), ...
    'stock 1555: bench test', sprintf('stock 1555: K_T %.2e', kR_N), 'stock scaled D^4 to 431 mm', ...
    'Location', 'northwest');
title('Thrust vs RPM');

nexttile(tl); hold on
plot(rpmR, gR ./ (rpmR / 1000).^2, 'ko-', 'MarkerFaceColor', [0.3 0.3 0.3], 'LineWidth', 1.2);
yline(kR * 1e6, 'k--', 'stock mean');
yline(kO * 1e6, '-', sprintf('ours %.0f g/krpm^2 (%.2fx)', kO * 1e6, kO / kR), 'Color', [0.85 0.33 0.1], 'LineWidth', 2.5);
yline(kR * 1e6 * (431 / 381)^4, ':', 'D^4 scaled', 'Color', [0.2 0.5 0.9], 'LineWidth', 1.5);
xlabel('rpm'); ylabel('thrust / (krpm)^2   (g)'); grid on; xlim([0 7000]); ylim([0 1.2 * kR * 1e6 * (431 / 381)^4]);
title('Thrust coefficient (flat line = ideal T ~ rpm^2)');

if savePng
    exportgraphics(f, fullfile(folder, 'thrust_comparison.png'), 'Resolution', 110);
end
end
