%% REPORT FIGURES - Section 6.2 (PID tuning on the robot)
% Joint error per lap for the tested designs (aligned laps of compare_controllers) and
% predicted vs measured chattering. Vector PDFs in report_figures/06_pid_control/.
clear; clc; close all;
run('../parameters.m');
an = 'C:\Users\Enrico\OneDrive - Politecnico di Milano\Documenti\Polimi\Magistrale\Secondo Anno\Automation and Control Laboratory\CNC\analysis\';
out_dir = '../../report_figures/06_pid_control/';
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
set(groot, 'defaultTextInterpreter', 'latex', 'defaultLegendInterpreter', 'latex', ...
    'defaultAxesTickLabelInterpreter', 'latex', 'defaultAxesFontSize', 10);

% laps of every test (wc40 / pm60 / N5 is the common reference)
folders = {'2026-11-30_wc20_vs_wc30', '2026-11-30_wc30_vs_wc40', '2026-11-30_wc40_vs_wc50', ...
           '2026-11-30_pm45_vs_wc40_vs_pm75', '2026-11-30_N3_vs_wc40_vs_N10'};
T = table();
for i = 1:numel(folders), T = [T; readtable([an folders{i} '\laps.csv'])]; end %#ok<AGROW>
lab = erase(T.controller, 'PID - ');
%        label   wc  pm  nN
tests = {'wc20', 20, 60, 5;  'wc30', 30, 60, 5;  'wc40', 40, 60, 5;  'wc50', 50, 60, 5;
         'pm45', 40, 45, 5;  'pm75', 40, 75, 5;  'N3',   40, 60, 3;  'N10',  40, 60, 10};
nt = size(tests, 1);
E = zeros(nt, 5);  V = zeros(nt, 5);  Uhf = zeros(nt, 1);  noise = zeros(nt, 1);
for i = 1:nt
    x = T(strcmp(lab, tests{i,1}), :);
    for l = 1:5
        y = x(x.lap == l, :);  y = y(1:4, :);                % the four shapes (rows repeated across folders)
        E(i,l) = mean(y.joint_rms_deg);  V(i,l) = mean(y.v_mean_mm_s);
    end
    Uhf(i) = mean(x.u_hf_rms_V(x.lap == 1));
    noise(i) = mean([pid_noise(k_3165_load, tau_3165_load, Td_fric + 0.001, tests{i,2:4}), ...
                     pid_noise(k_3166_load, tau_3166_load, Td_fric + 0.001, tests{i,2:4})]);
end
disp(table(tests(:,1), E, Uhf, noise, Uhf./noise, 'VariableNames', {'test', 'joint_rms', 'u_hf_lap1', 'noise_pred', 'ratio'}))

%% Fig. 1: joint error per lap, one parameter changed at a time
col = lines(7);  ref = [0 0 0];
groups = {{'wc20', 'wc30', 'wc40', 'wc50'}, {'pm45', 'wc40', 'pm75'}, {'N3', 'wc40', 'N10'}};
names  = {{'$\omega_c = 20$', '$\omega_c = 30$', '$\omega_c = 40$', '$\omega_c = 50$'}, ...
          {'$\varphi_m = 45^\circ$', '$\varphi_m = 60^\circ$', '$\varphi_m = 75^\circ$'}, ...
          {'$n_N = 3$', '$n_N = 5$', '$n_N = 10$'}};
ttl = {'crossover $\omega_c$ (rad/s)', 'phase margin $\varphi_m$', 'derivative filter $n_N$'};
f = figure('Units', 'centimeters', 'Position', [2 2 16 6.5], 'Color', 'w');
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
for g = 1:3
    ax = nexttile(tl);  hold(ax, 'on');
    jc = 0;
    for j = 1:numel(groups{g})
        i = find(strcmp(tests(:,1), groups{g}{j}));
        if strcmp(groups{g}{j}, 'wc40'), c = ref; lw = 2; mk = 's'; else, jc = jc + 1; c = col(min(jc + (jc == 3), 4),:); lw = 1.3; mk = 'o'; end
        plot(ax, V(i,:), E(i,:), ['-' mk], 'Color', c, 'MarkerFaceColor', c, 'LineWidth', lw, 'MarkerSize', 4);
    end
    title(ax, ttl{g}, 'FontWeight', 'normal');
    xlabel(ax, 'lap speed of $C$ [mm/s]');
    if g == 1, ylabel(ax, 'joint error RMS [deg]'); end
    legend(ax, names{g}, 'Location', 'northwest', 'FontSize', 8);
    xlim(ax, [50 450]);  ylim(ax, [0 8]);  grid(ax, 'on');  box(ax, 'on');  ax.GridAlpha = 0.25;
end
exportgraphics(f, [out_dir 'pid_tuning_laps.pdf'], 'ContentType', 'vector');

%% Fig. 2: effect of the feedforward: contour error per lap and XY of the fastest lap of the rhombus
T2 = [readtable([an '2026-11-30_wc20_vs_wc20_FF_vs_wc40_FF\laps.csv']); readtable([an '2026-11-30_wc20_vs_wc40_vs_wc40_FF\laps.csv'])];
lab2 = erase(erase(T2.controller, 'PID + FF - '), 'PID - ');
runs = {'wc20', 'wc40', 'wc20_FF', 'wc40_FF'};
leg  = {'PID, $\omega_c = 20$', 'PID, $\omega_c = 40$', 'PID + FF, $\omega_c = 20$', 'PID + FF, $\omega_c = 40$'};
sty  = {'--o', '--s', '-o', '-s'};  cl = {[0 0.447 0.741], [0 0 0], [0 0.447 0.741], [0 0 0]};
Ec = zeros(4, 5);  Vl = Ec;
for i = 1:4
    x = T2(strcmp(lab2, runs{i}), :);
    for l = 1:5
        y = x(x.lap == l, :);  y = y(1:4, :);
        Ec(i,l) = mean(y.con_rms_mm);  Vl(i,l) = mean(y.v_mean_mm_s);
    end
end
f = figure('Units', 'centimeters', 'Position', [2 2 16 8.5], 'Color', 'w');
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);  hold(ax, 'on');
for i = 1:4
    plot(ax, Vl(i,:), Ec(i,:), sty{i}, 'Color', cl{i}, 'MarkerFaceColor', cl{i}, 'LineWidth', 1.4, 'MarkerSize', 4);
end
set(ax, 'YScale', 'log');  ylim(ax, [0.15 12]);  yticks(ax, [0.2 0.5 1 2 5 10]);
yticklabels(ax, {'0.2', '0.5', '1', '2', '5', '10'});  xlim(ax, [50 450]);
grid(ax, 'on');  box(ax, 'on');  ax.GridAlpha = 0.25;
xlabel(ax, 'lap speed of $C$ [mm/s]');  ylabel(ax, 'contour error RMS [mm]');
legend(ax, leg, 'Location', 'southoutside', 'NumColumns', 2, 'FontSize', 8);
title(ax, '(a) contour error per lap', 'FontWeight', 'normal');
% XY: fastest lap of the rhombus, PID wc40 with and without FF
ax = nexttile(tl);  hold(ax, 'on');
files = {'CNC_pid_ff_wc40_20261130_160322_7', 'CNC_pid_ff_wc40_FF_20261130_165340_7'};
cxy = {[0.85 0.325 0.098], [0 0.447 0.741]};  sxy = {'--', '-'};
for i = 1:2
    R = load([an files{i} '.mat']);  fn = fieldnames(R);  g = @(p) R.(fn{find(startsWith(fn, p), 1)});
    xd = g('xc_des'); yd = g('yc_des'); xr = g('xc_real'); yr = g('yc_real');  xd = xd(:); yd = yd(:); xr = xr(:); yr = yr(:);
    t = (0:numel(xr)-1)'*0.002;  tr = R.traj;  fa = tr.fasi;
    k1 = find(hypot(xd - xd(1), yd - yd(1)) > 1e-5, 1);  k2 = find(hypot(tr.x - tr.x(1), tr.y - tr.y(1)) > 1e-5, 1);
    ta = t - (t(k1) - tr.t(k2));                          % aligned with traj.fasi
    q = find(strcmp({fa.gruppo}, 'rombo') & [fa.giro] == 5);  idx = ta >= fa(q).t_ini & ta < fa(q).t_fin;
    if i == 1, plot(ax, 1e3*xd(idx), 1e3*yd(idx), '-', 'Color', [0.6 0.6 0.6], 'LineWidth', 3); end
    plot(ax, 1e3*xr(idx), 1e3*yr(idx), sxy{i}, 'Color', cxy{i}, 'LineWidth', 1.4);
end
axis(ax, 'equal');  grid(ax, 'on');  box(ax, 'on');  ax.GridAlpha = 0.25;
xlabel(ax, '$x$ [mm]');  ylabel(ax, '$y$ [mm]');
legend(ax, 'desired', 'PID, $\omega_c = 40$', 'PID + FF, $\omega_c = 40$', 'Location', 'southoutside', 'NumColumns', 1, 'FontSize', 8);
title(ax, '(b) rhombus, fastest lap (0.7 s)', 'FontWeight', 'normal');
exportgraphics(f, [out_dir 'pid_ff_laps.pdf'], 'ContentType', 'vector');

%% ---------------- Local functions ----------------
function n = pid_noise(K, tau, T, wc, pm, nN)
% Voltage step caused by one encoder count, max |C/(1+L)| * count, design of pid_tune.m
s = tf('s');  G = tf(K, [tau 1 0], 'InputDelay', T);  wI = wc/5;  N = nN*wc;  jw = 1j*wc;
c = exp(1j*deg2rad(-180 + pm))/freqresp(G, wc);  a = 1 + wI/jw;  b = N*jw/(jw + N);
x = [real(a) real(b); imag(a) imag(b)] \ [real(c); imag(c)];
C = x(1) + x(1)*wI/s + x(2)*N*s/(s + N);
w = logspace(-1, 4, 4000);
n = max(abs(squeeze(freqresp(C/(1 + C*G), w))))*2*pi/4096;
end