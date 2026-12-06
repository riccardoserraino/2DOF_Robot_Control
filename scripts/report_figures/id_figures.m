%% REPORT FIGURES - Section 2 (identification)
% Fits the 4 configurations (as identification.m), validates them and exports the figures of the report
% as vector PDFs in report_figures/02_model_identification/. Run from this folder.
clear; clc; close all;
run('../parameters.m');
eta = nm*ng;
data_dir = '../../data/id/';
out_dir  = '../../report_figures/02_model_identification/';
if ~exist(out_dir, 'dir'), mkdir(out_dir); end
ms = load([data_dir 'multisine_design.mat']);

% Common style
st.fs  = 10;  st.lw = 1.4;  st.ms = 5;
st.meas = [0 0 0];  st.id = [0 0.447 0.741];  st.ds = [0.85 0.325 0.098];
st.odd = [0.85 0.325 0.098];  st.even = [0.466 0.674 0.188];  st.noise = [0.5 0.5 0.5];
set(groot, 'defaultTextInterpreter', 'latex', 'defaultLegendInterpreter', 'latex', ...
    'defaultAxesTickLabelInterpreter', 'latex', 'defaultAxesFontSize', st.fs);

% Datasheet model
c0_d  = Rm*beta_eq + eta*kt*km*Kg^2;
K_d   = eta*Kg*kt/c0_d;
tau_d = Jeq*Rm/c0_d;

%% 1. Estimation and validation of the 4 configurations
motors = {'3165', '3166'};  tags = {'', '_load'};
R = struct([]);
for i = 1:2
    for j = 1:2
        est = make_iddata(load([data_dir 'data_' motors{i} '_seed30' tags{j} '.mat']).data);
        val = make_iddata(load([data_dir 'data_' motors{i} '_seed29' tags{j} '.mat']).data);
        r.motor = motors{i};  r.load = j == 2;
        sysP  = procest(est, 'P1I', procestOptions('InitialCondition', 'zero'));
        r.K   = sysP.Kp*pi/180;  r.tau = sysP.Tp1;
        c0    = eta*Kg*kt/r.K;
        r.beta = (c0 - eta*kt*km*Kg^2)/Rm;
        r.J    = r.tau*c0/Rm;
        G_ds   = idtf(180/pi*K_d, [tau_d 1 0]);
        [yc, fit] = compare(val, sysP, G_ds);
        r.fit = fit{1};  r.fit_ds = fit{2};
        % fit without the slow drift (DC offset integrated by the motor)
        tv = val.SamplingInstants;
        pe = polyfit(tv, val.y - yc{1}.y, 1);  r.drift = pe(1);
        vd = val;  vd.y = val.y - polyval(pe, tv);
        [~, fd] = compare(vd, sysP, G_ds);
        r.fit_nodrift = fd{1};  r.fit_ds_nodrift = fd{2};
        r.sys = sysP;  r.est = est;  r.val = val;
        R = [R r]; %#ok<AGROW>
    end
end
fprintf('\n%-6s %-5s %8s %8s %8s %10s %10s %7s %7s %7s %7s %8s\n', 'motor', 'load', 'K', 'tau[ms]', '1/tau', 'J[1e-3]', 'b[1e-3]', 'fit', 'fit_ds', 'fit_nd', 'fitds_nd', 'drift');
fprintf('%-6s %-5s %8.3f %8.1f %8.1f %10.2f %10.1f\n', 'ds', '-', K_d, tau_d*1e3, 1/tau_d, Jeq*1e3, beta_eq*1e3);
for r = R
    fprintf('%-6s %-5d %8.3f %8.1f %8.1f %10.2f %10.1f %7.1f %7.1f %7.1f %7.1f %8.2f\n', r.motor, r.load, r.K, r.tau*1e3, 1/r.tau, ...
        r.J*1e3, r.beta*1e3, r.fit, r.fit_ds, r.fit_nodrift, r.fit_ds_nodrift, r.drift);
end
fprintf('Sensitivity of beta to K: dbeta/beta = -%.1f * dK/K\n', c0_d/(c0_d - eta*kt*km*Kg^2));

%% 2. Fig. excitation: one period and amplitude spectrum
t = (0:ms.Ts:ms.Tp-ms.Ts)';
u = sum(ms.A .* sin(ms.w .* t + ms.phi), 2);
f = new_fig(16, 5.5);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);
plot(ax, t, u, 'Color', st.id, 'LineWidth', 1);
xlabel(ax, '$t$ [s]'); ylabel(ax, '$V$ [V]'); xlim(ax, [0 ms.Tp]); ylim(ax, [-4 4]);
title(ax, 'One period of the input', 'FontWeight', 'normal');
style_ax(ax);
ax = nexttile(tl);
stem(ax, ms.w, ms.A, 'filled', 'Color', st.id, 'LineWidth', st.lw, 'MarkerSize', st.ms);
xlabel(ax, '$\omega$ [rad/s]'); ylabel(ax, 'Amplitude [V]');
xlim(ax, [0 60]); ylim(ax, [0 0.8]);
title(ax, 'Excited frequencies', 'FontWeight', 'normal');
style_ax(ax);
exportgraphics(f, [out_dir 'id_multisine.pdf'], 'ContentType', 'vector');

%% 3. Fig. time validation (loaded motors, unseen data, zoom 8-16 s)
f = new_fig(16, 9.5);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
for r = R([R.load])
    ax = nexttile(tl);
    G_ds = idtf(180/pi*K_d, [tau_d 1 0]);
    yc = compare(r.val, r.sys, G_ds);
    tt = r.val.SamplingInstants;
    plot(ax, tt, r.val.y, 'Color', [0.6 0.6 0.6], 'LineWidth', 3); hold(ax, 'on');
    plot(ax, tt, yc{1}.y, '-', 'Color', st.id, 'LineWidth', st.lw);
    plot(ax, tt, yc{2}.y, '--', 'Color', st.ds, 'LineWidth', st.lw);
    xlim(ax, [8 12]); ylim(ax, [-15 20]); ylabel(ax, '$\theta$ [deg]');
    title(ax, sprintf('Motor %s with linkage: identified fit %.0f\\%%, datasheet fit %.0f\\%%', ...
        r.motor, r.fit, r.fit_ds), 'FontWeight', 'normal');
    style_ax(ax);
end
xlabel(ax, '$t$ [s]');
lg = legend(ax, 'measured', 'identified model', 'datasheet model', 'NumColumns', 3, 'Orientation', 'horizontal');
lg.Layout.Tile = 'south';
exportgraphics(f, [out_dir 'id_time_validation.pdf'], 'ContentType', 'vector');

%% 4. Fig. Bode: identified model, with and without the delay of the loop, datasheet and measured FRF
f = new_fig(16, 11);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
wp = logspace(0, 3, 400);
Rl = R([R.load]);
Tl = Td_fric + 0.001;                                       % 3.5 ms + ZOH (Ts/2)
for i = 1:2
    r = Rl(i);
    [w, G, ci] = frf_fft(r.est, ms.Tp, ms.k, ms.P_skip);
    [m_id, p_id] = bode(tf(180/pi*r.K, [r.tau 1 0]), wp);
    [~,    p_dl] = bode(tf(180/pi*r.K, [r.tau 1 0], 'InputDelay', Tl), wp);
    [m_ds, p_ds] = bode(tf(180/pi*K_d, [tau_d 1 0]), wp);
    ax = nexttile(tl, i);
    semilogx(ax, wp, 20*log10(squeeze(m_id)), '-', 'Color', st.id, 'LineWidth', st.lw); hold(ax, 'on');
    semilogx(ax, wp, 20*log10(squeeze(m_ds)), '--', 'Color', st.ds, 'LineWidth', st.lw);
    plot(ax, w, 20*log10(abs(G)), 'o', 'Color', st.meas, 'MarkerFaceColor', st.meas, 'MarkerSize', st.ms-1);
    xregion(ax, ms.w(1), ms.w(end), 'FaceColor', st.id, 'FaceAlpha', 0.07, 'EdgeColor', 'none');
    title(ax, sprintf('Motor %s with linkage', r.motor), 'FontWeight', 'normal');
    xlim(ax, [1 1e3]); ylim(ax, [-60 40]);
    if i == 1, ylabel(ax, 'Magnitude [dB]'); end
    style_ax(ax);
    ax = nexttile(tl, i+2);
    semilogx(ax, wp, squeeze(p_id), '-', 'Color', st.id, 'LineWidth', st.lw); hold(ax, 'on');
    semilogx(ax, wp, squeeze(p_dl), '-.', 'Color', st.even, 'LineWidth', st.lw);
    semilogx(ax, wp, squeeze(p_ds), '--', 'Color', st.ds, 'LineWidth', st.lw);
    plot(ax, w, angle(G)*180/pi, 'o', 'Color', st.meas, 'MarkerFaceColor', st.meas, 'MarkerSize', st.ms-1);
    xregion(ax, ms.w(1), ms.w(end), 'FaceColor', st.id, 'FaceAlpha', 0.07, 'EdgeColor', 'none');
    [~, p0] = bode(tf(180/pi*r.K, [r.tau 1 0]), w);  [~, p1] = bode(tf(180/pi*r.K, [r.tau 1 0], 'InputDelay', Tl), w);
    fprintf('Motor %s: phase meas - model [deg], no delay %s, with delay %s\n', r.motor, mat2str(round(angle(G(:))*180/pi - squeeze(p0), 1)'), mat2str(round(angle(G(:))*180/pi - squeeze(p1), 1)'));
    xlim(ax, [1 1e3]); ylim(ax, [-200 -90]); yticks(ax, -180:30:-90);
    xlabel(ax, '$\omega$ [rad/s]');
    if i == 1, ylabel(ax, 'Phase [deg]'); end
    style_ax(ax);
end
lg = legend(ax, 'identified model', sprintf('identified model + delay (%.1f ms)', 1e3*Tl), 'datasheet model', ...
    'measured FRF', 'excited band', 'NumColumns', 3, 'Orientation', 'horizontal');
lg.Layout.Tile = 'south';
exportgraphics(f, [out_dir 'id_bode.pdf'], 'ContentType', 'vector');

%% 5. Fig. output spectrum: excited vs non-excited frequencies (loaded motors)
f = new_fig(16, 10);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
for i = 1:2
    r = Rl(i);
    [kk, Ya, Yn] = out_spectrum(r.est, ms.Tp, ms.P_skip, 80);
    exc  = ismember(kk, ms.k);
    odd  = mod(kk, 2) == 1 & ~exc;
    even = mod(kk, 2) == 0;
    wk = 2*pi*kk/ms.Tp;
    ax = nexttile(tl);
    plot(ax, wk, 20*log10(Yn), '-', 'Color', st.noise, 'LineWidth', 1); hold(ax, 'on');
    stem(ax, wk(exc),  20*log10(Ya(exc)),  'filled', 'Color', st.id,   'LineWidth', st.lw, 'MarkerSize', st.ms, 'BaseValue', -80);
    stem(ax, wk(odd),  20*log10(Ya(odd)),  'Color', st.odd,  'LineWidth', 1, 'Marker', 's', 'MarkerSize', st.ms, 'BaseValue', -80);
    stem(ax, wk(even), 20*log10(Ya(even)), 'Color', st.even, 'LineWidth', 1, 'Marker', '^', 'MarkerSize', st.ms, 'BaseValue', -80);
    xlim(ax, [0 63]); ylim(ax, [-80 20]); ylabel(ax, '$|\Theta|$ [dB]');
    title(ax, sprintf('Motor %s with linkage', r.motor), 'FontWeight', 'normal');
    style_ax(ax);
    band = kk >= ms.k(1) & kk <= ms.k(end);                % inside the excited band
    dB = @(x) 20*log10(x);
    fprintf('\nMotor %s load, in band [dB]: excited %.1f..%.1f | odd non-exc %.1f..%.1f (mean %.1f) | even %.1f..%.1f (mean %.1f) | noise mean %.1f\n', ...
        r.motor, min(dB(Ya(exc))), max(dB(Ya(exc))), min(dB(Ya(odd&band))), max(dB(Ya(odd&band))), dB(mean(Ya(odd&band))), ...
        min(dB(Ya(even&band))), max(dB(Ya(even&band))), dB(mean(Ya(even&band))), dB(mean(Yn(band))));
    fprintf('energy ratio in band: odd %.2f %%, even %.3f %% | below band (k<7): odd %.1f dB max\n', ...
        100*sum(Ya(odd&band).^2)/sum(Ya(exc).^2), 100*sum(Ya(even&band).^2)/sum(Ya(exc).^2), max(dB(Ya(odd & kk < ms.k(1)))));
end
xlabel(ax, '$\omega$ [rad/s]');
lg = legend(ax, 'noise level of the average', 'excited', 'odd, not excited', 'even', 'NumColumns', 4, 'Orientation', 'horizontal');
lg.Layout.Tile = 'south';
exportgraphics(f, [out_dir 'id_spectrum.pdf'], 'ContentType', 'vector');
save([out_dir 'id_results.mat'], 'R', 'K_d', 'tau_d');

%% ---------------- Local functions ----------------
function z = make_iddata(data)
    if size(data,1) == 3 && size(data,2) > 3, data = data.'; end
    z = iddata(-data(:,3), data(:,2), mean(diff(data(:,1))), 'InputName', 'V', 'OutputName', 'theta', ...
               'InputUnit', 'V', 'OutputUnit', 'deg');
end

function [y, Np, P] = periods(z, Tp, P_skip)
    % Detrended output cut to whole periods after the transient; P = periods kept
    Np = round(Tp/z.Ts);  P = floor(size(z,1)/Np);
    y  = z.y(P_skip*Np+1 : P*Np);
    t  = (0:numel(y)-1)'*z.Ts;
    y  = y - polyval(polyfit(t, y, 1), t);
    P  = P - P_skip;
end

function [w, G, ci] = frf_fft(z, Tp, k, P_skip)
    % FRF from averaged periods (as identification.m) + 95% CI from the spread between periods
    [y, Np, P] = periods(z, Tp, P_skip);
    u  = z.u(P_skip*Np+1 : (P_skip+P)*Np);
    Uf = fft(reshape(u, Np, []));  Yf = fft(reshape(y, Np, []));
    G  = (mean(Yf(k+1,:), 2) ./ mean(Uf(k+1,:), 2)).';
    Gp = Yf(k+1,:) ./ Uf(k+1,:);                       % one FRF per period
    ci = 2*std(Gp, 0, 2).'/sqrt(P);
    w  = 2*pi*k/Tp;
end

function [kk, Ya, Yn] = out_spectrum(z, Tp, P_skip, kmax)
    % Amplitude spectrum of the averaged period [deg] and noise level of the average
    [y, Np, P] = periods(z, Tp, P_skip);
    Yf = fft(reshape(y, Np, []))*2/Np;
    kk = (1:kmax)';
    Ya = abs(mean(Yf(kk+1,:), 2));
    Yn = std(Yf(kk+1,:), 0, 2)/sqrt(P);
end

function f = new_fig(w, h)
    f = figure('Units', 'centimeters', 'Position', [2 2 w h], 'Color', 'w');
end

function style_ax(ax)
    grid(ax, 'on'); grid(ax, 'minor'); box(ax, 'on');
    ax.GridAlpha = 0.25; ax.MinorGridAlpha = 0.12; ax.LineWidth = 0.6;
    ax.TickLabelInterpreter = 'latex'; ax.FontSize = 10;
end
