%% REPORT FIGURES - Section 8 (Kalman filter disturbance vs friction compensator)
% Compensator characteristic of each motor and the disturbance estimated by the Kalman filter
% in a lab run (data/lqg/stime_kf_motore*.mat). Vector PDF in report_figures/08_kf_lqg_control/.
clear; clc; close all;
run('../parameters.m');
out_dir = '../../report_figures/08_kf_lqg_control/';
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

% Same style as id_figures.m
c_id = [0 0.447 0.741];  c_ds = [0.85 0.325 0.098];  c_gr = [0.45 0.45 0.45];
set(groot, 'defaultTextInterpreter', 'latex', 'defaultLegendInterpreter', 'latex', ...
    'defaultAxesTickLabelInterpreter', 'latex', 'defaultAxesFontSize', 10);

w = linspace(-3, 3, 1201)';
edges = -3:0.25:3;  wb = edges(1:end-1)' + 0.125;
f = figure('Units', 'centimeters', 'Position', [2 2 16 7.5], 'Color', 'w');
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for m = {'3165', '3166'}
    Vc = eval(['Vc_' m{1} '_ff']);  bv = eval(['bv_' m{1}]);
    kf = load(['../../data/lqg/stime_kf_motore' m{1} '.mat']);
    db = zeros(size(wb));                                % mean of -d_hat in each speed bin
    for i = 1:numel(wb)
        k = kf.omega_hat >= edges(i) & kf.omega_hat < edges(i+1);
        db(i) = -mean(kf.d_hat(k));  if nnz(k) < 200, db(i) = NaN; end
    end
    ax = nexttile(tl);
    plot(ax, w, Vc*tanh(w/w_eps), '--', 'Color', c_ds, 'LineWidth', 1.4);  hold(ax, 'on');
    plot(ax, w, bv*w, '-.', 'Color', c_gr, 'LineWidth', 1.4);
    plot(ax, w, Vc*tanh(w/w_eps) - bv*w, '-', 'Color', c_id, 'LineWidth', 2);
    plot(ax, wb, db, 'o', 'Color', 'k', 'MarkerFaceColor', 'k', 'MarkerSize', 4);
    xline(ax, 0, 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5, 'HandleVisibility', 'off');
    yline(ax, 0, 'Color', [0.7 0.7 0.7], 'LineWidth', 0.5, 'HandleVisibility', 'off');
    xlim(ax, [-3 3]);  ylim(ax, [-0.45 0.45]);
    xlabel(ax, '$\omega_{ref}$ [rad/s]');
    if strcmp(m{1}, '3165'), ylabel(ax, 'Voltage [V]'); end
    title(ax, sprintf('Motor %s', m{1}), 'FontWeight', 'normal');
    grid(ax, 'on');  box(ax, 'on');  ax.GridAlpha = 0.25;  ax.LineWidth = 0.6;
end
lg = legend(ax, 'Coulomb friction $V_c\tanh(\omega/\omega_\varepsilon)$', 'already in the linear FF $b_v\,\omega$', ...
    'compensator', 'Kalman filter estimate $-\hat d$ (lab run)', 'NumColumns', 2);
lg.Layout.Tile = 'south';
exportgraphics(f, [out_dir 'lqg_friction_estimate.pdf'], 'ContentType', 'vector');
