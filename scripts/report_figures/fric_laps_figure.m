%% REPORT FIGURES - Section 5.4 (friction): joint error per lap, FF vs FF + Coulomb
% Bench runs of the PID wc40 on the benchmark trajectory; laps aligned with the reference.
clear; clc; close all;
csv = 'C:\Users\Enrico\OneDrive - Politecnico di Milano\Documenti\Polimi\Magistrale\Secondo Anno\Automation and Control Laboratory\CNC\analysis\laps_allineati_2026-11-30.csv';
out_dir = '../../report_figures/05_control_architecture/';
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

c_gr = [0.45 0.45 0.45];  c_ds = [0.85 0.325 0.098];   % same colours as the other figures
set(groot, 'defaultTextInterpreter', 'latex', 'defaultLegendInterpreter', 'latex', ...
    'defaultAxesTickLabelInterpreter', 'latex', 'defaultAxesFontSize', 10);

T = readtable(csv);
laps = 1:4;                                     % lap 5 excluded: the voltage saturates
E = zeros(numel(laps), 2);                      % joint RMS, mean of the four shapes [deg]
runs = {'wc40_FF_1653', 'wc40_FF_fc_1700'};
for r = 1:2
    for l = laps
        E(l, r) = mean(T.joint_rms(strcmp(T.run, runs{r}) & T.lap == l));
    end
end

f = figure('Units', 'centimeters', 'Position', [2 2 16 6], 'Color', 'w');
b = bar(laps, E, 0.8, 'EdgeColor', 'none');
b(1).FaceColor = c_gr;  b(2).FaceColor = c_ds;
hold on
for l = laps                                    % relative change above each pair
    text(l, max(E(l,:)) + 0.03, sprintf('$%+.0f\\%%$', 100*(E(l,2)/E(l,1) - 1)), ...
        'HorizontalAlignment', 'center', 'FontSize', 10);
end
xticks(laps);  xticklabels(compose('lap %d', laps));
ylabel('joint error RMS [deg]');  ylim([0 1.15*max(E(:)) + 0.05]);
grid on;  box on;  ax = gca;  ax.GridAlpha = 0.25;  ax.XGrid = 'off';
legend('linear feedforward', 'linear feedforward + Coulomb $V_c$', 'Location', 'northwest');
exportgraphics(f, [out_dir 'fric_laps.pdf'], 'ContentType', 'vector');
disp(E); disp(100*(E(:,2)./E(:,1) - 1)')