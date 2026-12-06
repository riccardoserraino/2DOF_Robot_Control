function R = plot_runs(runs, traj_id, t_skip, opt)
% PLOT_RUNS  Errors and voltages of saved runs along the path (shapes highlighted), plus a
%            runs_stats_<date>.txt report that pp_tune_analyze.m reads like a pp_tune report.
%
% HOW TO USE (any run saved by run_and_save: simulation or robot, PID or PP)
%   runs = {
%   %  file (name only is enough)              type    label        [wn zeta ifac obs] (optional)
%     'Model_pp_obs_20261201_101500_7.mat',    'PP',   'B0 sim',    [28 1.5 0.25 2.5]
%     'CNC_pp_obs_B0_20261201_160000_7.mat',   'PP',   'B0 robot',  [28 1.5 0.25 2.5]
%     'CNC_pid_ff_wc40_20261201_150000_7.mat', 'PID',  'PID robot', []
%   };
%   plot_runs(runs)                    % benchmark path (traj_id = 7), analysis from 1.5 s
%   plot_runs(runs, 7, 2.0)            % other start of the analysis
%   R = plot_runs(runs, 7, 1.5, struct('write', false))   % no stats file
%   plot_runs(runs, 7, 0, struct('zoom', 'auto'))   % + voltages zoom (ringing), or [t0 t1]
% runs: same rows as validate_controllers.m ({file, type, label}); the 4th column is optional:
%   the design parameters, used only as x axis by pp_tune_analyze (the margins are always
%   computed from the gains saved in the file). Old 2-column lists {file, label} also work.
%
% WHAT IT COMPUTES FOR EVERY RUN
%   MODEL (from the gains in the file, real loop with the delay Td = Ts/2 + 3.5 ms):
%     L = Cfb*G*exp(-s*Td)  (u = -Cfb*y)  ->  crossover wc, PM, GM, Ms = max|1/(1+L)|,
%     chatter = one encoder count x max|Cfb| above 100 rad/s, slowest closed-loop pole,
%     observer poles (PP)
%   DATA (from the logged signals, after t_skip):
%     tracking |p - p_des| at the same instant, contour = distance from the desired path,
%     RMS and max over the whole run, per speed level (pp_laps.m) and per shape;
%     peak |u| and RMS of u above 20 Hz (measured chatter)
% FIGURES: tracking + contour error along the time; voltages of both motors. Every shape
%   (circle, square, rhombus, eight) is shaded and named, dotted lines = new speed level.
% REPORT: data/<sim|lab>/runs_stats_<date>_<time>.txt (folder of the first run), same format
%   as pp_tune: open it with pp_tune_analyze.m (study_file = its name) to rank the runs.

if nargin < 2 || isempty(traj_id), traj_id = genera_traiettoria('prova_finale'); end   % benchmark path
if nargin < 3 || isempty(t_skip),  t_skip  = 1.5; end
if nargin < 4, opt = struct(); end
def = struct('write', true, 'zoom', [], 'Td', 0.001 + 0.0035, 'Ts', 0.002, 'N_pid', 100, 'f_hf', 20, ...
             'lim', [6; 60; 1.6; 0.25; 10; 40; 6]);   % same order as pp_tune / pole_place
fn = fieldnames(def);
for i = 1:numel(fn), if ~isfield(opt, fn{i}), opt.(fn{i}) = def.(fn{i}); end, end
here = fileparts(mfilename('fullpath'));                        % .../scripts/plot
addpath(fullfile(here, '..', 'trajectory'), ...                 % traj_select.m
        fullfile(here, '..', 'control', 'pole_placement', 'utils'));   % pp_laps.m
data = fullfile(here, '..', '..', 'data');
Vmax = opt.lim(1);

%% 1. Read the runs
if size(runs, 2) == 2, runs = [runs(:, 1), repmat({''}, size(runs, 1), 1), runs(:, 2)]; end
n = size(runs, 1);
D = cell(n, 1);
for k = 1:n
    file = find_file(runs{k, 1}, data);
    D{k} = read_run(file, t_skip);
    D{k}.file  = file;
    D{k}.label = runs{k, 3};
    D{k}.type  = runs{k, 2};
    if isempty(D{k}.type)                                       % from the model name
        if contains(file, '_pp_'), D{k}.type = 'PP'; else, D{k}.type = 'PID'; end
    end
    D{k}.par = nan(1, 4);
    if size(runs, 2) >= 4 && numel(runs{k, 4}) == 4, D{k}.par = runs{k, 4}(:).'; end
end
D = [D{:}];

%% 2. Time windows of the shapes and of the speed levels (from the path itself)
[S, lev_t0] = shape_windows(traj_id);

%% 3. Table: errors per run and per shape
R = struct('run', {}, 'shape', {}, 'con_rms', {}, 'con_max', {}, 'tip_rms', {}, ...
           'tip_max', {}, 'u_max', {}, 'hf', {});
fprintf('\n%-22s %-8s %8s %8s %8s %8s %7s %7s\n', 'run', 'shape', 'conRMS', 'conMax', ...
        'tipRMS', 'tipMax', 'u max', 'HF');
fprintf('%-22s %-8s %8s %8s %8s %8s %7s %7s\n', '', '', '[mm]', '[mm]', '[mm]', '[mm]', '[V]', '[V]');
for k = 1:n
    d = D(k);
    for s = 1:numel(S) + 1
        if s <= numel(S)
            in = d.t >= S(s).t0 & d.t < S(s).t1;  name = S(s).name;
        else
            in = true(size(d.t));                 name = 'all';
        end
        if nnz(in) < 10, continue; end
        r = struct('run', d.label, 'shape', name, ...
                   'con_rms', rms_(d.con(in)), 'con_max', max(d.con(in)), ...
                   'tip_rms', rms_(d.tip(in)), 'tip_max', max(d.tip(in)), ...
                   'u_max', max(abs([d.u1(in); d.u2(in)])), ...
                   'hf', max(hf_rms(d.u1(in), d.Ts, opt.f_hf), hf_rms(d.u2(in), d.Ts, opt.f_hf)));
        R(end+1) = r; %#ok<AGROW>
        fprintf('%-22s %-8s %8.3f %8.3f %8.3f %8.3f %7.2f %7.3f\n', r.run, r.shape, r.con_rms, ...
                r.con_max, r.tip_rms, r.tip_max, r.u_max, r.hf);
    end
end

%% 4. Figure: tracking and contour error along the time
cc = lines(n);
t_end = max(arrayfun(@(d) d.t(end), D));
figure('Name', 'Errors along the path', 'Color', 'w', 'Position', [40 60 1300 750]);
q = {'tip', 'tracking error |p - p_{des}| [mm]';  'con', 'contour error (distance from the path) [mm]'};
for p = 1:2
    ax = subplot(2, 1, p);  hold on;  grid on;  box on;
    ymax = 0;
    for k = 1:n
        y = D(k).(q{p, 1});
        [tp, yp] = thin(D(k).t, y, 4000);          % same picture, far fewer points
        plot(tp, yp, 'Color', cc(k, :), 'LineWidth', 1, 'DisplayName', D(k).label);
        ymax = max(ymax, prctile_(y, 99.9));
    end
    ylim([0 1.15*max(ymax, 0.1)]);
    shade(ax, S, lev_t0);
    ylabel(q{p, 2});
    if p == 1, legend('Location', 'northeast'); title('Errors along the run'); end
    if p == 2, xlabel('t [s]'); end
    xlim([t_skip, t_end]);
end

%% 5. Figure: voltages along the time
figure('Name', 'Voltages along the path', 'Color', 'w', 'Position', [80 60 1300 750]);
mq = {'u1', 'voltage motor 3165 [V]';  'u2', 'voltage motor 3166 [V]'};
for p = 1:2
    ax = subplot(2, 1, p);  hold on;  grid on;  box on;
    for k = 1:n
        [tp, yp] = thin(D(k).t, D(k).(mq{p, 1}), 4000);
        plot(tp, yp, 'Color', cc(k, :), 'LineWidth', 0.8, 'DisplayName', D(k).label);
    end
    yline(Vmax, 'k:', 'HandleVisibility', 'off');  yline(-Vmax, 'k:', 'HandleVisibility', 'off');
    ylim(1.15*Vmax*[-1 1]);
    shade(ax, S, lev_t0);
    ylabel(mq{p, 2});
    if p == 1, legend('Location', 'northeast'); title('Applied voltages (dotted: saturation)'); end
    if p == 2, xlabel('t [s]'); end
    xlim([t_skip, t_end]);
end

%% 5b. Figure: voltages in a short window, every sample (ringing)
% Along the whole run a 30 Hz oscillation is only a thicker line; in a window of ~1.5 s
% its period (~30 ms) is visible. Frequency tells the cause: 25-40 Hz observer,
% 5-7 Hz low phase margin, 1-3 Hz integral.
if ~isempty(opt.zoom)
    if ischar(opt.zoom)                              % 'auto': fastest laps of the first shape
        if numel(lev_t0) >= 3, t0 = lev_t0(3); else, t0 = t_skip + 1; end
        win = [t0, t0 + 1.5];
    else
        win = opt.zoom(:).';
    end
    figure('Name', 'Voltages zoom', 'Color', 'w', 'Position', [120 60 1300 750]);
    for p = 1:2
        subplot(2, 1, p);  hold on;  grid on;  box on;
        for k = 1:n
            in = D(k).t >= win(1) & D(k).t <= win(2);
            plot(D(k).t(in), D(k).(mq{p, 1})(in), 'Color', cc(k, :), 'LineWidth', 1, ...
                 'DisplayName', sprintf('%s (HF %.3f V)', D(k).label, ...
                 hf_rms(D(k).(mq{p, 1})(in), D(k).Ts, opt.f_hf)));
        end
        ylabel(mq{p, 2});  xlim(win);
        legend('Location', 'northeast');
        if p == 1, title(sprintf('Voltages, every sample, %.1f-%.1f s (HF = RMS above %g Hz)', ...
                                 win, opt.f_hf)); end
        if p == 2, xlabel('t [s]'); end
    end
end

%% 6. Report runs_stats_<date>.txt (format of pp_tune: read by pp_tune_analyze.m)
if opt.write
    write_stats(D, R, S, traj_id, t_skip, opt);
end
if nargout == 0, clear R; end
end


%% ---------------- local functions ----------------
function write_stats(D, R, S, traj_id, t_skip, opt)
% One block per run, written like a pp_tune design block:
%   ==== NN label   (wn .. rad/s, zeta .., lambda = .. x zeta*wn = .. rad/s, observer ..x = [..] rad/s)
%   requirement lines (value of motor 3165 and 3166, * = not met)
%   result, run file, errors all / errors level N / errors shape <name>
lab = {'peak voltage [V]', 'phase margin [deg]', 'Ms [-]', 'chatter [V]', 'slowest pole [rad/s]', ...
       'crossover wc [rad/s]', 'gain margin [dB]'};
is_min = [false; true; false; false; true; false; true];      % true = value must be ABOVE the limit
L = {};
L{end+1} = sprintf('RUNS_STATS   %s', datestr(now)); %#ok<TNOW1,DATST>
L{end+1} = sprintf('runs saved by run_and_save, path %s, analysis after t_skip = %g s, %d runs', ...
                   path_name(traj_id), t_skip, numel(D));
L{end+1} = sprintf('MODEL from the saved gains, loop with delay Td = %g ms; peak voltage = measured max|u|', 1e3*opt.Td);
L{end+1} = '';
L{end+1} = 'REQUIREMENTS';
for j = 1:numel(lab)
    if is_min(j), sgn = '>='; else, sgn = '<='; end
    L{end+1} = sprintf('  %-22s %s %g', lab{j}, sgn, opt.lim(j)); %#ok<AGROW>
end
L{end+1} = '  * = requirement not met';
L{end+1} = '';
for k = 1:numel(D)
    d = D(k);
    M = loop_model(d, opt);                         % 7 x 2 requirement values, observer, poles
    M.val(1, :) = [max(abs(d.u1)), max(abs(d.u2))];  % measured peak voltage of the run
    bad = (M.val > opt.lim & ~is_min) | (M.val < opt.lim & is_min);
    p = d.par;                                       % wn zeta ifac obs (NaN if not given)
    if isnan(p(4)) && ~isnan(M.obs), p(4) = M.obs; end
    L{end+1} = sprintf('==== %02d  %s   (wn %g rad/s, zeta %g, lambda = %g x zeta*wn = %.1f rad/s, observer %gx = %s rad/s)', ...
                       k, d.label, p(1), p(2), p(3), p(3)*p(2)*p(1), round(p(4), 2), vec_str(M.p_obs, 0)); %#ok<AGROW>
    L{end+1} = sprintf('    type %s, controller poles %s rad/s', d.type, vec_str(M.p_ctrl, 1));
    L{end+1} = sprintf('    %-22s %-10s %10s %10s', 'requirement', 'limit', 'motor 3165', 'motor 3166');
    for j = 1:numel(lab)
        if is_min(j), sgn = '>='; else, sgn = '<='; end
        L{end+1} = sprintf('    %-22s %s %-7.3g %9.3f%s %9.3f%s', lab{j}, sgn, opt.lim(j), ...
                           M.val(j, 1), star(bad(j, 1)), M.val(j, 2), star(bad(j, 2))); %#ok<AGROW>
    end
    failed = regexprep(lab(any(bad, 2)), ' \[.*\]', '');
    if isempty(failed), verdict = 'all met'; else, verdict = ['NOT met: ' strjoin(failed, ', ')]; end
    L{end+1} = sprintf('    result: %s', verdict);
    L{end+1} = sprintf('    run file(s): %s', d.file);
    r = R(strcmp({R.run}, d.label) & strcmp({R.shape}, 'all'));
    L{end+1} = sprintf('    errors all     : con RMS %.3f max %.3f | tip RMS %.3f max %.3f mm | joint NaN / NaN deg | HF %.3f V', ...
                       r(1).con_rms, r(1).con_max, r(1).tip_rms, r(1).tip_max, r(1).hf);
    E = pp_laps(d, traj_id);                         % per speed level (1 = slow laps)
    for j = 1:numel(E)
        L{end+1} = sprintf('    errors level %d : con RMS %.3f max %.3f | tip RMS %.3f max %.3f mm   (speeds %s)', ...
                           E(j).level, E(j).con_rms, E(j).con_max, E(j).tip_rms, E(j).tip_max, ...
                           mat2str(E(j).speeds, 3)); %#ok<AGROW>
    end
    for s = 1:numel(S)                               % per shape
        r = R(strcmp({R.run}, d.label) & strcmp({R.shape}, S(s).name));
        if isempty(r), continue; end
        L{end+1} = sprintf('    errors shape %-8s: con RMS %.3f max %.3f | tip RMS %.3f max %.3f mm | u max %.2f V | HF %.3f V', ...
                           S(s).name, r(1).con_rms, r(1).con_max, r(1).tip_rms, r(1).tip_max, r(1).u_max, r(1).hf); %#ok<AGROW>
    end
    L{end+1} = '';
end
folder = fileparts(D(1).file);
out = fullfile(folder, ['runs_stats_' datestr(now, 'yyyymmdd_HHMMSS') '.txt']); %#ok<TNOW1,DATST>
fid = fopen(out, 'w');  fprintf(fid, '%s\n', L{:});  fclose(fid);
fprintf('\nStats saved in %s\n  -> pp_tune_analyze.m with study_file = ''%s''\n', out, out);
end

function M = loop_model(d, opt)
% Margins of both motors from the gains saved in the run (same loop as pp_core / pole_place).
M.val = nan(7, 2);  M.p_obs = [];  M.p_ctrl = [];  M.obs = NaN;
mot = {'3165', '3166'};
q = 360/4096;                                         % one encoder count [deg]
w  = logspace(-1, log10(pi/opt.Ts), 600);
wh = logspace(2, log10(pi/opt.Ts), 60);
for i = 1:2
    m = mot{i};
    k = val(d.S, ['k_' m '_load']);  tau = val(d.S, ['tau_' m '_load']);
    if isempty(k) || isempty(tau), continue; end
    A = [0 1; 0 -1/tau];  B = [0; -k*180/pi/tau];  C = [1 0];
    G = ss(A, B, C, 0);
    switch upper(d.type)
        case 'PP'      % u = -Kx*xhat - Ki*eI, xhat' = A_obs*xhat + B*u + L*y, eI' = -y
            Kx = val(d.S, ['Kx_' m]);  Ki = val(d.S, ['Ki_' m]);
            Ao = val(d.S, ['A_obs_' m]);  Bo = val(d.S, ['B_obs_' m]);
            if isempty(Kx) || isempty(Ao), continue; end
            Ac  = [Ao - Bo(:,1)*Kx, -Bo(:,1)*Ki; zeros(1, 2), 0];
            Cfb = -ss(Ac, [Bo(:,2); -1], [-Kx, -Ki], 0);
            pc  = eig([A, zeros(2,1); -C, 0] - [B; 0]*[Kx, Ki]);     % controller poles
            po  = eig(Ao);                                          % observer poles
            slow = min(abs(real([pc; po])));
            if i == 1
                M.p_ctrl = sort(-real(pc)).';  M.p_obs = sort(abs(po)).';
                M.obs = max(abs(po))/max(abs(pc));                  % observer factor
            end
        otherwise      % PID block, parallel form, filter N on the derivative
            kp = val(d.S, ['kp_' m]);  ki = val(d.S, ['ki_' m]);  kd = val(d.S, ['kd_' m]);
            if isempty(kp), continue; end
            N = val(d.S, 'N_pid');  if isempty(N), N = opt.N_pid; end
            s = tf('s');
            Cfb = ss(kp + ki/s + kd*N*s/(s + N));
            slow = min(abs(real(pole(feedback(G*Cfb, 1)))));
    end
    Ld = G*Cfb;  Ld.InputDelay = opt.Td;             % loop opened at the motor input
    [gm, pm, ~, wc] = margin(Ld);
    Ms = max(abs(1./(1 + squeeze(freqresp(Ld, w)))));
    ch = q*max(abs(squeeze(freqresp(Cfb, wh))));
    M.val(2:7, i) = [pm; Ms; ch; slow; wc; 20*log10(gm)];
end
end

function v = val(S, name)
% variable name, or name_<tag>, from the loaded run file ([] if missing)
v = [];
f = fieldnames(S);
i = find(strcmp(f, name), 1);
if isempty(i), i = find(startsWith(f, [name '_']), 1); end
if ~isempty(i), v = S.(f{i}); end
end

function s = vec_str(v, nd)
% '[a b c]' with nd decimals, '[]' if empty (always with brackets: read by pp_tune_analyze)
s = ['[' strjoin(arrayfun(@(x) sprintf('%.*f', nd, x), v(:).', 'UniformOutput', false), ' ') ']'];
end

function s = star(b)
if b, s = '*'; else, s = ' '; end
end

function f = find_file(name, data)
% full path of a run file: as given, or in data/, data/sim, data/lab
cand = {name, fullfile(data, name), fullfile(data, 'sim', name), fullfile(data, 'lab', name)};
for i = 1:numel(cand)
    if isfile(cand{i}), f = char(java.io.File(cand{i}).getCanonicalPath()); return; end
end
error('Run file not found: %s', name);
end

function d = read_run(file, t_skip)
% Signals of one run after t_skip: tip errors [mm] and applied voltages [V].
S = load(file);
[xd, t] = sig(S, 'xc_des');   yd = sig(S, 'yc_des');
[xr, tr] = sig(S, 'xc_real'); yr = sig(S, 'yc_real');           % robot
if isempty(xr), [xr, tr] = sig(S, 'xc_sim'); yr = sig(S, 'yc_sim'); end   % simulation
u1 = sig(S, 'usat_3165');  u2 = sig(S, 'usat_3166');            % voltage after the saturation
if isempty(u1), u1 = sig(S, 'u_3165');  u2 = sig(S, 'u_3166'); end
assert(~isempty(xd) && ~isempty(xr), '%s: tip signals not found.', file);
xr = interp1(tr, xr, t, 'linear', 'extrap');   yr = interp1(tr, yr, t, 'linear', 'extrap');
k  = t >= t_skip;
d.S   = S;
d.t   = t(k);
d.Ts  = median(diff(t));
d.tip = 1e3*hypot(xr(k) - xd(k), yr(k) - yd(k));
d.con = 1e3*dist_to_path(xr(k), yr(k), xd(k), yd(k), round(1.0/d.Ts));
d.u1  = fit_len(u1, numel(t), k);   d.u2 = fit_len(u2, numel(t), k);
d.file = '';  d.label = '';  d.type = '';  d.par = nan(1, 4);
end

function [x, t] = sig(S, name)
% To Workspace signal saved as <name> or <name>_<tag> (timeseries or structure with time)
x = [];  t = [];
f = fieldnames(S);
i = find(strcmp(f, name) | startsWith(f, [name '_']), 1);
if isempty(i), return; end
v = S.(f{i});
if isa(v, 'timeseries'), x = squeeze(v.Data);  t = v.Time;
elseif isstruct(v) && isfield(v, 'signals'), x = squeeze(v.signals.values);  t = v.time;
else, x = v;  t = (0:numel(v)-1).'*0.002;
end
x = double(x(:));  t = double(t(:));
end

function y = fit_len(x, n, k)
% voltage on the same samples as the tip signals
if isempty(x), y = nan(nnz(k), 1); return; end
x = x(1:min(end, n));  x(end+1:n) = NaN;
y = x(k);
end

function d = dist_to_path(xs, ys, xd, yd, W)
% Distance of each tip point from the desired path seen as a polyline: nearest desired
% sample searched within +-W samples of the same instant, then projection on the two
% segments around it (fast, and the result does not depend on the sampling).
n = numel(xs);  best = inf(n, 1);  ib = (1:n).';
for s = -W:W
    j = min(max((1:n).' + s, 1), n);
    q = (xs - xd(j)).^2 + (ys - yd(j)).^2;
    m = q < best;  best(m) = q(m);  ib(m) = j(m);
end
d = sqrt(best);
for s = [-1 0]                                   % segment before and after the nearest sample
    a = ib + s;  b = a + 1;  ok = a >= 1 & b <= n;
    ax = xd(a(ok));  ay = yd(a(ok));  bx = xd(b(ok)) - ax;  by = yd(b(ok)) - ay;
    u = min(max(((xs(ok) - ax).*bx + (ys(ok) - ay).*by)./max(bx.^2 + by.^2, eps), 0), 1);
    d(ok) = min(d(ok), hypot(xs(ok) - ax - u.*bx, ys(ok) - ay - u.*by));
end
end

function [S, lev_t0] = shape_windows(traj_id)
% Time window of every shape and start of every speed level, asked to the path itself:
% traj_select(-1 - i, id) = [speed, start, end, shape code] of level i (paths with levels).
names = {'square', 'circle', 'rhombus', 'eight'};          % shape codes of traj_sequence.m
S = struct('name', {}, 't0', {}, 't1', {});  lev_t0 = [];
Lv = traj_levels(traj_id);  nLev = numel(Lv);
if nLev == 0
    [~, t_lap, ~, ~, t_end] = traj_select(-1, traj_id);                                                % one shape, one speed
    single = {'square', 'square', 'circle', 'triangle', 'star', 'rhombus', 'sequence', 'eight'};
    S(1) = struct('name', single{min(traj_id, end)}, 't0', t_lap, 't1', t_end);
    return
end
for i = 1:nLev
    t0 = Lv(i).t0;  t1 = Lv(i).t1;  code = Lv(i).code;
    lev_t0(end+1) = t0; %#ok<AGROW>
    if code >= 1 && code <= numel(names), nm = names{code}; else, nm = 'laps'; end
    if isempty(S) || ~strcmp(S(end).name, nm)
        S(end+1) = struct('name', nm, 't0', t0, 't1', t1); %#ok<AGROW>
    else
        S(end).t1 = t1;                                     % same shape: extend its window
    end
end
end

function shade(ax, S, lev_t0)
% Shaded band and name for every shape, dotted line at the start of every speed level.
col = [0.85 0.92 1.00; 1.00 0.92 0.80; 0.88 0.97 0.86; 0.96 0.88 0.98];
yl = ylim(ax);
for s = 1:numel(S)
    c = col(1 + mod(s - 1, size(col, 1)), :);
    h = patch(ax, [S(s).t0 S(s).t1 S(s).t1 S(s).t0], [yl(1) yl(1) yl(2) yl(2)], c, ...
              'EdgeColor', 'none', 'HandleVisibility', 'off');   % opaque: no OpenGL transparency
    uistack(h, 'bottom');
    text(ax, (S(s).t0 + S(s).t1)/2, yl(2), S(s).name, 'HorizontalAlignment', 'center', ...
         'VerticalAlignment', 'top', 'FontWeight', 'bold', 'Color', [0.3 0.3 0.3]);
end
for t0 = lev_t0
    xline(ax, t0, ':', 'Color', [0.55 0.55 0.55], 'HandleVisibility', 'off');
end
set(ax, 'Layer', 'top');
end

function [tp, yp] = thin(t, y, nb)
% Fewer points for plotting: the samples are split into nb bins and each bin keeps its minimum
% and its maximum (in time order). Peaks and the noise band look the same as with all the
% samples (a 55 s run has ~28000 per signal), but the figure needs ~7x less memory to print.
n = numel(t);
if n <= 2*nb, tp = t; yp = y; return; end
e  = round(linspace(0, n, nb + 1));                 % bin edges
tp = zeros(2*nb, 1);  yp = tp;
for b = 1:nb
    i = e(b) + 1 : e(b + 1);
    [~, a] = min(y(i));  [~, c] = max(y(i));
    k = sort([a c]);                                 % keep the time order inside the bin
    tp(2*b - 1 : 2*b) = t(i(k));  yp(2*b - 1 : 2*b) = y(i(k));
end
end

function r = rms_(x)
x = x(~isnan(x));
if isempty(x), r = NaN; else, r = sqrt(mean(x.^2)); end
end

function v = hf_rms(u, Ts, f_hf)
% RMS of the part of u above f_hf, from the FFT (Parseval)
u = u(~isnan(u));
if numel(u) < 32, v = NaN; return; end
u = u - mean(u);  N = numel(u);  U = fft(u);
f = (0:N-1)'/(N*Ts);  f = min(f, 1/Ts - f);
v = sqrt(sum(abs(U(f > f_hf)).^2))/N;
end

function p = prctile_(x, q)
x = sort(x(~isnan(x)));
if isempty(x), p = 0; return; end
p = x(max(1, min(numel(x), round(q/100*numel(x)))));
end

function n = path_name(tr)
% name of the path: genera_traiettoria struct or traj_id of traj_select
if isstruct(tr), n = tr.nome; else, n = sprintf('traj_id = %d', tr); end
end
