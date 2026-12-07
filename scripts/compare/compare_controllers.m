function R = compare_controllers(src, varargin)
%COMPARE_CONTROLLERS  Same plots and same error indices for every controller of a comparison.
%   compare_controllers                 last folder in data/lab/comparisons/ or data/sim/comparisons/
%   compare_controllers(folder)         a folder written by start.m (one .mat per controller)
%   compare_controllers({f1, f2, ...})  any runs saved by run_and_save / salvaprove
%   R = compare_controllers(...)        indices per lap and per figure
%
%   Options (name-value):
%     'save'     true   figures (png + fig), laps.csv, summary.csv, comparison.mat in
%                       <folder>/analysis/
%     'window'   1.0    [s] contour error: nearest point of the desired path searched within
%                       +-window seconds of the same instant
%     'f_hf'     20     [Hz] voltage noise = RMS of the applied voltage above this frequency
%     'u_sat'    6      [V] saturation of the voltage
%
%   SIGNALS (the same for every controller)
%     position of C   xc_real, yc_real (forward kinematics of the encoders), xc_des, yc_des
%     joints          reference r and measured angle y [deg, encoder sign], applied voltage
%                     PID / PP : r_xxxx, y_xxxx, usat_xxxx
%                     LQG      : rebuilt from thmis_xxxx, theta_xxxx_estim, err_xxxx and
%                                u_xxxx (already saturated in the LQG block)
%   INDICES (per lap of every figure)
%     tracking error   |p(t) - p_des(t)|              [mm]  (includes the delay along the path)
%     contour error    distance from the desired path [mm]  (shape error, delay not counted)
%     joint error      r - y, RMS of the two motors   [deg]
%     voltage          max |u|, time in saturation, RMS above f_hf (chatter)
%
%   FIGURES
%     one per figure of the trajectory (quadrato, rombo, cerchio, otto for prova_finale):
%       columns = controllers; rows = XY path (laps coloured by speed), tracking error,
%       contour error, voltages. Same axes limits in every column.
%     "Performance": indices per lap against the speed, one line per controller.
%     "Overview": errors over the whole run and summary bars per figure.

op = struct('save', true, 'window', 1.0, 'f_hf', 20, 'u_sat', 6);
for i = 1:2:numel(varargin), op.(varargin{i}) = varargin{i+1}; end
if nargin < 1, src = ''; end

%% ===== Runs =====
[files, folder] = find_runs(src);
nr = numel(files);
assert(nr > 0, 'No runs found.');
runs = cell(1, nr);
for k = 1:nr
    runs{k} = read_run(files{k}, op);
    fprintf('%-28s %s  (%.1f s)\n', runs{k}.label, runs{k}.file, runs{k}.t(end) - runs{k}.t(1));
end
runs = [runs{:}];
for k = 1:nr                              % identical labels get a number: 'PID + FF (2)'
    same = find(strcmp({runs.label}, runs(k).label));
    if numel(same) > 1 && same(1) == k
        for q = 1:numel(same), runs(same(q)).label = sprintf('%s (%d)', runs(same(q)).label, q); end
    end
end
fasi = runs(1).fasi;
groups = unique({fasi(~cellfun(@isempty, {fasi.gruppo})).gruppo}, 'stable');
assert(~isempty(groups), 'The trajectory has no laps (traj.fasi): nothing to compare per figure.');

%% ===== Indices per lap =====
L = struct('controller', {}, 'model', {}, 'group', {}, 'lap', {}, 'period_s', {}, ...
           'v_mean_mm_s', {}, 'trk_rms_mm', {}, 'trk_max_mm', {}, 'con_rms_mm', {}, ...
           'con_max_mm', {}, 'joint_rms_deg', {}, 'u_max_V', {}, 'sat_pc', {}, 'u_hf_rms_V', {});
for k = 1:nr
    r = runs(k);
    for i = 1:numel(fasi)
        if isempty(fasi(i).gruppo), continue; end
        idx = r.t >= fasi(i).t_ini & r.t < fasi(i).t_fin;
        if nnz(idx) < 10, continue; end
        L(end+1) = lap_indices(r, idx, fasi(i), op); %#ok<AGROW>
    end
end

%% ===== Summary per figure (all the laps of the figure) =====
Ssum = struct('controller', {}, 'group', {}, 'trk_rms_mm', {}, 'trk_max_mm', {}, ...
              'con_rms_mm', {}, 'con_max_mm', {}, 'joint_rms_deg', {}, 'u_max_V', {}, ...
              'sat_pc', {}, 'u_hf_rms_V', {});
for k = 1:nr
    r = runs(k);
    for g = 1:numel(groups)
        idx = in_group(r.t, fasi, groups{g});
        x = lap_indices(r, idx, struct('gruppo', groups{g}, 'giro', 0, 'periodo', NaN), op);
        Ssum(end+1) = struct('controller', r.label, 'group', groups{g}, ...
            'trk_rms_mm', x.trk_rms_mm, 'trk_max_mm', x.trk_max_mm, 'con_rms_mm', x.con_rms_mm, ...
            'con_max_mm', x.con_max_mm, 'joint_rms_deg', x.joint_rms_deg, 'u_max_V', x.u_max_V, ...
            'sat_pc', x.sat_pc, 'u_hf_rms_V', x.u_hf_rms_V); %#ok<AGROW>
    end
end
txt = evalc('print_summary(Ssum, groups, runs, op)');   % printed and saved with the tables
fprintf('%s', txt);

%% ===== Figures =====
cc = controller_colors(nr);
hf = {};
for g = 1:numel(groups)
    hf{end+1} = figure_group(runs, fasi, groups{g}, cc, op); %#ok<AGROW>
end
hf{end+1} = figure_performance(L, runs, groups, cc, op);
hf{end+1} = figure_overview(runs, fasi, groups, Ssum, cc);

R = struct('runs', {rmfield(runs, {'e_trk', 'e_con'})}, 'laps', {L}, 'summary', {Ssum}, ...
           'groups', {groups}, 'options', op, 'files', {files});

%% ===== Save =====
if op.save && ~isempty(folder)
    if iscell(src)      % list of runs: data/<sim|lab>/analysis/<date>_<labels>, as validate_controllers
        out = analysis_folder(files);
    else                % folder of start.m: <folder>/analysis
        out = fullfile(folder, 'analysis');
    end
    if ~isfolder(out), mkdir(out); end
    fid = fopen(fullfile(out, 'compare.txt'), 'w');
    fprintf(fid, '%s\n', files{:});
    fprintf(fid, '%s', txt);
    fclose(fid);
    for k = 1:numel(hf)
        if ~isgraphics(hf{k}), continue, end   % closed by the user
        nm = ['compare_' regexprep(get(hf{k}, 'Name'), '[^A-Za-z0-9]+', '_')];
        try
            print(hf{k}, fullfile(out, [nm '.png']), '-dpng', '-r130');
            if exist('savefig', 'file'), savefig(hf{k}, fullfile(out, [nm '.fig'])); end
        catch err
            warning('Figure %s not saved: %s', nm, err.message);
        end
    end
    write_csv(fullfile(out, 'laps.csv'), L);
    write_csv(fullfile(out, 'summary.csv'), Ssum);
    save(fullfile(out, 'comparison.mat'), 'R');
    fprintf('\nFigures and tables saved in %s\n', out);
end
if nargout == 0, clear R; end
end

%% ======================================================================================
%% Reading
%% ======================================================================================
function out = analysis_folder(files)
% data/sim/analysis/<yyyy-mm-dd>_<label1>_vs_<label2>: label = run_label of the run, else file name
labels = cell(1, numel(files));
for k = 1:numel(files)
    [~, labels{k}] = fileparts(files{k});
    v = whos('-file', files{k});
    if any(strcmp({v.name}, 'run_label'))
        S = load(files{k}, 'run_label');
        if ~isempty(S.run_label), labels{k} = S.run_label; end
    end
end
name = [datestr(now, 'yyyy-mm-dd') '_' strjoin(matlab.lang.makeValidName(labels), '_vs_')]; %#ok<TNOW1,DATST>
out  = fullfile(fileparts(files{1}), 'analysis', name(1:min(end, 100)));
end

function [files, folder] = find_runs(src)
files = {};  folder = '';
if iscell(src)
    files = src;
    folder = fileparts(files{1});
    return
end
if isempty(src)                                         % last comparison folder
    d = [];
    for sub = {'lab', 'sim'}
        base = fullfile(repo_root(), 'data', sub{1}, 'comparisons');
        dd = dir(base);
        dd = dd([dd.isdir] & ~startsWith({dd.name}, '.'));
        for k = 1:numel(dd), dd(k).folder = base; end
        d = [d; dd(:)]; %#ok<AGROW>
    end
    assert(~isempty(d), 'No folder in data/lab/comparisons or data/sim/comparisons: run start.m.');
    [~, o] = max([d.datenum]);
    src = fullfile(d(o).folder, d(o).name);
end
if isfolder(src)
    folder = src;
    d = dir(fullfile(src, '*.mat'));
    d = d(~strcmp({d.name}, 'comparison.mat'));
    [~, o] = sort({d.name});
    files = fullfile(src, {d(o).name});
elseif isfile(src)
    files = {src};
    folder = fileparts(src);
else
    error('%s: neither a folder nor a file.', src);
end
end

function r = read_run(file, op)
S = load(file);
tag = '';
if isfield(S, 'run_tag'), tag = S.run_tag; end
model = regexprep(tag, '_\d{8}_\d{6}.*$', '');
if isfield(S, 'run_info') && isfield(S.run_info, 'model'), model = S.run_info.model; end
if isempty(model), [~, model] = fileparts(file); end
Ts = 0.002;

% position of point C
[t, xr] = sig(S, tag, 'xc_real');
[~, yr] = sig(S, tag, 'yc_real');
if isempty(xr)                                          % simulation models
    [t, xr] = sig(S, tag, 'xc_sim');
    [~, yr] = sig(S, tag, 'yc_sim');
end
assert(~isempty(xr), '%s: xc_real / yc_real not found.', file);
n = min(numel(t), numel(yr));
t = t(1:n);  xr = xr(1:n);  yr = yr(1:n);

% trajectory (phases) and desired position
traj = [];
if isfield(S, 'traj'), traj = S.traj; end
[td, xd] = sig(S, tag, 'xc_des');
[~,  yd] = sig(S, tag, 'yc_des');
if isempty(xd)
    assert(~isempty(traj), '%s: xc_des / yc_des and traj not found.', file);
    td = traj.t;  xd = traj.x;  yd = traj.y;
end
xd = interp1(td(1:numel(xd)), xd, t, 'linear', 'extrap');
yd = interp1(td(1:numel(yd)), yd, t, 'linear', 'extrap');
if isempty(traj) || ~isfield(traj, 'fasi')
    warning('%s: no traj.fasi in the file, laps from genera_traiettoria(''prova_finale'').', file);
    traj = genera_traiettoria('prova_finale', 'verifica', false);
end

% joints: r, y [deg, encoder sign], u applied [V]
mot = {'3165', '3166'};
J = struct('r', {}, 'y', {}, 'u', {});
is_lqg = ~isempty(sig(S, tag, 'thmis_3165'));
for j = 1:2
    m = mot{j};
    if is_lqg
        [tj, thm] = sig(S, tag, ['thmis_' m]);           % measured, model sign [rad]
        [~, thh]  = sig(S, tag, ['theta_' m '_estim']);
        [~, err]  = sig(S, tag, ['err_' m]);             % [theta_hat - theta_ref, omega_hat - omega_ref]
        [~, u]    = sig(S, tag, ['u_' m]);               % after the saturation of the LQG block
        k = min([numel(tj), size(thm,1), size(thh,1), size(err,1)]);
        y  = -thm(1:k,1)*180/pi;
        rr = -(thh(1:k,1) - err(1:k,1))*180/pi;
        tj = tj(1:k);
    else
        [tj, rr] = sig(S, tag, ['r_' m]);
        [~, y]   = sig(S, tag, ['y_' m]);
        [~, u]   = sig(S, tag, ['usat_' m]);
        if isempty(u)
            [~, u] = sig(S, tag, ['u_' m]);
            u = min(max(u, -op.u_sat), op.u_sat);
        end
    end
    J(j).r = resample_to(tj, rr, t);
    J(j).y = resample_to(tj, y, t);
    J(j).u = resample_to(tj, u, t);
end

% align with traj.fasi: the recording can start before or after the trajectory
k1 = find(hypot(xd - xd(1), yd - yd(1)) > 1e-5, 1);
k2 = find(hypot(traj.x - traj.x(1), traj.y - traj.y(1)) > 1e-5, 1);
if ~isempty(k1) && ~isempty(k2), t = t - (t(k1) - traj.t(k2)); end

r = struct();
r.file  = file;
r.model = model;
r.label = controller_label(model, S);
r.tag   = tag;
r.t = t;  r.xr = xr;  r.yr = yr;  r.xd = xd;  r.yd = yd;
r.J = J;
r.fasi = traj.fasi;
r.Ts = Ts;
r.e_trk = 1e3*hypot(xr - xd, yr - yd);                                  % [mm]
r.e_con = 1e3*contour_error(xr, yr, xd, yd, round(op.window/Ts));      % [mm]
end

function [t, v] = sig(S, tag, name)
% To Workspace signal saved as <name>_<tag> (run_and_save) or <name>; any save format
t = [];  v = [];
f = '';
if ~isempty(tag) && isfield(S, [name '_' tag]), f = [name '_' tag];
elseif isfield(S, name), f = name;
end
if isempty(f), return; end
x = S.(f);
if isa(x, 'timeseries')
    t = x.Time(:);  v = x.Data;
elseif isstruct(x) && isfield(x, 'signals')
    v = x.signals.values;
    if isfield(x, 'time') && ~isempty(x.time), t = x.time(:); end
else
    v = x;
end
v = double(squeeze(v));
if isvector(v)
    v = v(:);
elseif ~isempty(t) && size(v,2) == numel(t) && size(v,1) ~= numel(t)
    v = v.';
end
if isempty(t), t = (0:size(v,1)-1).'*0.002; end
end

function y = resample_to(tj, v, t)
if isempty(v), y = nan(size(t)); return; end
k = min(numel(tj), size(v,1));
[tj, iu] = unique(tj(1:k));
y = interp1(tj, v(iu,1), t, 'linear', NaN);
end

function s = controller_label(model, S)
% name of the controller + test switches of the run (ff_on, fc_on, disturbance, run_label)
switch model
    case {'CNC_pid_ff', 'Model_pid_ff'},  s = 'PID';
    case {'CNC_pp_obs', 'Model_pp_obs'},  s = 'Pole placement + observer';
    case {'CNC_LQG', 'Model_LQG'},        s = 'LQG (Kalman + LQR)';
    otherwise,                            s = strrep(model, '_', ' ');
end
if ~isfield(S, 'ff_on') || S.ff_on, s = [s ' + FF']; end         % older runs: FF always on
if isfield(S, 'fc_on') && S.fc_on,  s = [s ' + Coulomb'];  end
if isfield(S, 'd_amp_3165') && (S.d_amp_3165 ~= 0 || S.d_amp_3166 ~= 0), s = [s ' + dist.']; end
if strncmp(model, 'Model_', 6), s = [s ' (sim)']; end
if isfield(S, 'run_label') && ~isempty(S.run_label), s = [s ' - ' S.run_label]; end
end

%% ======================================================================================
%% Indices
%% ======================================================================================
function x = lap_indices(r, idx, fase, op)
ej = [r.J(1).r(idx) - r.J(1).y(idx), r.J(2).r(idx) - r.J(2).y(idx)];
u  = [r.J(1).u(idx), r.J(2).u(idx)];
v_des = 1e3*[0; hypot(diff(r.xd), diff(r.yd))]/r.Ts;
x = struct();
x.controller    = r.label;
x.model         = r.model;
x.group         = fase.gruppo;
x.lap           = fase.giro;
x.period_s      = fase.periodo;
x.v_mean_mm_s   = mean(v_des(idx));
x.trk_rms_mm    = rms_(r.e_trk(idx));
x.trk_max_mm    = max(r.e_trk(idx));
x.con_rms_mm    = rms_(r.e_con(idx));
x.con_max_mm    = max(r.e_con(idx));
x.joint_rms_deg = rms_(ej(:));
x.u_max_V       = max(abs(u(:)));
x.sat_pc        = 100*mean(any(abs(u) >= op.u_sat - 0.02, 2));
x.u_hf_rms_V    = mean([rms_high(r.J(1).u, idx, r.Ts, op.f_hf), rms_high(r.J(2).u, idx, r.Ts, op.f_hf)]);
end

function k = in_group(t, fasi, g)
k = false(size(t));
for i = 1:numel(fasi)
    if strcmp(fasi(i).gruppo, g)
        k = k | (t >= fasi(i).t_ini & t < fasi(i).t_fin);
    end
end
end

function e = contour_error(xr, yr, xd, yd, W)
% Distance of every real point from the desired path (polyline through the samples),
% nearest point searched within +-W samples of the same instant, then projected on the
% two segments around it.
n = numel(xr);
best = inf(n,1);  ib = (1:n).';
for s = -W:W
    j = min(max((1:n).' + s, 1), n);
    d = (xr - xd(j)).^2 + (yr - yd(j)).^2;
    m = d < best;
    best(m) = d(m);  ib(m) = j(m);
end
e = sqrt(best);
for s = [-1 0]
    a = ib + s;  b = a + 1;
    ok = a >= 1 & b <= n;
    A = [xd(a(ok)), yd(a(ok))];  B = [xd(b(ok)), yd(b(ok))];
    AB = B - A;  AQ = [xr(ok), yr(ok)] - A;
    L2 = sum(AB.^2, 2);
    u = min(max(sum(AQ.*AB, 2)./max(L2, eps), 0), 1);
    P = A + u.*AB;
    dd = hypot(xr(ok) - P(:,1), yr(ok) - P(:,2));
    e(ok) = min(e(ok), dd);
end
end

function r = rms_(x)
x = x(~isnan(x));
if isempty(x), r = NaN; else, r = sqrt(mean(x.^2)); end
end

function r = rms_high(x, k, Ts, fc)
% RMS of the part of x above fc [Hz], on every contiguous stretch where k is true
x = x(:);  k = k(:) & ~isnan(x);
d = diff([0; k; 0]);  ini = find(d == 1);  fin = find(d == -1) - 1;
s2 = 0;  nt = 0;
for i = 1:numel(ini)
    y = x(ini(i):fin(i));
    N = numel(y);
    if N < 32, continue; end
    n_ = (0:N-1).';
    y = y - polyval(polyfit(n_, y, 1), n_);
    Y = fft(y);
    f = (0:N-1).'/(N*Ts);  f = min(f, 1/Ts - f);
    Y(f < fc) = 0;
    s2 = s2 + sum(real(ifft(Y)).^2);  nt = nt + N;
end
if nt == 0, r = NaN; else, r = sqrt(s2/nt); end
end

%% ======================================================================================
%% Figures
%% ======================================================================================
function cc = controller_colors(n)
base = [0.00 0.45 0.74;     % blue
        0.85 0.33 0.10;     % orange
        0.47 0.67 0.19;     % green
        0.49 0.18 0.56;     % purple
        0.30 0.75 0.93];
cc = base(1 + mod(0:n-1, size(base,1)), :);
end

function c = lap_colors(n)
% from slow (light blue) to fast (dark red)
key = [0.40 0.70 1.00; 0.10 0.60 0.40; 0.95 0.70 0.10; 0.90 0.35 0.10; 0.60 0.00 0.10];
c = interp1(linspace(0, 1, size(key,1)), key, linspace(0, 1, max(n, 2)));
c = c(1:n, :);
end

function h = figure_group(runs, fasi, g, cc, op)
nr = numel(runs);
fg = fasi(strcmp({fasi.gruppo}, g));
[~, o] = sort([fg.t_ini]);  fg = fg(o);
t0 = fg(1).t_ini;  t1 = fg(end).t_fin;
lc = lap_colors(numel(fg));
h = figure('Name', sprintf('%s - comparison', capital(g)), 'Color', 'w', ...
           'Position', [40 40 380*nr + 120 980]);

% common limits
k0 = runs(1).t >= t0 & runs(1).t < t1;
xl = 1e3*[min(runs(1).xd(k0)), max(runs(1).xd(k0))];
yl = 1e3*[min(runs(1).yd(k0)), max(runs(1).yd(k0))];
pad = 0.12*max(diff(xl), diff(yl)) + 2;
xl = xl + [-pad pad];  yl = yl + [-pad pad];
e_max = [0 0];
for k = 1:nr
    kk = in_group(runs(k).t, fasi, g);
    e_max = max(e_max, [prctile_(runs(k).e_trk(kk), 99.9), prctile_(runs(k).e_con(kk), 99.9)]);
end
e_max = max(1.1*e_max, 0.5);                 % [mm] at least 0.5 mm

for k = 1:nr
    r = runs(k);
    % --- XY ---
    subplot(4, nr, k);  hold on;
    kd = r.t >= t0 & r.t < t1;
    plot(1e3*r.xd(kd), 1e3*r.yd(kd), 'k--', 'LineWidth', 1.0, 'DisplayName', 'desired');
    for i = 1:numel(fg)
        kl = r.t >= fg(i).t_ini & r.t < fg(i).t_fin;
        plot(1e3*r.xr(kl), 1e3*r.yr(kl), '-', 'Color', lc(i,:), 'LineWidth', 1.1, ...
             'DisplayName', sprintf('lap %d: %g s', fg(i).giro, fg(i).periodo));
    end
    axis equal;  xlim(xl);  ylim(yl);  grid on;  box on;
    xlabel('x [mm]');  ylabel('y [mm]');
    title({r.label, sprintf('%s: path of C', capital(g))}, 'Color', cc(k,:));
    if k == 1, set(legend('Location', 'best'), 'FontSize', 7); end

    % --- tracking error ---
    tt = r.t(kd) - t0;
    subplot(4, nr, nr + k);  hold on;
    plot(tt, r.e_trk(kd), 'Color', cc(k,:));
    lap_lines(fg, t0, [0 e_max(1)]);
    grid on;  box on;  xlim([0 t1 - t0]);  ylim([0 e_max(1)]);
    xlabel('t from the start of the figure [s]');  ylabel('tracking error [mm]');
    title(sprintf('tracking |p - p_{des}|: RMS %.2f mm', rms_(r.e_trk(kd))));

    % --- contour error ---
    subplot(4, nr, 2*nr + k);  hold on;
    plot(tt, r.e_con(kd), 'Color', cc(k,:));
    lap_lines(fg, t0, [0 e_max(2)]);
    grid on;  box on;  xlim([0 t1 - t0]);  ylim([0 e_max(2)]);
    xlabel('t from the start of the figure [s]');  ylabel('contour error [mm]');
    title(sprintf('contour (distance from the path): RMS %.2f mm', rms_(r.e_con(kd))));

    % --- voltages ---
    subplot(4, nr, 3*nr + k);  hold on;
    plot(tt, r.J(1).u(kd), 'Color', [0.10 0.30 0.80], 'DisplayName', 'u 3165');
    plot(tt, r.J(2).u(kd), 'Color', [0.85 0.20 0.20], 'DisplayName', 'u 3166');
    plot([0 t1 - t0], op.u_sat*[1 1], 'k:', 'HandleVisibility', 'off');
    plot([0 t1 - t0], -op.u_sat*[1 1], 'k:', 'HandleVisibility', 'off');
    lap_lines(fg, t0, 1.1*op.u_sat*[-1 1]);
    grid on;  box on;  xlim([0 t1 - t0]);  ylim(1.1*op.u_sat*[-1 1]);
    xlabel('t from the start of the figure [s]');  ylabel('applied voltage [V]');
    kk = in_group(r.t, fasi, g);
    title(sprintf('voltages: max %.2f V, above %g Hz %.3f V RMS', ...
          max(abs([r.J(1).u(kk); r.J(2).u(kk)])), op.f_hf, ...
          mean([rms_high(r.J(1).u, kk, r.Ts, op.f_hf), rms_high(r.J(2).u, kk, r.Ts, op.f_hf)])));
    if k == 1, set(legend('Location', 'southwest'), 'FontSize', 7); end
end
end

function lap_lines(fg, t0, yl)
for i = 1:numel(fg)
    x = fg(i).t_ini - t0;
    plot([x x], yl, ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
    text(x + 0.1, yl(2), sprintf('%g s', fg(i).periodo), 'VerticalAlignment', 'top', ...
         'FontSize', 8, 'Color', [0.4 0.4 0.4]);
end
end

function h = figure_performance(L, runs, groups, cc, op)
nr = numel(runs);  ng = numel(groups);
q = {'trk_rms_mm',    'tracking error RMS [mm]';
     'con_rms_mm',    'contour error RMS [mm]';
     'con_max_mm',    'contour error max [mm]';
     'joint_rms_deg', 'joint error RMS [deg]';
     'u_hf_rms_V',    sprintf('voltage above %g Hz, RMS [V]', op.f_hf)};
h = figure('Name', 'Performance per lap', 'Color', 'w', 'Position', [60 40 360*ng + 160 1000]);
for gi = 1:ng
    for qi = 1:size(q, 1)
        subplot(size(q,1), ng, (qi-1)*ng + gi);  hold on;
        for k = 1:nr
            sel = strcmp({L.group}, groups{gi}) & strcmp({L.controller}, runs(k).label);
            if ~any(sel), continue; end
            v  = [L(sel).v_mean_mm_s];
            yv = [L(sel).(q{qi,1})];
            [v, o] = sort(v);
            plot(v, yv(o), '-o', 'Color', cc(k,:), 'MarkerFaceColor', cc(k,:), ...
                 'LineWidth', 1.3, 'DisplayName', runs(k).label);
        end
        grid on;  box on;
        if qi == 1
            sel = strcmp({L.group}, groups{gi}) & strcmp({L.controller}, runs(1).label);
            per = [L(sel).period_s];
            title(sprintf('%s (laps of %s s)', capital(groups{gi}), num2str(sort(per, 'descend'))));
        end
        if gi == 1, ylabel(q{qi,2}); end
        if qi == size(q,1), xlabel('mean speed of C on the lap [mm/s]'); end
        yl = ylim;  ylim([0 max(yl(2), 0.05)]);
        if gi == ng && qi == 1, legend('Location', 'northwest'); end
    end
end
end

function h = figure_overview(runs, fasi, groups, Ssum, cc)
nr = numel(runs);  ng = numel(groups);
h = figure('Name', 'Overview of the run', 'Color', 'w', 'Position', [80 60 1400 900]);
gc = lap_colors(max(ng, 2));
for p = 1:2
    subplot(3, 1, p);  hold on;
    ymax = 0;
    for k = 1:nr
        if p == 1, e = runs(k).e_trk; else, e = runs(k).e_con; end
        plot(runs(k).t, e, 'Color', cc(k,:), 'DisplayName', runs(k).label);
        ymax = max(ymax, prctile_(e, 99.9));
    end
    ymax = max(1.1*ymax, 0.5);
    for g = 1:ng                               % name of each figure above its laps
        fg = fasi(strcmp({fasi.gruppo}, groups{g}));
        a = min([fg.t_ini]);  b = max([fg.t_fin]);
        plot([a b], 0.97*ymax*[1 1], '-', 'Color', gc(g,:), 'LineWidth', 4, 'HandleVisibility', 'off');
        text((a + b)/2, 0.93*ymax, capital(groups{g}), 'HorizontalAlignment', 'center', ...
             'VerticalAlignment', 'top', 'FontWeight', 'bold');
    end
    grid on;  box on;  ylim([0 ymax]);  xlim([runs(1).t(1) runs(1).t(end)]);
    xlabel('t [s]');
    if p == 1
        ylabel('tracking error [mm]');  title('Tracking error |p - p_{des}| over the whole run');
        legend('Location', 'northwest');
    else
        ylabel('contour error [mm]');  title('Contour error (distance from the desired path)');
    end
end
% bars: contour RMS and tracking RMS per figure
subplot(3, 2, 5);
bar_summary(Ssum, runs, groups, 'con_rms_mm', cc);  ylabel('contour error RMS [mm]');
title('Contour error RMS per figure (all laps)');
subplot(3, 2, 6);
bar_summary(Ssum, runs, groups, 'trk_rms_mm', cc);  ylabel('tracking error RMS [mm]');
title('Tracking error RMS per figure (all laps)');
end

function bar_summary(Ssum, runs, groups, field, cc)
nr = numel(runs);  ng = numel(groups);
M = nan(ng, nr);
for g = 1:ng
    for k = 1:nr
        s = Ssum(strcmp({Ssum.group}, groups{g}) & strcmp({Ssum.controller}, runs(k).label));
        if ~isempty(s), M(g, k) = s(1).(field); end
    end
end
hb = bar(M, 'grouped');
for k = 1:min(nr, numel(hb))
    set(hb(k), 'FaceColor', cc(k,:), 'DisplayName', runs(k).label);
end
set(gca, 'XTick', 1:ng, 'XTickLabel', cellfun(@capital, groups, 'UniformOutput', false));
grid on;  box on;
end

function p = prctile_(x, q)
x = sort(x(~isnan(x)));
if isempty(x), p = 0; return; end
p = x(max(1, min(numel(x), round(q/100*numel(x)))));
end

function s = capital(s)
if ~isempty(s), s(1) = upper(s(1)); end
end

%% ======================================================================================
%% Output
%% ======================================================================================
function print_summary(Ssum, groups, runs, op)
fprintf('\n%-28s %-9s %9s %9s %9s %9s %9s %7s %7s %9s\n', 'controller', 'figure', ...
        'trk RMS', 'trk max', 'con RMS', 'con max', 'joint', 'u max', 'sat', 'u >f_hf');
fprintf('%-28s %-9s %9s %9s %9s %9s %9s %7s %7s %9s\n', '', '', '[mm]', '[mm]', '[mm]', ...
        '[mm]', '[deg]', '[V]', '[%]', '[V]');
for g = 1:numel(groups)
    for k = 1:numel(runs)
        s = Ssum(strcmp({Ssum.group}, groups{g}) & strcmp({Ssum.controller}, runs(k).label));
        if isempty(s), continue; end
        fprintf('%-28s %-9s %9.2f %9.2f %9.2f %9.2f %9.3f %7.2f %7.1f %9.3f\n', s.controller, ...
                s.group, s.trk_rms_mm, s.trk_max_mm, s.con_rms_mm, s.con_max_mm, ...
                s.joint_rms_deg, s.u_max_V, s.sat_pc, s.u_hf_rms_V);
    end
    fprintf('\n');
end
fprintf('trk = tracking |p - p_des|, con = contour (distance from the path), joint = RMS of r - y,\n');
fprintf('sat = time with |u| >= %g V, u >f_hf = RMS of the voltage above %g Hz (chatter)\n', ...
        op.u_sat, op.f_hf);
end

function write_csv(file, S)
fid = fopen(file, 'w');
if fid < 0, warning('Cannot write %s', file); return; end
f = fieldnames(S);
fprintf(fid, '%s\n', strjoin(f.', ','));
for i = 1:numel(S)
    c = cell(1, numel(f));
    for j = 1:numel(f)
        v = S(i).(f{j});
        if ischar(v), c{j} = ['"' v '"']; else, c{j} = sprintf('%.6g', v); end
    end
    fprintf(fid, '%s\n', strjoin(c, ','));
end
fclose(fid);
end

function root = repo_root()
root = fileparts(mfilename('fullpath'));
while ~(isfolder(fullfile(root, 'data')) && isfolder(fullfile(root, 'scripts')))
    parent = fileparts(root);
    if strcmp(parent, root), error('Repository root not found above %s', mfilename('fullpath')); end
    root = parent;
end
end
