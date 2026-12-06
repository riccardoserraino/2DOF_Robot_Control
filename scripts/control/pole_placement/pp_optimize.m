%% PP_OPTIMIZE - two pole placement searches: best frequency domain and best trajectory
%
% Every design is x = [wn, zeta, ifac, obs]: pair = roots of s^2 + 2 zeta wn s + wn^2,
% integral pole lambda = ifac*zeta*wn, observer = obs x fastest controller pole.
%   pair = 'complex' -> zeta < 1 (design A),   pair = 'real' -> zeta >= 1 (design B)
%
% STEPS
%   1. Start design: the values in section 1, or the PID poles of pid_tune.m (start = 'pid').
%   2. The start design is simulated once: its errors are the reference of the trajectory cost.
%   3. FREQUENCY search (no simulation, a few ms per design):
%        Jf = [wf1*wc_lim/wc + wf2*Ms/Ms_lim + wf3*PM_lim/PM + wf4*chatter/chat_lim] / sum(wf)
%      (*_lim = effective limits of req: e.g. 40 rad/s, 1.6, 47.25 deg, 0.275 V)
%      each term = 1 when the value sits exactly at its (effective) limit, < 1 = better.
%   4. TRAJECTORY search (one simulation per design that meets the requirements):
%        Jt = [wt1*tipRMS/tipRMS0 + wt2*tipmax/tipmax0 + wt3*conRMS/conRMS0 + wt4*conmax/conmax0]/sum(wt)
%      (0 index = start design): Jt = 0.9 means 10 % better than the start.
%   5. Optional reference run (x_ring): a design that rang on the robot, simulated on the same
%      path only to compare the voltage (its .mat is deleted).
%   6. Both best designs are simulated again and ONLY these two runs are kept (every other
%      .mat, start included, is deleted after its errors are read); table, plots, lines for
%      pole_place.m and validate_controllers.m.
%   In both searches a design that fails a requirement is not simulated: cost 10 + penalty,
%   always worse than any design that meets them. The requirements are those of pp_tune.m
%   with the tolerances of pp_tune_analyze.m.
%
% THE SEARCH: Nelder-Mead (fminsearch): a simplex of designs moved towards lower cost, no
%   gradient needed. It finds the best design NEAR the start (local), so the start matters.
%
% Uses utils/pp_core.m (controller and requirements), run_and_save.m (simulation),
% utils/pp_metrics.m (errors) and, for start = 'pid', utils/pp_setup.m (runs pid_tune.m).

clear; clc; close all
this        = fileparts(mfilename('fullpath'));          % .../pole_placement
scripts_dir = fullfile(this, '..', '..');                % .../scripts
run(fullfile(scripts_dir, 'parameters.m'));              % motor models and simulated plant
slx_dir     = fullfile(scripts_dir, '..', 'slx');
addpath(this, fullfile(this, 'utils'), scripts_dir, slx_dir, fullfile(scripts_dir, 'trajectory'));

%% 1. Settings
model_name = 'Model_pp_obs';             % simulation model in slx/
path_name  = 'prova_finale';               % path of genera_traiettoria.m

pair   = 'real';                         % 'real' (design B) or 'complex' (design A)
start  = 'pid';                       % 'manual' = x0 below, 'pid' = poles of pid_tune.m
search_obs = false;                      % true: the observer factor is searched too
x0     = [28, 1.15, 0.40, 3];            % start [wn, zeta, ifac, obs] (e.g. pp_tune winner)
% Starts that meet the requirements below (best of the pp_tune sweeps with wc <= 40), one per
% observer: copy one line into x0.        wc [rad/s]   PM [deg]  Ms    chatter [V]
%   x0 = [29, 1.30, 0.35, 3  ];         % 39.1-39.7    54.5     1.54  0.215
%   x0 = [28, 1.30, 0.35, 3.5];         % 39.3-39.9    56.3     1.51  0.235
%   x0 = [28, 1.20, 0.40, 4  ];         % 38.4-39.0    54.5     1.51  0.222
%   x0 = [28, 1.20, 0.35, 4.5];         % 38.4-39.0    57.0     1.48  0.243
%   x0 = [28, 1.15, 0.40, 5  ];         % 38.7-39.3    55.4     1.48  0.245

zeta_complex = [0.50, 0.95];             % zeta range of design A (0.95: Im = 31 % of wn)
zeta_real    = [1.00, 1.46];             % zeta range of design B
wn_range     = [20, 40];                 % [rad/s]
ifac_range   = [0.20, 1.00];             % [-]
obs_range    = [2, 6];                   % [-]  (used if search_obs = true)
step0        = [2, 0.05, 0.05, 0.5];     % first steps of the search in [wn, zeta, ifac, obs]

w_freq   = [2, 1, 1, 0];                 % weights of [bandwidth wc, Ms, PM, chatter]
w_traj   = [1, 0, 1, 0];                 % weights of [tip RMS, tip max, contour RMS, contour max]
max_freq = 300;                          % max designs tried by the frequency search (no sims)
max_runs = 30;                           % max SIMULATIONS of the trajectory search (~10 s each)
t_skip   = 1.5;                          % [s]  errors after the hold of the path (as analyze)
% reference run, only to compare the voltage with a design that RANG on the robot
% (lab: wn39 z0.9 lambda 11 obs6 -> observer 234 rad/s, data/lab/CNC_pp_obs_square_66_1.mat)
x_ring   = [39, 0.9, 11/(0.9*39), 6];    % [wn, zeta, ifac, obs]   ([] = no reference run)
f_hf     = 20;                           % [Hz] HF voltage = content above f_hf (reported only)

% controller settings and requirements: the same as pp_tune.m (lim) and pp_tune_analyze.m (tol)
cfg = struct('Ts', 0.002, 'obs_max', [250; 300], 'Td', 0.001 + 0.0035, 'beta', 1, ...
             'R', 3, 'q', 360/4096, 'w_noise', 100);
%      limit   tolerance  (> 0: may be missed by that fraction, < 0: stricter)
req = [ 6,     0;     % [V]     peak voltage on the test step (effective 5.4)
       50,     0;     % [deg]   phase margin                  (effective 47.25)
        1.6,    0;        % [-]     Ms
        0.275,   0;      % [V]     chatter                       (effective 0.275)
        0,      0;        % [rad/s] slowest pole (0 = off, as in pp_tune)
       40,      0;        % [rad/s] crossover wc                  (effective 40)
        6,      0];       % [dB]    gain margin
names  = {'peak voltage', 'phase margin', 'Ms', 'chatter', 'slowest pole', 'crossover wc', 'gain margin'};
is_min = [false; true; false; false; true; false; true];   % true = value must be ABOVE the limit

%% 2. Set-up: ranges, start design, model
switch pair
    case 'complex', zr = zeta_complex;
    case 'real',    zr = zeta_real;
    otherwise, error('pair must be ''real'' or ''complex''.');
end
lo = [wn_range(1), zr(1), ifac_range(1), obs_range(1)];
hi = [wn_range(2), zr(2), ifac_range(2), obs_range(2)];

if strcmp(start, 'pid')
    % PID closed-loop poles (pp_setup runs pid_tune.m in its own workspace) -> wn, zeta, ifac.
    % They are moved inside the ranges: the PID has a near-zero pole (its PI zero cancels it
    % on the reference, not on friction), so ifac usually starts at its lower bound.
    mot = pp_setup();
    [wn_p, z_p, i_p] = pp_pattern(mot(1).p_pid);
    fprintf('PID poles %s rad/s -> wn %.1f, zeta %.2f, ifac %.3f\n', ...
            mat2str(round(mot(1).p_pid.', 1)), wn_p, z_p, i_p);
    x0(1:3) = [wn_p, z_p, i_p];
end
x0 = min(max(x0, lo), hi);                       % start inside the ranges (and the pair type)
if ~search_obs, lo(4) = x0(4); hi(4) = x0(4); end

lim = req(:, 1);  tol = req(:, 2);
lim_eff = lim.*(1 + tol);                         % "<=" limits
lim_eff(is_min) = lim(is_min).*(1 - tol(is_min)); % ">=" limits

P = struct('x0', x0, 'step0', step0, 'lo', lo, 'hi', hi, 'nz', 3 + search_obs, ...
           'cfg', cfg, 'k', [k_3165_load, k_3166_load], 'tau', [tau_3165_load, tau_3166_load], ...
           'lim_eff', lim_eff, 'is_min', is_min, 'names', {names}, 'model', model_name, ...
           'w_freq', w_freq, 'w_traj', w_traj, 't_skip', t_skip, 'f_hf', f_hf, 'ref', nan(1, 7), ...
           'max_runs', max_runs);

load_system(fullfile(slx_dir, [model_name '.slx']));
evalc('traj = genera_traiettoria(path_name);');  t_end = traj.durata;
assignin('base', 'traj_ref', traj.dati);  assignin('base', 'traj', traj);
set_param(model_name, 'StopTime', num2str(t_end));          % this session only
data_sim = fullfile(scripts_dir, '..', 'data', 'sim');
rep_file = fullfile(data_sim, ['pp_optimize_' datestr(now, 'yyyymmdd_HHMMSS') '.txt']); %#ok<TNOW1,DATST>
diary(rep_file);
fprintf('PP_OPTIMIZE %s  pair %s, start %s %s, observer %s, path %s (%.1f s)\n', ...
        datestr(now), pair, start, mat2str(round(x0, 3)), ...
        ternary(search_obs, 'searched', 'fixed'), path_name, t_end); %#ok<TNOW1,DATST>
fprintf('weights: freq [wc Ms PM chat] = %s, traj [tipRMS tipmax conRMS conmax] = %s\n\n', ...
        mat2str(w_freq), mat2str(w_traj));

%% 3. Start design, simulated once (reference of the trajectory cost)
memo('reset');
e0 = evaluate(x0, P, 'start', false);            % signals kept in memory, .mat deleted
P.ref = e0.m;  e0.Jt = 1;                         % the start is the reference: Jt = 1
print_head('start');  print_row('S', e0);
if any(isnan(P.ref([3 5])))
    diary off;  error('The start design gave no errors (failed run?): choose another start.');
end

%% 4. Frequency search (no simulation)
memo('reset');  print_head('frequency search');
z0 = 20*ones(1, P.nz);                            % x = x0 + step0.*(z - 20): first step = step0
opts = optimset('Display', 'off', 'TolX', 0.05, 'TolFun', 1e-4, 'MaxFunEvals', max_freq);
fminsearch(@(z) cost(z, P, 'freq'), z0, opts);
LF = memo('get');

%% 5. Trajectory search (one simulation per design that meets the requirements)
memo('reset');  print_head('trajectory search');
opts = optimset('Display', 'off', 'TolX', 0.1, 'TolFun', 0.002, 'MaxFunEvals', 20*max_runs, ...
                'OutputFcn', @(z, ov, st) memo('sims') >= max_runs);
fminsearch(@(z) cost(z, P, 'traj'), z0, opts);
LT = memo('get');

%% 6. Results: both best designs simulated again and kept
okF = LF([LF.ok]);   okT = LT([LT.ok] & ~isnan([LT.Jt]));
if isempty(okF) || isempty(okT)
    diary off;  error('No design met the requirements: start from an accepted pp_tune design.');
end
[~, i] = min([okF.Jf]);  bF = evaluate(okF(i).x, P, 'final', true);    % best frequency domain
[~, i] = min([okT.Jt]);  bT = evaluate(okT(i).x, P, 'final', true);    % best trajectory
eC = [];
if ~isempty(x_ring), eC = evaluate(x_ring, P, 'compare', false); end   % ringing reference

fprintf('\n=================== RESULT ===================\n');
print_head('');
print_row('S', e0);  print_row('F', bF);  print_row('T', bT);
if ~isempty(eC), print_row('C', eC); end
fprintf(['S = start, F = best frequency domain (Jf), T = best tracking/contour (Jt), ' ...
         'C = design that rang on the robot (reference only)\n']);
fprintf('HF voltage above %g Hz [V]:  S %.3f   F %.3f   T %.3f', f_hf, e0.m(7), bF.m(7), bT.m(7));
if ~isempty(eC), fprintf('   C %.3f', eC.m(7)); end
fprintf('\n');
for b = [bF, bT]
    fprintf('\n%s   poles %s rad/s, observer %s rad/s\n', b.label, mat2str(round(b.p.', 1)), ...
            mat2str(round(b.p_obs.', 0)));
    fprintf('  pole_place.m: des.wn = %g; des.zeta = %g; des.ifac = %g; des.obs_factor = [%g; %g];\n', ...
            b.x(1:3), b.x(4), b.x(4));
    fprintf('  validate_controllers: ''%s.mat'', ''PP'', ''%s''\n', b.tag, b.label);
end
fprintf('\nReport saved in %s\n', rep_file);
diary off;

% one figure, same style as validate_controllers: top = errors of the best trajectory design,
% bottom = voltage of each motor, best trajectory design against the design that rang
if exist('Vmax', 'var'), V = Vmax; else, V = 6; end           % saturation (parameters.m)
D = {bT};  names = {['best trajectory: ' bT.label]};
if ~isempty(eC), D{2} = eC;  names{2} = ['rang on the robot: ' eC.label]; end
col = lines(numel(D));
figure('Name', 'pp_optimize', 'Color', 'w');
tl = tiledlayout(2, 2, 'TileSpacing', 'compact');
title(tl, sprintf('pp\\_optimize: best trajectory design %s', bT.label));
nexttile; hold on; grid on; box on
plot(bT.sig.t, bT.sig.con, 'Color', col(1, :), 'LineWidth', 1.0);
ylabel('contour error [mm]');  title('contour error');
nexttile; hold on; grid on; box on
plot(bT.sig.t, bT.sig.tip, 'Color', col(1, :), 'LineWidth', 1.0);
ylabel('tip tracking error [mm]');  title('tip tracking error');
for i = 1:2                                       % bottom left 3165, bottom right 3166
    nexttile; hold on; grid on; box on
    h = gobjects(numel(D), 1);
    for j = numel(D):-1:1                         % reference behind, best design in front
        h(j) = plot(D{j}.sig.t, D{j}.sig.(sprintf('u%d', i)), 'Color', col(j, :), 'LineWidth', 1.0);
    end
    yline([-V V], 'r--');
    xlabel('t [s]');  ylabel('u [V]');  title(sprintf('motor %d', 3164 + i));
    legend(h, names, 'Location', 'best');
end


%% ---------------- local functions ----------------
function J = cost(z, P, kind)
% Cost of search point z for kind = 'freq' or 'traj' (sections 3-4 of the header).
x = P.x0;  x(1:P.nz) = P.x0(1:P.nz) + P.step0(1:P.nz).*(z - 20);
x = round(x, 4);
e = memo('find', x);
if isempty(e)                                      % new design: evaluate and log it
    if strcmp(kind, 'traj'), how = 'if_ok'; else, how = 'never'; end
    e = evaluate(x, P, how, false);
    memo('add', e);  print_row(upper(kind(1)), e);
end
if ~e.inrange
    out = max([P.lo - x; x - P.hi; zeros(1, 4)], [], 1)./P.step0;
    J = 20 + sum(out.^2);                          % outside the ranges (or the pair type)
elseif ~e.ok
    J = 10 + 10*sum(max(e.v, 0).^2);               % fails a requirement
elseif strcmp(kind, 'freq')
    J = e.Jf;
else
    J = e.Jt;
end
end

function e = evaluate(x, P, how, keep)
% Design x: requirements (always) and, depending on how, a simulation with its errors:
% 'never' (frequency search), 'if_ok' (trajectory search: only if the requirements are met),
% 'start' / 'final' / 'compare' (always). keep = true: the run .mat is kept, otherwise deleted.
e = struct('x', x, 'label', sprintf('wn%.3g z%.3g i%.3g obs%.2g', x), 'inrange', ...
           all(x >= P.lo - 1e-9 & x <= P.hi + 1e-9), 'ok', false, 'v', nan(7, 1), ...
           'f', nan(1, 6), 'Jf', NaN, 'Jt', NaN, 'm', nan(1, 7), 'sig', [], 'tag', '', ...
           'p', nan(3, 1), 'p_obs', nan(2, 1), 'fail', '');
always = any(strcmp(how, {'start', 'final', 'compare'}));
if strcmp(how, 'compare'), e.inrange = true; end  % observer outside its range on purpose
if ~e.inrange && ~always, return, end

% controller (writes the Simulink variables too) and requirement values, both motors
des = struct('wn', x(1), 'zeta', x(2), 'lambda', x(3)*x(2)*x(1), 'obs_factor', [x(4); x(4)]);
[res, ctrl] = pp_core(P.k, P.tau, des, P.cfg);
for i = 1:2
    G = ss([0, 1; 0, -1/P.tau(i)], [0; -P.k(i)*180/pi/P.tau(i)], [1, 0], 0);
    G.InputDelay = P.cfg.Td;
    [gm, ~, ~, res(6, i)] = margin(-ctrl(i).Cy*G);   % crossover wc
    res(7, i) = 20*log10(gm);                         % gain margin [dB]
end
for j = 1:7                                           % relative violation, > 0 = not met
    if P.is_min(j), e.v(j) = 1 - min(res(j, :))/P.lim_eff(j);
    else,           e.v(j) = max(res(j, :))/P.lim_eff(j) - 1;
    end
end
e.v(P.lim_eff == 0 & P.is_min) = -1;                  % ">= 0" = switched off
e.v(isnan(e.v)) = 1;
e.ok = e.inrange && all(e.v <= 0);
e.fail = strjoin(P.names(e.v > 0), ', ');          % names of the requirements not met
e.p = ctrl(1).p;  e.p_obs = -ctrl(1).p_obs(:);
% frequency values, worst motor: [wc min, wc max, PM, Ms, chatter, GM]
e.f  = [min(res(6, :)), max(res(6, :)), min(res(2, :)), max(res(3, :)), max(res(4, :)), min(res(7, :))];
L    = P.lim_eff;
e.Jf = sum(P.w_freq.*[L(6)/e.f(1), e.f(4)/L(3), L(2)/e.f(3), e.f(5)/L(4)])/sum(P.w_freq);

% simulation and errors
if always || (strcmp(how, 'if_ok') && e.ok)
    progress(how, e.label, P.max_runs);              % "simulation k of N", time left
    t_sim = tic;  e.tag = run_and_save(P.model);  t_sim = toc(t_sim);
    file  = fullfile(fileparts(mfilename('fullpath')), '..', '..', '..', 'data', 'sim', [e.tag '.mat']);
    t_err = tic;  [e.m, e.sig] = pp_metrics(file, P.t_skip, P.f_hf);  t_err = toc(t_err);
    if ~keep, delete(file); end
    fprintf('   time: simulation + save %.1f s, errors %.1f s\n', t_sim, t_err);
    memo('sim');
    k = [3 4 5 6];                                    % tip RMS, tip max, contour RMS, contour max
    e.Jt = sum(P.w_traj.*e.m(k)./P.ref(k))/sum(P.w_traj);
end
end

function out = memo(cmd, arg)
% Log of the current search (persistent between calls): designs tried and simulations.
persistent L n_sim t0
if isempty(n_sim), n_sim = 0;  t0 = tic; end
out = [];
switch cmd
    case 'reset', L = [];  n_sim = 0;  t0 = tic;
    case 'time',  out = toc(t0);
    case 'add',   L = [L, arg];
    case 'sim',   n_sim = n_sim + 1;
    case 'sims',  out = n_sim;
    case 'get',   out = L;
    case 'find'
        for j = 1:numel(L)
            if isequal(L(j).x, arg), out = L(j); return, end
        end
end
end

function progress(how, label, max_runs)
% One line before each simulation: which one, elapsed time, estimated time left.
n = memo('sims');  t = memo('time');
switch how
    case 'start', fprintf('\n>> start simulation (reference): %s\n', label);
    case 'final', fprintf('\n>> final simulation (kept): %s\n', label);
    case 'compare', fprintf('\n>> comparison simulation (not kept): %s\n', label);
    otherwise
        if n > 0, left = sprintf(', about %.0f s left at most', t/n*(max_runs - n)); else, left = ''; end
        fprintf('\n>> simulation %d of max %d: %s   (%.0f s elapsed%s)\n', n + 1, max_runs, ...
                label, t, left);
end
end

function print_head(title)
if ~isempty(title), fprintf('\n--- %s ---\n', title); end
fprintf('%-3s %-26s %-16s | %13s %6s %5s %6s | %13s %13s | %6s %6s\n', '', 'design', 'requirements', ...
        'wc [rad/s]', 'PM', 'Ms', 'chat.', 'tip [mm]', 'contour [mm]', 'Jf', 'Jt');
fprintf('%-3s %-26s %-16s | %13s %6s %5s %6s | %13s %13s | %6s %6s\n', '', '', '', ...
        'min / max', '[deg]', '[-]', '[V]', 'RMS / max', 'RMS / max', '', '');
end

function print_row(tag, e)
if ~e.inrange, verdict = 'out of range';
elseif e.ok,   verdict = 'all met';
else,          verdict = ['fails: ' e.fail];
end
fprintf('%-3s %-26s %-16.16s | %6.1f/%6.1f %6.1f %5.2f %6.3f | %6.3f/%6.3f %6.3f/%6.3f | %6.3f %6.3f\n', ...
        tag, e.label, verdict, e.f(1), e.f(2), e.f(3), e.f(4), e.f(5), e.m(3), e.m(4), ...
        e.m(5), e.m(6), e.Jf, e.Jt);
end

function y = high_part(u, Ts, f_hf)
% Part of u above f_hf [Hz]: FFT, keep only the frequencies above f_hf, inverse FFT.
u = u(:) - mean(u);
N = numel(u);
f = (0:N-1)'/(N*Ts);
f = min(f, 1/Ts - f);                            % |frequency| of each FFT bin
y = real(ifft(fft(u).*(f > f_hf)));
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
