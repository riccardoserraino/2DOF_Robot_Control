%% PP_TUNE - compare several pole placement designs in simulation
%
% WHAT IT DOES
%   1. Builds the designs from the lists in section 1 (wn, zeta, integral factor, observer):
%        combine = 'grid'  : every combination of the lists (one parameter swept, the others
%                            single values, or a full grid)
%        combine = 'pairs' : element k of every list = design k (lists of one value are used
%                            for every design). Used in step 3: each zeta with its own wn.
%                            With wn_list = [] the wn of each design is solved so that the
%                            crossover of the worst motor is wc_target (same bandwidth).
%      Integral pole: lambda = ifac * zeta*wn, i.e. a multiple of the real part of the pair
%      (ifac = 1: same real part as the pair; ifac < 1: slower integral, more PM, lower Ms).
%   2. For each one: gains and requirement check with pp_core.m (the same code as
%      pole_place.m), then a simulation of the model saved by run_and_save.
%   3. Measures the trajectory errors of every run (utils/pp_metrics.m, utils/pp_laps.m):
%        tracking  |p - p_des| at the same instant (includes the lag along the path)  [mm]
%        contour   distance of the tip from the desired PATH (shape error only)      [mm]
%      RMS and max over the whole run AND per speed level (slow -> fast laps), plus the joint
%      error and the voltage above f_hf (measured chatter).
%   4. Writes a report in data/sim/pp_tune_<date>_<time>.txt (read by pp_tune_analyze.m):
%      requirements used, the values of every design on both motors (* = not met), its
%      errors, a summary table and the "runs" block for validate_controllers.m.
% WHAT TO EXPECT
%   faster observer : smaller error, more phase margin, more chatter (encoder noise on u)
% OBSERVER: obs_list (x fastest controller pole, used in phase 1 to find the ringing limit) OR
%   obs_pole_list (observer poles in rad/s, used in steps 2-4): with obs_pole_list the observer
%   pole stays where the ringing limit was found while wn, zeta, ifac change, so the only thing
%   that changes between the designs is the controller.
%   higher wn       : smaller error, higher Ms and more chatter (the 4.5 ms delay limits it)
%   zeta >= 1       : two real poles, no ringing from the pair
%   higher ifac     : friction and model errors removed sooner, but less PM / higher Ms
%                     (the integrator adds phase lag near the crossover)
% HOW TO USE
%   1. Choose the path below (genera_traiettoria.m): the model reads traj_ref through its
%      From Workspace block, as in the bench runs.
%   2. Set the lists of section 1 and run (about 15 s per simulation).
%   3. Run pp_tune_analyze.m: it reads the report (errors included), lets you pick the runs
%      and plots errors and margins against the parameter you changed. The .mat files are
%      needed only for its time plots.

clear; clc; close all
this        = fileparts(mfilename('fullpath'));          % .../pole_placement
scripts_dir = fullfile(this, '..', '..');                % .../scripts
run(fullfile(scripts_dir, 'parameters.m'));              % motor models, limits, simulated plant
slx_dir     = fullfile(scripts_dir, '..', 'slx');
addpath(this, fullfile(this, 'utils'), scripts_dir, slx_dir, fullfile(scripts_dir, 'trajectory'));   % utils: pp_core

%% 1. Settings (the only lines to change)
model_name = 'Model_pp_obs';               % simulation model in slx/ (with the feedforward
                                           % lead block, tools/make_fflead_models.m)
path_name  = 'prova_finale';                 % path of genera_traiettoria.m (traj_ref read by the model)
path_time  = true;                         % true : Stop Time = length of the path
                                           % false: keep the Stop Time saved in the model
t_skip     = 0;                          % [s]  errors measured after this time (home -> path)
f_hf       = 20;                           % [Hz] measured chatter = RMS of u above this frequency

% designs to compare: every combination of wn, zeta, ifac and the ROWS of obs_list.
% Pre-check of the requirements (4.5 ms delay included): wn >= 30 rarely meets Ms and PM,
% zeta 1-1.2 gives the most margin, low ifac costs the "slowest pole" limit, high ifac costs PM.
combine   = 'grid';
wc_target = 40;
wn_list   = [30.6];
zeta_list = [1.5];
ifac_list = [0.15];
obs_list  = [];
obs_pole_list = [200 200];
ff_lead_model_list = [0];          % no longer used by the model (lead = T_ff, parameters.m)
ff_scale_list      = [0];          % no longer used by the model (friction_comp, fc_on)

% settings and requirements: the same as pole_place.m
cfg.Ts      = 0.002;                       % [s]     sample time
cfg.obs_max = [1; 1]/cfg.Ts;               % [rad/s] cap of the two observer poles (500 rad/s:
                                           %         lets the observer study reach obs 6)
cfg.Td      = 0.5*cfg.Ts + 0.0035;         % [s]     loop delay (ZOH + input delay)
cfg.beta    = 1;                           % [-]     angle reference weight
cfg.R       = 3;                           % [deg]   test step for the peak voltage
cfg.q       = 360/4096;                    % [deg]   one encoder count
cfg.w_noise = 100;                         % [rad/s] chatter frequency range starts here
lim = [6;   % [V]     peak voltage on the test step: 80 % of Vmax = 6 V
       60;    % [deg]   phase margin, with the delay (target of the PID: PM 60 at wc 40)
       1.6;   % [-]     Ms: GM >= Ms/(Ms-1) = 2.7 and PM >= 2 asin(1/(2 Ms)) = 36 deg
       0.25;   % [V]     chatter: voltage jump from one encoder count (~2 % of Vmax)
       0;    % [rad/s] slowest pole: integral errors gone in ~4/10 = 0.4 s
       40;    % [rad/s] crossover wc: below it the model is reliable and noise is low
       6];    % [dB]    gain margin, with the delay (Ms <= 1.6 already gives GM >= 8.5 dB)
% keep these limits equal to utils/pp_setup.m (used by design A, design B, explore/tune)

%% 2. Designs, model, stop time
lab    = {'peak voltage [V]', 'phase margin [deg]', 'Ms [-]', 'chatter [V]', 'slowest pole [rad/s]', ...
          'crossover wc [rad/s]', 'gain margin [dB]'};
is_min = [false; true; false; false; true; false; true];   % true = the value must be ABOVE the limit
k_nom   = [k_3165_load,   k_3166_load];              % controller model (identified model)
tau_nom = [tau_3165_load, tau_3166_load];

fixed_obs = ~isempty(obs_pole_list);                 % true: observer poles in rad/s
if fixed_obs, olist = obs_pole_list; else, olist = obs_list; end
if size(olist, 2) == 1, olist = [olist, olist]; end
if isempty(ff_lead_model_list), ff_lead_model_list = 0; end
if isempty(ff_scale_list), ff_scale_list = 0; end            % friction FF replaced by friction_comp (fc_on)
if strcmp(combine, 'grid')                          % every combination
    assert(~isempty(wn_list), 'pp_tune: wn_list = [] is allowed only with combine = ''pairs''.');
    [W, Z, F, O, LD, SC] = ndgrid(wn_list, zeta_list, ifac_list, 1:size(olist, 1), ...
                                  ff_lead_model_list, ff_scale_list);
    opts = [W(:), Z(:), F(:), olist(O(:), :), LD(:), SC(:)];
else                                                % pairs: design k = element k of each list
    n = max([numel(wn_list), numel(zeta_list), numel(ifac_list), size(olist, 1), ...
             numel(ff_lead_model_list), numel(ff_scale_list)]);
    if isempty(wn_list), wn_list = NaN; end         % NaN = solved below for wc_target
    opts = [same_len(wn_list(:), n), same_len(zeta_list(:), n), same_len(ifac_list(:), n), ...
            same_len(olist, n), same_len(ff_lead_model_list(:), n), same_len(ff_scale_list(:), n)];
end            % one row per design: wn, zeta, ifac, obs 1, obs 2, model FF lead, friction FF scale
ff_varies = numel(unique(opts(:, 6))) > 1 || numel(unique(opts(:, 7))) > 1 || any(opts(:, 6) ~= 0);
nO = size(opts, 1);
data_sim = fullfile(scripts_dir, '..', 'data', 'sim');     % run files and report
if ~isfolder(data_sim), mkdir(data_sim); end
load_system(fullfile(slx_dir, [model_name '.slx']));
evalc('ptraj = genera_traiettoria(path_name);');   % the path (struct), as traj in setup.m
assignin('base', 'traj_ref', ptraj.dati);  assignin('base', 'traj', ptraj);
if path_time
    t_end = ptraj.durata;                          % length of the chosen path
    set_param(model_name, 'StopTime', num2str(t_end));   % for this session only (not saved)
else
    t_end = str2double(get_param(model_name, 'StopTime'));
    if isnan(t_end)                                  % Stop Time written as an expression
        t_end = evalin('base', get_param(model_name, 'StopTime'));
    end
end

%% 3. Report header
rep = {};
rep{end+1} = sprintf('PP_TUNE   %s', datestr(now)); %#ok<TNOW1,DATST>
rep{end+1} = sprintf('model %s, path %s, stop time %.2f s, %d designs = %d simulations (%s)', ...
                     model_name, path_name, t_end, nO, nO, combine);
rep{end+1} = '';
rep{end+1} = 'REQUIREMENTS';
for j = 1:numel(lim)
    if is_min(j), sgn = '>='; else, sgn = '<='; end
    rep{end+1} = sprintf('  %-22s %s %g', lab{j}, sgn, lim(j)); %#ok<SAGROW>
end
rep{end+1} = sprintf('SETTINGS  Ts = %g ms, Td = %g ms, observer cap = %s rad/s, test step %g deg', ...
                     1e3*cfg.Ts, 1e3*cfg.Td, mat2str(cfg.obs_max.'), cfg.R);
rep{end+1} = '  * = requirement not met';
rep{end+1} = '';
fprintf('%s\n', rep{:});

%% 4. Design, check and simulate every option
runs = cell(0, 3);   summary = cell(nO, 1);   lev_sum = cell(nO, 1);
for o = 1:nO
    des.wn = opts(o, 1);  des.zeta = opts(o, 2);  ifac = opts(o, 3);
    of = opts(o, 4:5);
    if fixed_obs                                     % observer poles given in rad/s
        des.obs_pole = of.';  des.obs_factor = [NaN; NaN];
        if of(1) == of(2), p_txt = sprintf('%g', of(1)); else, p_txt = sprintf('%g-%g', of); end
        label = sprintf('wn%g z%g i%g p%s', des.wn, des.zeta, ifac, p_txt);
    else                                             % observer = factor x fastest pole
        des.obs_pole = [];  des.obs_factor = of.';
        if of(1) == of(2), obs_txt = sprintf('%g', of(1)); else, obs_txt = sprintf('%g-%g', of); end
        label = sprintf('wn%g z%g i%g obs%s', des.wn, des.zeta, ifac, obs_txt);
    end
    % feedforward of this design: read by the model from the base workspace
    assignin('base', 'ff_lead_model', opts(o, 6));
    assignin('base', 'ff_scale',      opts(o, 7));
    if ff_varies, label = sprintf('%s L%g s%g', label, 1e3*opts(o, 6), opts(o, 7)); end
    if isnan(des.wn)                                 % pairs with wn_list = []: same bandwidth
        des.wn = solve_wn(des, ifac, wc_target, k_nom, tau_nom, cfg);
        label  = regexprep(label, '^wnNaN', sprintf('wn%g', des.wn));
    end
    des.lambda = ifac*des.zeta*des.wn;               % integral pole [rad/s] for pp_core

    % gains, requirements and Simulink variables (controller on the nominal model)
    [res, ctrl] = pp_core(k_nom, tau_nom, des, cfg);
    if fixed_obs                                     % resulting factor, for the report
        f = abs(ctrl(1).p_obs.')/max(abs(ctrl(1).p));
        if abs(f(1) - f(2)) < 1e-6, obs_txt = sprintf('%.3g', f(1)); else, obs_txt = sprintf('%.3g-%.3g', f); end
    end

    % 6th and 7th requirement: crossover wc (~ bandwidth of the joint) and gain margin GM,
    % on the same loop as PM and Ms
    for i = 1:2
        [res(6, i), res(7, i)] = crossover(ctrl(i), k_nom(i), tau_nom(i), cfg);
    end
    bad = (res > lim & ~is_min) | (res < lim & is_min);           % 7 x 2

    L = {};
    L{end+1} = sprintf('==== %02d  %s   (wn %g rad/s, zeta %g, lambda = %g x zeta*wn = %.1f rad/s, observer %sx = %s rad/s)', ...
                       o, label, des.wn, des.zeta, ifac, des.lambda, obs_txt, mat2str(round(-ctrl(1).p_obs.')));
    L{end+1} = sprintf('    feedforward: model lead %g ms, friction ff_scale %g', 1e3*opts(o, 6), opts(o, 7));
    L{end+1} = sprintf('    %-22s %-10s %10s %10s', 'requirement', 'limit', 'motor 3165', 'motor 3166');
    for j = 1:numel(lim)
        if is_min(j), sgn = '>='; else, sgn = '<='; end
        L{end+1} = sprintf('    %-22s %s %-7.3g %9.3f%s %9.3f%s', lab{j}, sgn, lim(j), ...
                           res(j, 1), star(bad(j, 1)), res(j, 2), star(bad(j, 2))); %#ok<SAGROW>
    end

    failed = regexprep(lab(any(bad, 2)), ' \[.*\]', '');        % names without units
    if isempty(failed), verdict = 'all met'; else, verdict = ['NOT met: ' strjoin(failed, ', ')]; end

    % simulation of the design (motor = nominal model) and its trajectory errors
    m = nan(1, 7);  E = [];
    try
        tag   = run_and_save(model_name);
        runs(end+1, :) = {[tag '.mat'], 'PP', label}; %#ok<SAGROW>
        files = {[tag '.mat']};
        [m, sig] = pp_metrics(fullfile(data_sim, [tag '.mat']), t_skip, f_hf);
        E = pp_laps(sig, ptraj);                    % the same errors per speed level
    catch err
        warning('Run "%s" failed: %s', label, err.message);
        files = {['FAILED: ' err.message]};
    end
    L{end+1} = sprintf('    result: %s', verdict);
    L{end+1} = sprintf('    run file(s): %s', strjoin(files, ', '));
    % m = [joint 3165, joint 3166, tip RMS, tip max, contour RMS, contour max, HF voltage]
    L{end+1} = sprintf('    errors all     : con RMS %.3f max %.3f | tip RMS %.3f max %.3f mm | joint %.4f / %.4f deg | HF %.3f V', ...
                       m(5), m(6), m(3), m(4), m(1), m(2), m(7));
    lv = '';
    for j = 1:numel(E)
        L{end+1} = sprintf('    errors level %d : con RMS %.3f max %.3f | tip RMS %.3f max %.3f mm   (speeds %s)', ...
                           E(j).level, E(j).con_rms, E(j).con_max, E(j).tip_rms, E(j).tip_max, ...
                           mat2str(E(j).speeds, 3)); %#ok<SAGROW>
        lv = [lv, sprintf(' %7.3f', E(j).con_rms)]; %#ok<AGROW>
    end
    L{end+1} = '';
    fprintf('%s\n', L{:});
    rep = [rep, L]; %#ok<AGROW>
    % one summary row: worst motor for the margins, errors of the whole run
    summary{o} = sprintf('%02d  %-26s %6.1f %5.2f %5.1f-%-5.1f %6.3f %5.0f | %6.3f %6.3f %6.3f %6.3f %6.3f | %s', ...
                         o, label, min(res(2, :)), max(res(3, :)), min(res(6, :)), max(res(6, :)), ...
                         max(res(4, :)), -min(ctrl(1).p_obs), m(5), m(6), m(3), m(4), m(7), verdict);
    lev_sum{o} = sprintf('%02d  %-26s%s', o, label, lv);
end

%% 5. Summary, block for validate_controllers, save
head = sprintf('%-2s  %-26s %6s %5s %11s %6s %5s | %6s %6s %6s %6s %6s | %s', '#', 'design', ...
               'PM', 'Ms', 'wc', 'chat', 'p_obs', 'conRMS', 'conMax', 'tipRMS', 'tipMax', 'HF', 'requirements');
unit = sprintf('%-2s  %-26s %6s %5s %11s %6s %5s | %6s %6s %6s %6s %6s |', '', '', ...
               '[deg]', '[-]', '[rad/s]', '[V]', '[r/s]', '[mm]', '[mm]', '[mm]', '[mm]', '[V]');
S = [{'================ SUMMARY (margins: worst motor; errors: whole run) ================'}, ...
     {head, unit}, summary(:)', {''}, ...
     {'=== CONTOUR RMS [mm] BY SPEED LEVEL (1 = slow laps: friction; last = fast laps: bandwidth) ==='}, ...
     lev_sum(:)', {''}, ...
     {'=== paste into scripts/plot/validate_controllers.m (section "Runs to compare") ==='}, {'runs = {'}];
for k = 1:size(runs, 1)
    S{end+1} = sprintf('  ''%s'',  ''%s'',  ''%s''', runs{k, :}); %#ok<SAGROW>
end
S{end+1} = '};';
fprintf('%s\n', S{:});
rep = [rep, S];
txt = fullfile(data_sim, ['pp_tune_' datestr(now, 'yyyymmdd_HHMMSS') '.txt']); %#ok<TNOW1,DATST>
fid = fopen(txt, 'w');  fprintf(fid, '%s\n', rep{:});  fclose(fid);
fprintf('Saved in %s\n', txt);


%% ---------------- local functions ----------------
function v = same_len(x, n)
% list for 'pairs': n rows (a single value/row is used for every design)
if size(x, 1) == 1, v = repmat(x, n, 1);
elseif size(x, 1) == n, v = x;
else, error('pp_tune: with combine = ''pairs'' every list needs 1 or %d values.', n);
end
end

function wn = solve_wn(des, ifac, wc_target, k, tau, cfg)
% wn [rad/s] that gives crossover = wc_target on the worst motor (wc grows with wn, so the
% root is unique). Rounded DOWN to 0.1 rad/s: the crossover stays just below the target.
f  = @(w) wc_worst(w, des, ifac, k, tau, cfg) - wc_target;
wn = floor(10*fzero(f, [5 100]))/10;
end

function wc = wc_worst(w, des, ifac, k, tau, cfg)
% largest crossover of the two motors for the design with wn = w
des.wn = w;  des.lambda = ifac*des.zeta*w;
[~, ctrl] = pp_core(k, tau, des, cfg);
wc = max([crossover(ctrl(1), k(1), tau(1), cfg), crossover(ctrl(2), k(2), tau(2), cfg)]);
end

function s = star(b)
% '*' when a requirement is not met, ' ' otherwise
if b, s = '*'; else, s = ' '; end
end

function [wc, GM] = crossover(c, k, tau, cfg)
% Crossover frequency wc [rad/s] (|L| = 1) and gain margin GM [dB] (1/|L| where the phase is
% -180 deg) of the loop opened at the motor input, L = -Cy*G with the delay Td: same loop
% used by pp_core for PM and Ms.
G = ss([0, 1; 0, -1/tau], [0; -k*180/pi/tau], [1, 0], 0);
G.InputDelay = cfg.Td;
[gm, ~, ~, wc] = margin(-c.Cy*G);
GM = 20*log10(gm);                                 % Inf = the phase never reaches -180 deg
end
