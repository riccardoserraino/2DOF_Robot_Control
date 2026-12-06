function tag = pp_robot_run(id, model)
% PP_ROBOT_RUN  One robot run of the pole placement test plan, from settings to saved file.
%
%   pp_robot_run('R05')                 % run R05 of the list below on CNC_pp_obs
%   pp_robot_run('R05', 'CNC_pp_obs')   % same, model given explicitly
%   pp_robot_run('list')                % print the list of runs and stop
%
% WHAT IT DOES (the same steps as by hand, in the same order)
%   1. writes the settings of the run (wn, zeta, ifac, observer pole, feedforward lead and
%      friction scale) in pp_over and runs pole_place.m: pole_place uses them instead of
%      its section 1, prints its table and writes the gains for Simulink
%   2. qc_build_model            (the model is rebuilt with the new gains)
%   3. asks you to bring the robot HOME, then qc_connect_model + qc_start_model
%   4. waits for the run (Stop Time of the model), then asks you to confirm the end
%   5. run_and_save, then the file is renamed  data/lab/<id>_<label>.mat  (e.g. R10_FINAL.mat;
%      a repeated run gets _2, _3): the plot commands of pp_robot_session.txt use these names.
%      T.<label> = file name (base workspace), saved in data/lab/pp_robot_T.mat
%   6. quick check: errors and voltage of this run (plot_runs, no stats file) and one line
%      in data/lab/pp_robot_log.txt (id, label, file, settings, your note)
% R01 (PID) skips step 1: run your PID design lines first (as in the PID final run).
%
% The runs are the ones of pp_robot_runs.txt (same ids, same values).

if nargin < 2 || isempty(model), model = 'CNC_pp_obs'; end
L = run_list();
if strcmpi(id, 'list')
    for k = 1:numel(L), fprintf('%-4s %-22s %s\n', L(k).id, L(k).label, L(k).note); end
    tag = '';  return
end
k = find(strcmpi({L.id}, id), 1);
assert(~isempty(k), 'pp_robot_run: run "%s" not in the list (pp_robot_run(''list'')).', id);
r = L(k);
fprintf('\n===== %s  %s =====\n%s\n', r.id, r.label, r.note);

% ---- 1. design (pole_place in the base workspace, where Simulink reads the variables) ----
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', '..'), fullfile(here, '..', '..', 'plot'));   % run_and_save, plot_runs
if strcmp(r.type, 'PP')
    if ~bdIsLoaded(model), load_system(model); end
    has_lead = ~isempty(find_system(model, 'LookUnderMasks', 'all', 'Regexp', 'on', ...
                                    'Name', '^FF lead'));
    assert(has_lead || r.ff_lead_model == 0, ['%s has no feedforward lead block: run ' ...
           'make_fflead_models({''%s''}) once before the lead runs.'], model, model);
    over = rmfield(r, {'type', 'label', 'note'});
    assignin('base', 'pp_over', over);
    evalin('base', 'pole_place');                % prints the table: check it
    assignin('base', 'traj_id', 7);
else
    model = 'CNC_pid_ff';
    input(['PID run: the PID gains of your final PID run must be in the workspace ' ...
           '(run your PID lines now in another prompt if needed). Enter to go on: '], 's');
end
assignin('base', 'run_label', r.label);
if ~bdIsLoaded(model), load_system(model); end

% ---- 2-3. build, home, connect, start ----
a = input(sprintf('Check the table above. Build %s now? [Enter = yes, n = stop] ', model), 's');
if strcmpi(a, 'n'), tag = ''; fprintf('Stopped before the build.\n'); return, end
qc_build_model(model);
input('Bring the robot HOME, then press Enter to connect and start: ', 's');
qc_connect_model(model);
qc_start_model(model);

% ---- 4. wait for the end of the run ----
t_stop = str2double(get_param(model, 'StopTime'));
if isnan(t_stop) || isinf(t_stop), t_stop = 60; end
fprintf('Running (%.0f s). Stop it with the Simulink stop button if it rings badly.\n', t_stop);
pause(t_stop + 3);
t0 = tic;
while strcmp(get_param(model, 'SimulationStatus'), 'running') && toc(t0) < 30
    pause(1);
end
a = input('Run finished and Simulink stopped? [Enter = save, n = do not save] ', 's');
if strcmpi(a, 'n'), tag = ''; fprintf('%s NOT saved.\n', r.id); return, end

% ---- 5. save ----
tag = run_and_save(model);
lab = fullfile(here, '..', '..', '..', 'data', 'lab');
name = sprintf('%s_%s', r.id, r.label);  n = 1;               % readable file name
while isfile(fullfile(lab, [name '.mat'])), n = n + 1; name = sprintf('%s_%s_%d', r.id, r.label, n); end
movefile(fullfile(lab, [tag '.mat']), fullfile(lab, [name '.mat']));
evalin('base', 'if ~exist(''T'', ''var''), T = struct(); end');
evalin('base', sprintf('T.%s = ''%s'';', matlab.lang.makeValidName(r.label), name));
fprintf('Saved: data/lab/%s.mat   (inside: run tag %s)\n', name, tag);
tfile = fullfile(lab, 'pp_robot_T.mat');
evalin('base', sprintf('save(''%s'', ''T'');', tfile));      % safe copy of the run list

% ---- 6. quick check and log ----
note = '';
try
    R = plot_runs({[name '.mat'], r.type, r.label}, 7, 0, struct('write', false, 'zoom', 'auto'));
    a = R(strcmp({R.shape}, 'all'));
    fprintf(['QUICK CHECK %s: contour RMS %.3f mm (max %.2f), tracking RMS %.3f mm, ' ...
             'peak |u| %.2f V, HF %.3f V\n'], r.id, a.con_rms, a.con_max, a.tip_rms, a.u_max, a.hf);
    note = input('Note for the log (ringing? where? Enter = none): ', 's');
catch err
    warning('Quick check not drawn (%s): the file is saved anyway.', err.message);
end
logf = fullfile(lab, 'pp_robot_log.txt');
fid = fopen(logf, 'a');
if strcmp(r.type, 'PP')
    fprintf(fid, '%s  %-4s %-22s %s.mat  wn %g zeta %g ifac %g obs %g lead %g ms scale %g  | %s\n', ...
            datestr(now, 'yyyy-mm-dd HH:MM'), r.id, r.label, name, r.wn, r.zeta, r.ifac, ...
            r.obs_pole(1), 1e3*r.ff_lead_model, r.ff_scale, note); %#ok<TNOW1,DATST>
else
    fprintf(fid, '%s  %-4s %-22s %s.mat  PID | %s\n', datestr(now, 'yyyy-mm-dd HH:MM'), ...
            r.id, r.label, name, note); %#ok<TNOW1,DATST>
end
fclose(fid);
fprintf('Logged in data/lab/pp_robot_log.txt\n');
end


function L = run_list()
% Runs of pp_robot_runs.txt. Columns: id, label (no spaces/dots: field of T), wn, zeta,
% ifac, observer pole [rad/s], model FF lead [s], friction ff_scale, what the run shows.
c = {
 'R01', 'PID_ref',        NaN,  NaN, NaN,  NaN, NaN,    NaN,  'PID reference (wc 40, PM 60, FF + friction comp.)'
 'R02', 'B0_oldFF',       27.9, 1.5, 0.25, 200, 0,      0.5,  'B0, old feedforward: start point of every step'
 'R03', 'obs250',         27.9, 1.5, 0.25, 250, 0,      0.5,  'step 1: observer 250 rad/s, expected to RING'
 'R04', 'wn25',           25,   1.5, 0.25, 200, 0,      0.5,  'step 2: wn 25, slower joint'
 'R05', 'wn31',           31,   1.5, 0.25, 200, 0,      0.5,  'step 2: wn 31, beyond the wc limit (may ring)'
 'R06', 'zeta1p1',        33.5, 1.1, 0.25, 200, 0,      0.5,  'step 3: zeta 1.1 at wc 40, least margin'
 'R07', 'zeta1p7',        25.5, 1.7, 0.25, 200, 0,      0.5,  'step 3: zeta 1.7 at wc 40, most margin'
 'R08', 'ifac0p15',       30.6, 1.5, 0.15, 200, 0,      0.5,  'step 4: ifac 0.15 at wc 40'
 'R09', 'B0_FF',          27.9, 1.5, 0.25, 200, 0.0075, 0.75, 'step 5: B0 + FF (compare with R02)'
 'R10', 'FINAL',          30.6, 1.5, 0.15, 200, 0.0075, 0.75, 'step 6: FINAL design S2 + FF'
 'R11', 'FINAL_s0p5',     30.6, 1.5, 0.15, 200, 0.0075, 0.5,  'check: friction scale 0.5'
 'R12', 'FINAL_L4p5',     30.6, 1.5, 0.15, 200, 0.0045, 0.75, 'check: lead 4.5 ms (real delay)'
 'R13', 'FINAL_repeat',   30.6, 1.5, 0.15, 200, 0.0075, 0.75, 'LAST run: R10 repeated (drift)'
 'SP1', 'ifac0p30_FF',    26.7, 1.5, 0.30, 200, 0.0075, 0.75, 'spare: S3 (PM 59.4) + FF'
 'SP2', 'obs150',         27.9, 1.5, 0.25, 150, 0,      0.5,  'spare: observer 150 rad/s'
};
L = struct('id', c(:,1), 'label', c(:,2), 'wn', c(:,3), 'zeta', c(:,4), 'ifac', c(:,5), ...
           'obs_pole', c(:,6), 'ff_lead_model', c(:,7), 'ff_scale', c(:,8), 'note', c(:,9), ...
           'type', 'PP');
L(1).type = 'PID';
for k = 1:numel(L), L(k).obs_pole = L(k).obs_pole*[1; 1]; end
end
