%% POLE PLACEMENT TESTS - simulation first, then the robot (one section at a time, Ctrl+Enter)
% TUNING IN SEQUENCE: each step changes one parameter and keeps the ones fixed before.
%   step 1  T01-T07  observer p_obs  100 / 183 / 220 / 257 / 440 / 300 / 350  (from B0, wn 27.9)
%   step 2  T08-T12  wn              20 / 26 / 28 / 30 / 38   with p_obs of step 1, zeta 1.5,
%                                    ifac 0.25: the wn chosen here fixes the crossover wc
%   step 3  T13-T17  zeta            2.0 / 1.6 / 1.45 / 1.35 / 0.8   with p_obs, wc of steps 1-2,
%                                    ifac 0.25 (wn re-solved for the same wc)
%   step 4  T18-T22  ifac            0.05 / 0.20 / 0.30 / 0.35 / 0.70  with p_obs, wc, zeta of
%                                    steps 1-3 (wn re-solved for the same wc)
%   T23              final design: everything from pp_fix (wn re-solved for the same wc)
% After each step write the chosen value in pp_fix (section 1): the next steps follow it.
% In a test, NaN = value fixed by the steps before (pp_fix); wn = NaN is re-solved by
% utils/pp_test_design.m with the same code as pole_place (pp_core + margin).
% Reference of each step = the design chosen in the step before (step 3: T10 if wn 28 was
% chosen, step 4: the zeta test you chose). T05-T07, T12, T17 are meant to ring / high Ms.
% SIMULATION: pp_mode = 'sim', sections 0, 1, then S (all the tests) or 2 + 5 (one test).
% ANALYSIS:   section 6a (KPIs against the parameter, ranking, voltage zoom): light.
%             Section 6 (compare_controllers, every lap and shape) draws many figures: few runs.
% ROBOT:      pp_mode = 'robot', sections 0, 1, then for every test 2, 3, 4, 5.

%% 0. Start of the session (once)
pp_mode = 'sim';                          % 'sim' = Model_pp_obs, 'robot' = CNC_pp_obs
addpath(fullfile(fileparts(matlab.desktop.editor.getActiveFilename), '..', '..'));   % scripts/ (setup.m)
setup                                     % answer s for 'sim', c for 'robot'
ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0; run_label = '';
root = setup_info.root;                   % repository root (written by setup)
% pp_mdl, not mdl: validate_controllers (a script) uses mdl for its own results
if strcmp(pp_mode, 'robot'), pp_mdl = 'CNC_pp_obs'; pp_sub = 'lab';
else,                        pp_mdl = 'Model_pp_obs'; pp_sub = 'sim'; end
fl = @(t) fullfile(root, 'data', pp_sub, [t '.mat']);   % saved run (data/sim or data/lab)
T  = struct();                            % tags of the saved runs, by label (T.T00, ...)
pp_used = struct();                       % values really used by each test (wn re-solved)

%% 1. Test list: one element per test (edit here, then run this section again)
% wn   [rad/s] speed of the controller pair      zeta [-] damping of the pair (> 1: real poles)
% ifac [-]     integral pole = ifac*zeta*wn      p_obs [rad/s] observer poles (both motors)
% Names start with pp_: pole_place.m clears every other variable.
% NaN = value fixed by the steps before (pp_fix); wn NaN = re-solved for the wc of step 2.
% Values chosen in the steps already done: NaN = step not done yet. Fill them one at a time,
% after each step (zeta0, ifac0: B0 values used in step 2, they define the wc of the chosen
% wn: do not change them)
pp_fix = struct('p_obs', 220, 'wn', NaN, 'zeta', NaN, 'ifac', NaN, 'zeta0', 1.5, 'ifac0', 0.25);
%              step 1 done    step 2      step 3        step 4
pp_tests = struct( ...
  'id',    {'T00', 'T01', 'T02', 'T03', 'T04', 'T05', 'T06', 'T07', 'T08', 'T09', 'T10', 'T11', 'T12', 'T13', 'T14', 'T15', 'T16', 'T17', 'T18', 'T19', 'T20', 'T21', 'T22', 'T23'}, ...
  'wn',    {27.9, 27.9, 27.9, 27.9, 27.9, 27.9, 27.9, 27.9, 20  , 26  , 28  , 30  , 38  , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN }, ...
  'zeta',  {1.5 , 1.5 , 1.5 , 1.5 , 1.5 , 1.5 , 1.5 , 1.5 , 1.5 , 1.5 , 1.5 , 1.5 , 1.5 , 2.0 , 1.6 , 1.45, 1.35, 0.8 , NaN , NaN , NaN , NaN , NaN , NaN }, ...
  'ifac',  {0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.25, 0.05, 0.20, 0.30, 0.35, 0.70, NaN }, ...
  'p_obs', {200 , 100 , 183 , 220 , 257 , 440 , 300 , 350 , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN , NaN }, ...
  'desc',  {'B0 reference (best compromise of every sim session)', ...
            'obs 100: very slow observer, old speed estimate (lag, PM down)', ...
            'obs 183: near the ideal, slower', ...
            'obs 220: near the ideal, faster', ...
            'obs 257: near, fast (starts to ring for a few samples)', ...
            'obs 440: ringing and voltage noise (stop if violent)', ...
            'obs 300: between 257 and 350, onset of sustained ringing', ...
            'obs 350: between 300 and 440, sustained ringing', ...
            'step 2, wn 20: low bandwidth, large tracking error', ...
            'step 2, wn 26', ...
            'step 2, wn 28', ...
            'step 2, wn 30', ...
            'step 2, wn 38: high Ms, low PM, overshoot at corners', ...
            'step 3, zeta 2.0: slow pole, slow recovery on slow laps', ...
            'step 3, zeta 1.6', ...
            'step 3, zeta 1.45', ...
            'step 3, zeta 1.35', ...
            'step 3, zeta 0.8: complex pair, low PM, ringing', ...
            'step 4, ifac 0.05: integral almost off, friction error', ...
            'step 4, ifac 0.20', ...
            'step 4, ifac 0.30', ...
            'step 4, ifac 0.35', ...
            'step 4, ifac 0.70: low PM, integral overshoot', ...
            'final design: pobs, wn (wc), zeta, ifac of pp_fix'});
fprintf('Tests: %s\n', strjoin({pp_tests.id}, ' '));

%% 2. Choose the test (the only line to change), design it and set the label
pp_id = ['T23'];

pp_cur = pp_tests(strcmp({pp_tests.id}, pp_id));
assert(numel(pp_cur) == 1, 'Test %s is not (or twice) in pp_tests.', pp_id);
% pp_des is read by pole_place.m: its fields replace the Settings of pole_place.
% NaN of the test -> values of pp_fix; wn NaN -> re-solved for the wc of step 2
[pp_des, pp_u] = pp_test_design(pp_cur, pp_fix);
pp_used.(pp_cur.id) = pp_u;
pole_place                                % write down the table: PM, Ms, wc, chatter, poles

ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0;  T_ff = 0.0045;
run_label = pp_cur.id;                    % file name and key of T (T.T00, T.T01, ...)
fprintf('\n>> %s: %s (wn %g, zeta %g, ifac %g, p_obs %g). Next: build.\n', ...
        pp_cur.id, pp_cur.desc, pp_u.wn, pp_u.zeta, pp_u.ifac, pp_u.p_obs);

%% 3. ROBOT: build (after every section 2)
qc_build_model(pp_mdl)

%% 4. ROBOT: robot at home -> connect, then start
qc_connect_model(pp_mdl)

%% 4a. 
qc_start_model(pp_mdl)

%% 5. Save the run (simulation: run_and_save runs the model first; robot: after the stop, ~50 s)
T.(matlab.lang.makeValidName(run_label)) = run_and_save(pp_mdl);
disp(T)

%% S. SIMULATION ONLY: every test of section 1, one after the other (~15 s each)
assert(strcmp(pp_mode, 'sim'), 'Section S is for pp_mode = ''sim''.');
for pp_k = 1:numel(pp_tests)
    pp_cur = pp_tests(pp_k);
    try
        [pp_des, pp_u] = pp_test_design(pp_cur, pp_fix);   % NaN -> pp_fix, wn re-solved
    catch pp_err                          % step not done yet (NaN in pp_fix): skip the test
        fprintf('%s skipped: %s\n', pp_cur.id, pp_err.message);  continue
    end
    pp_used.(pp_cur.id) = pp_u;
    pole_place                            % clears everything but T, fl, pp_* ...
    run_label = pp_cur.id;
    T.(run_label) = run_and_save(pp_mdl);    % simulates and saves in data/sim
end
disp(T)

%% 6. Analysis: edit the runs to compare (labels = run_label)
R = {fl(T.T00), 'PP', 'T00'
     fl(T.T01), 'PP', 'T01'};
compare_controllers(R(:,1)')              % per lap against the speed
runs = R;  validate_controllers           % frequency + summary (clears runs)

%% 6a. KPIs against one parameter, as pp_tune_analyze (errors, margins, ranking, figures)
% plot_runs reads the saved runs, computes margins (from the gains in each file) and errors,
% and writes data/<sim|lab>/runs_stats_<date>_<time>.txt; pp_tune_analyze reads that file like a
% pp_tune report: table, Errors and Margins figures with the parameter on the x axis, ranking.
% Figures and table saved in data/<sim|lab>/analysis_runs_stats_<date>_<time>/.
pp_show  = {'T01', 'T02', 'T03', 'T04', 'T05', 'T06', 'T07'};  % <- runs to compare (observer, by p_obs) (ids saved in T), e.g. one session
pp_param = 'pobs';                               % <- x axis: 'pobs', 'wn', 'zeta', 'ifac' or 'design'
% pp_show  = {'T08', 'T09', 'T10', 'T11', 'T12' };  % <- runs to compare (observer, by p_obs) (ids saved in T), e.g. one session
% pp_param = 'wn';                               % <- x axis: 'pobs', 'wn', 'zeta', 'ifac' or 'design'
% pp_show  = {'T13', 'T14', 'T15', 'T16', 'T17' };  % <- runs to compare (observer, by p_obs) (ids saved in T), e.g. one session
% pp_param = 'zeta';                               % <- x axis: 'pobs', 'wn', 'zeta', 'ifac' or 'design'
% pp_show  = {'T18', 'T19', 'T20', 'T21', 'T22' };  % <- runs to compare (observer, by p_obs) (ids saved in T), e.g. one session
% pp_param = 'ifac';                               % <- x axis: 'pobs', 'wn', 'zeta', 'ifac' or 'design'
% pp_show  = {'T00', 'T23'};  % <- runs to compare (observer, by p_obs) (ids saved in T), e.g. one session
% pp_param = 'design';                               % <- x axis: 'pobs', 'wn', 'zeta', 'ifac' or 'design'

% what to draw (the Errors and Margins figures of pp_tune_analyze are always drawn: few points)
pp_along = false;      % true: errors and voltages along the whole run (heavy: ~25000 samples
                       %       per run and signal; with 5 runs MATLAB can crash)
pp_zoom  = 'auto';     % voltages zoom, every sample, to see the ringing: 'auto' = first 1.5 s
                       % of the fastest laps of the first shape, [t0 t1] in s, [] = none.
                       % Use 2-4 runs in pp_show when you zoom: the curves overlap.
% runs not in T (T is lost when MATLAB restarts): newest file of that id on disk
for pp_k = 1:numel(pp_show)
    if ~isfield(T, pp_show{pp_k})
        pp_d = dir(fullfile(root, 'data', pp_sub, [pp_mdl '_' pp_show{pp_k} '_*.mat']));
        assert(~isempty(pp_d), 'No saved run of %s in data/%s: run it first.', pp_show{pp_k}, pp_sub);
        [~, pp_j] = max([pp_d.datenum]);
        T.(pp_show{pp_k}) = erase(pp_d(pp_j).name, '.mat');
        fprintf('%s from disk: %s\n', pp_show{pp_k}, pp_d(pp_j).name);
    end
end
pp_runs  = cell(numel(pp_show), 4);
for pp_k = 1:numel(pp_show)
    pp_t = pp_tests(strcmp({pp_tests.id}, pp_show{pp_k}));
    if isfield(pp_used, pp_t.id), pp_u = pp_used.(pp_t.id);       % values used in section 2/S
    else, [~, pp_u] = pp_test_design(pp_t, pp_fix); end          % (re-solved: run section 2 before a build)
    pp_runs(pp_k, :) = {fl(T.(pp_show{pp_k})), 'PP', [pp_t.id ' ' pp_t.desc], ...
                        [pp_u.wn, pp_u.zeta, pp_u.ifac, pp_u.p_obs]};
end
% plot_runs always draws the two figures along the run: they are made hidden (not rendered,
% so no graphics crash) and closed, unless pp_along = true (pp_tune_analyze starts with
% close all, so the run figures are drawn after it)
pp_plot = @(o) plot_runs(pp_runs, traj, 0, o);
set(groot, 'DefaultFigureVisible', 'off');
try
    pp_plot(struct('write', true));              % writes runs_stats_<date>_<time>.txt
catch pp_err
    set(groot, 'DefaultFigureVisible', 'on');  rethrow(pp_err);
end
set(groot, 'DefaultFigureVisible', 'on');
close(findobj('Type', 'figure', '-regexp', 'Name', 'along the path'));
pp_d = dir(fullfile(root, 'data', pp_sub, 'runs_stats_*.txt'));
[~, pp_k] = max([pp_d.datenum]);                 % the report just written
an_over = struct('study_file', fullfile(pp_d(pp_k).folder, pp_d(pp_k).name), 'pick', [], ...
                 'x_param', pp_param, 'time_plot', false, 'time_zoom', []);
pp_tune_analyze                                  % table, Errors, Margins, ranking (keeps pp_*)

% run figures: only the ones asked
if pp_along || ~isempty(pp_zoom)
    set(groot, 'DefaultFigureVisible', 'off');
    try
        pp_plot(struct('write', false, 'zoom', pp_zoom));
    catch pp_err
        set(groot, 'DefaultFigureVisible', 'on');  rethrow(pp_err);
    end
    set(groot, 'DefaultFigureVisible', 'on');
    pp_f = findobj('Type', 'figure', '-regexp', 'Name', 'along the path');
    if pp_along, set(pp_f, 'Visible', 'on'); else, close(pp_f); end
    set(findobj('Type', 'figure', 'Name', 'Voltages zoom'), 'Visible', 'on');
end

%% 7. Disturbance: still trajectory (10 s) with a 0.5 V step at t = 5 s, then sections 3-5
traj = genera_traiettoria('fermo', 'durata', 10);  traj_ref = traj.dati;
set_param(pp_mdl, 'StopTime', num2str(traj.durata));
d_amp_3165 = 0.5; d_amp_3166 = 0.5;
run_label = 'dist_pp';

%% 8. Back to the final trajectory (rebuild after it)
traj = genera_traiettoria('prova_finale');  traj_ref = traj.dati;
set_param(pp_mdl, 'StopTime', num2str(traj.durata));
d_amp_3165 = 0; d_amp_3166 = 0;