%% SETUP - prepares the three bench models (or the three simulation models) for the same run
% It asks first: robot (CNC_*.slx) or simulation (Model_*.slx)  (setup_cfg.mode below).
%   CNC_pid_ff.slx   PID + feedforward                (scripts/control/pid_tune.m)
%   CNC_pp_obs.slx   pole placement + Luenberger      (scripts/control/pole_placement/pole_place.m)
%   CNC_LQG.slx      Kalman filter + LQR (LQG)        (data/lqg/kf_lab.mat, datiKFProcessing.m)
%
% Run it once (from any folder), then:
%   start                      runs the three models one after the other on the robot, saves
%                              the runs in data/lab/comparisons/<date>_<trajectory>/ and plots them
% or run one model by hand: Build, Connect, Run of the CNC_*.slx you want.
%
% What it does
%   1) paths of the repository
%   2) the three designs, each in its own workspace (pid_tune and pole_place start with
%      "clear": run here they do not clear each other)
%   3) the trajectory chosen below, the same for all the models: traj (struct) and
%      traj_ref = [t x y vx vy ax ay], read by the From Workspace block "traj_ref"
%   4) the models are only CHECKED, no block is changed and no .slx is saved
%      (scripts/setup_tools/prepare_cnc_model.m): From Workspace traj_ref present, switches on
%      the trajectory, rate limiters fast enough. "!!" lines = to fix by hand in Simulink.
%      Set in memory only: Stop time, External mode buffer, single simulation output off.
%   5) the variables of each design go into the MODEL WORKSPACE of its model.
%      Every controller uses the identified k_xxxx_load / tau_xxxx_load; the Model_* simulate
%      the motor with k/tau_xxxx_plant, delay and Coulomb friction (parameters.m).
%      With the model workspace each model reads its own values, so the three can be built
%      one after the other without running the design scripts again.
%      If you change a design (pid_tune, pole_place, kf_lab.mat), run setup again.
%   6) goes to build/, where QUARC writes the generated code
%
% After a run done by hand: salvaprove('CNC_xxx') (data/lab/) or, for the LQG analysis,
% salva_prova / analizza_prova (data/lqg/prove/).

%% ===== Settings =====
setup_cfg.trajectory   = 'prova_finale';  % genera_traiettoria('elenco'): prova_finale,
                                          % saturazione_figure, saturazione_assi, raccolta_dati,
                                          % quadrato, rombo, cerchio, fermo
setup_cfg.traj_options = {};              % e.g. {'periodo', 3, 'giri', 4} for quadrato/rombo/cerchio
setup_cfg.mode         = 'ask';           % 'ask' = asked in the command window,
                                          % 'cnc' = real robot: CNC_pid_ff, CNC_pp_obs, CNC_LQG
                                          % 'sim' = simulation: Model_pid_ff, Model_pp_obs, Model_LQG
setup_cfg.controllers  = {'pid_ff', 'pp_obs', 'LQG'};   % order used by start.m
setup_cfg.kf_file      = 'kf_lab.mat';    % Kalman + LQR in data/lqg/
setup_cfg.test         = struct( ...      % test switches, the same for every model
    'ff_on',      1, ...                  % feedforward on (1) / off (0)
    'fc_on',      0, ...                  % Coulomb compensation in the feedforward on (1) / off (0)
    'd_amp_3165', 0, ...                  % input disturbance [V], 0 = none
    'd_amp_3166', 0, ...
    'd_time',     5, ...                  % [s] time of the disturbance step
    'run_label',  '');                    % optional text added to the name of the runs

%% ===== Robot or simulation =====
if strcmpi(setup_cfg.mode, 'ask')
    setup_ans = strtrim(input('Run on the robot (CNC_*.slx) or in simulation (Model_*.slx)? [c/s]: ', 's'));
    if ~isempty(setup_ans) && any(lower(setup_ans(1)) == 'sm')
        setup_cfg.mode = 'sim';
    else
        setup_cfg.mode = 'cnc';
    end
end
switch lower(setup_cfg.mode)
    case 'cnc', setup_prefix = 'CNC_';
    case 'sim', setup_prefix = 'Model_';
    otherwise,  error('setup_cfg.mode must be ''ask'', ''cnc'' or ''sim''.');
end
setup_cfg.models = strcat(setup_prefix, setup_cfg.controllers);
fprintf('Mode %s: %s\n', upper(setup_cfg.mode), strjoin(setup_cfg.models, ', '));

%% ===== 1) Paths =====
setup_root = fileparts(mfilename('fullpath'));
addpath(setup_root);
addpath(fullfile(setup_root, 'slx'));
addpath(fullfile(setup_root, 'scripts'));                       % parameters, run_and_save, salvaprove
addpath(genpath(fullfile(setup_root, 'scripts', 'trajectory')));
addpath(genpath(fullfile(setup_root, 'scripts', 'control')));   % pid_tune, pole placement, lqg
addpath(fullfile(setup_root, 'scripts', 'plot'));               % validate_controllers, plotter
addpath(fullfile(setup_root, 'scripts', 'setup_tools'));
addpath(fullfile(setup_root, 'scripts', 'compare'));

%% ===== 2) Designs =====
% (the design scripts print their tables and then setup prints a summary at the end)
setup_des = struct();
setup_des.CNC_pid_ff = run_design(fullfile(setup_root, 'scripts', 'control', 'pid_tune.m'));
setup_des.CNC_pp_obs = run_design(fullfile(setup_root, 'scripts', 'control', 'pole_placement', 'pole_place.m'));

% LQG = parameters + PID gains (CNC_LQG.slx has the PID side loop too) + Kalman/LQR
setup_des.CNC_LQG = setup_des.CNC_pid_ff;
setup_kf_path = fullfile(setup_root, 'data', 'lqg', setup_cfg.kf_file);
assert(isfile(setup_kf_path), 'File %s not found: run datiKFProcessing.m', setup_kf_path);
setup_kf = load(setup_kf_path, 'kf3165', 'kf3166', 'klqg3165', 'klqg3166');
for setup_f = fieldnames(setup_kf).'
    setup_des.CNC_LQG.(setup_f{1}) = setup_kf.(setup_f{1});
end
setup_kf_date = dir(setup_kf_path);

% the simulation models use the same designs as the bench models
setup_des.Model_pid_ff = setup_des.CNC_pid_ff;
setup_des.Model_pp_obs = setup_des.CNC_pp_obs;
setup_des.Model_LQG    = setup_des.CNC_LQG;

% traj_id (= 7, set by pole_place) is kept for every model: a traj_select block left in a
% model (even unconnected) needs it to compile. run_and_save appends it to the file names.
% The test switches stay out of the model workspaces: only in the base workspace, so they can be
% changed from the command window (e.g. ff_on = 0) before a run.
for setup_f = fieldnames(setup_des).'
    setup_des.(setup_f{1}) = rmfield_if(setup_des.(setup_f{1}), [{'ans'}, fieldnames(setup_cfg.test).']);
    if ~isfield(setup_des.(setup_f{1}), 'traj_id'), setup_des.(setup_f{1}).traj_id = 7; end
end
put_in_base(setup_cfg.test);
fprintf('Test: ff_on %d, fc_on %d, d_amp %g / %g V at t = %g s\n', setup_cfg.test.ff_on, ...
        setup_cfg.test.fc_on, setup_cfg.test.d_amp_3165, setup_cfg.test.d_amp_3166, setup_cfg.test.d_time);

%% ===== 3) Trajectory =====
fprintf('\n=== Trajectory ===\n');
traj     = genera_traiettoria(setup_cfg.trajectory, setup_cfg.traj_options{:});
traj_ref = traj.dati;                     % From Workspace: [t x y vx vy ax ay]

%% ===== Base workspace: the variables of all the designs =====
% (pole placement first, then PID and LQG: in the base workspace k_xxxx_load / tau_xxxx_load
%  are the identified values; CNC_pp_obs reads its own from its model workspace)
for setup_m = {'CNC_pp_obs', 'CNC_pid_ff', 'CNC_LQG'}
    put_in_base(setup_des.(setup_m{1}));
end

%% ===== 4-5) Models =====
setup_report = struct();
for setup_i = 1:numel(setup_cfg.models)
    setup_m = setup_cfg.models{setup_i};
    fprintf('\n=== %s ===\n', setup_m);
    load_system(fullfile(setup_root, 'slx', [setup_m '.slx']));
    setup_rep = prepare_cnc_model(setup_m, traj);
    fprintf('  %s\n', setup_rep{:});
    setup_n = fill_model_workspace(setup_m, setup_des.(setup_m));
    fprintf('  %d design variables in the model workspace\n', setup_n);
    setup_report.(setup_m) = setup_rep;
end

%% ===== Summary of the designs =====
fprintf('\n=== Controllers ===\n');
setup_v = setup_des.CNC_pid_ff;
fprintf('PID + FF        3165: Kp %.4f Ki %.4f Kd %.4f | 3166: Kp %.4f Ki %.4f Kd %.4f | N %g rad/s\n', ...
        setup_v.kp_3165, setup_v.ki_3165, setup_v.kd_3165, setup_v.kp_3166, setup_v.ki_3166, setup_v.kd_3166, ...
        setup_v.N_pid);
setup_v = setup_des.CNC_pp_obs;
for setup_mm = {'3165', '3166'}
    fprintf('Pole placement  %s: Kx %s  Ki %.4g  observer poles %s rad/s  (model k %.3f, tau %.4f)\n', ...
            setup_mm{1}, mat2str(setup_v.(['Kx_' setup_mm{1}]), 4), setup_v.(['Ki_' setup_mm{1}]), ...
            mat2str(round(sort(abs(eig(setup_v.(['A_obs_' setup_mm{1}])))).'),1), ...
            setup_v.(['k_' setup_mm{1} '_load']), setup_v.(['tau_' setup_mm{1} '_load']));
end
fprintf('LQG (%s, %s)\n', setup_cfg.kf_file, datestr(setup_kf_date.datenum, 'dd-mmm-yyyy HH:MM'));
for setup_mm = {'3165', '3166'}
    setup_k = setup_kf.(['kf' setup_mm{1}]);   setup_K = setup_kf.(['klqg' setup_mm{1}]);
    setup_po = sort(abs(eig(setup_k.obs.A)), 'descend');
    if isfield(setup_k, 'fattore_Rn'), setup_fr = setup_k.fattore_Rn; else, setup_fr = NaN; end
    fprintf('                %s: Q_omega %.3g  Q_d %.3g  R x%g -> observer |p| %s rad/s | K = [%.2f %.3f]\n', ...
            setup_mm{1}, setup_k.Qn(2,2), setup_k.Qn(3,3), setup_fr, mat2str(round(setup_po.')), setup_K);
end

%% ===== 6) Build folder =====
setup_build = fullfile(setup_root, 'build');
if ~isfolder(setup_build), mkdir(setup_build); end
cd(setup_build);

setup_info = struct('root', setup_root, 'cfg', setup_cfg, 'designs', setup_des, ...
                    'report', setup_report, 'kf_file', setup_kf_path, 'time', now); %#ok<TNOW1>
fprintf('\nReady: trajectory ''%s'' (%.2f s) on %s.\n', traj.nome, traj.durata, strjoin(setup_cfg.models, ', '));
fprintf('Working folder: build/. Next: start  (or Build + Connect + Run of one model by hand).\n');
fprintf(['Remember: the models must be BUILT again after setup (start.m does it). ' ...
         'If you close a model, answer "No" to save: setup did not change any block,\n' ...
         'only the run settings and the model workspace, which it refills every time.\n']);
clear setup_i setup_m setup_mm setup_f setup_v setup_k setup_K setup_po setup_fr setup_rep ...
      setup_n setup_ans setup_prefix setup_kf setup_kf_date setup_kf_path setup_build setup_report setup_des setup_cfg setup_root

%% ===== local functions =====
function S = rmfield_if(S, names)
S = rmfield(S, intersect(fieldnames(S), names));
end

function put_in_base(V)
for f = fieldnames(V).'
    assignin('base', f{1}, V.(f{1}));
end
end

function n = fill_model_workspace(model, V)
% only the values a block can use: numbers, logicals, structs (kf3165: struct with an ss
% inside), text. tf / pid / options objects of the design scripts are left out.
mws = get_param(model, 'ModelWorkspace');
clear(mws);
n = 0;
for f = fieldnames(V).'
    v = V.(f{1});
    if isnumeric(v) || islogical(v) || isstruct(v) || ischar(v)
        assignin(mws, f{1}, v);
        n = n + 1;
    end
end
end
