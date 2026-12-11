%% MPC TESTS ON THE ROBOT - run one section at a time (Ctrl+Enter)
% Same procedure as control/pid/pid_robot_tests.m. Tests (one change at a time):
%   0  weights of prepare_mpc.m (qc, ql, r), friction feedforward on   'mpc_final'
%   1  weights changed in prepare_mpc.m (e.g. qc / 10)                 'mpc_qc1e7' ...
%   2  disturbance 0.5 V (section 7, setup the still path in prepare_mpc too)  'dist_mpc'
% The path is built by prepare_mpc.m with shape = 'prova_finale' (genera_traiettoria).

%% 0. Start of the session (once)
addpath(fullfile(fileparts(matlab.desktop.editor.getActiveFilename), '..', '..'));   % scripts/ (setup.m)
setup                                     % answer c (paths, parameters, test switches)
d_amp_3165 = 0; d_amp_3166 = 0; run_label = '';
root = setup_info.root;                   % repository root (written by setup)
fl = @(t) fullfile(root, 'data', 'lab', [t '.mat']);
mdl = 'CNC_MPC';
T  = struct();                            % tags of the saved runs, by label

%% 1. Design: set horizons and weights in scripts/control/mpc/prepare_mpc.m, then run this section
run(fullfile(root, 'scripts', 'control', 'mpc', 'prepare_mpc.m'))
load_system(mdl);                           % setup does not open CNC_MPC
set_param(mdl, 'StopTime', num2str(traj.t(end)));
set_param(mdl, 'ExtModeTrigDuration', num2str(ceil(traj.t(end)/0.002) + 1000));   % buffer = whole run

%% 2. Switches and label of the test (edit here)
d_amp_3165 = 0; d_amp_3166 = 0;
run_label = 'mpc_final';

%% 3. Build (after every change of sections 1 or 2)
qc_build_model(mdl)

%% 4. Robot at home -> connect, then start
qc_connect_model(mdl)

%%
qc_start_model(mdl)

%% 5. When the model has stopped (~50 s): save the run
T.(matlab.lang.makeValidName(run_label)) = run_and_save(mdl);
disp(T)

%% 6. Analysis: edit the runs to compare (labels = run_label)
R = {fl(T.mpc_final), 'MPC', 'mpc_final'
     fl(T.mpc_qc1e7), 'MPC', 'mpc_qc1e7'};
compare_controllers(R(:,1)')              % per lap against the speed
runs = R;  validate_controllers           % frequency + summary (clears runs)

