%% LQG TESTS ON THE ROBOT - run one section at a time (Ctrl+Enter)
% Same procedure as control/pid_robot_tests.m. Tests (one change at a time):
%   0  Kalman filter + LQR of data/lqg/kf_lab.mat   ff_on 1  fc_on 0    'lqg_final'
%   1  feedforward off                              ff_on 0             'lqg_noFF'
%   2  feedforward lead T_ff 0 / 4.5 ms                                 'lqg_Tff0'
%   3  new Kalman / LQR tuning (data/lqg, datiKFProcessing.m)           'lqg_<name>'
%   4  disturbance 0.5 V (section 7)                                    'dist_lqg'
% The friction is compensated by the disturbance estimate: fc_on stays 0.

%% 0. Start of the session (once)
setup                                     % answer c (loads kf3165, kf3166, klqg3165, klqg3166)
ff_on = 1; fc_on = 0; d_amp_3165 = 0; d_amp_3166 = 0; run_label = '';
root = fileparts(which('setup'));
fl = @(t) fullfile(root, 'data', 'lab', [t '.mat']);
mdl = 'CNC_LQG';
T  = struct();                            % tags of the saved runs, by label

%% 1. Design: Kalman filter and LQR of a .mat in data/lqg (only for test 3)
load(fullfile(root, 'data', 'lqg', 'kf_lab.mat'));   % kf3165, kf3166, klqg3165, klqg3166

%% 2. Switches and label of the test (edit here)
ff_on = 1; fc_on = 0; d_amp_3165 = 0; d_amp_3166 = 0;  T_ff = 0.0045;
run_label = 'lqg_final';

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
R = {fl(T.lqg_final), 'LQG', 'lqg_final'
     fl(T.lqg_noFF),  'LQG', 'lqg_noFF'};
compare_controllers(R(:,1)')              % per lap against the speed
runs = R;  validate_controllers           % frequency + summary (clears runs)

%% 7. Disturbance: still trajectory (10 s) with a 0.5 V step at t = 5 s, then sections 3-5
traj = genera_traiettoria('fermo', 'durata', 10);  traj_ref = traj.dati;
set_param(mdl, 'StopTime', num2str(traj.durata));
d_amp_3165 = 0.5; d_amp_3166 = 0.5;
run_label = 'dist_lqg';

%% 8. Back to the final trajectory (rebuild after it)
traj = genera_traiettoria('prova_finale');  traj_ref = traj.dati;
set_param(mdl, 'StopTime', num2str(traj.durata));
d_amp_3165 = 0; d_amp_3166 = 0;
