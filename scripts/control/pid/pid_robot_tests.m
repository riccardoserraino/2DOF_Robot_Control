%% PID TESTS ON THE ROBOT - run one section at a time (Ctrl+Enter)
% Tests (one change at a time, each compared with the previous one):
%   0  wc 20, pm 60, n_N 5, n_I 5          ff_on 0  fc_on 0   run_label 'wc20'
%   1  wc 30 / 40 / 50                     ff_on 0            'wc30' ...
%   2  chosen wc, pm 45 / 75               ff_on 0            'pm45' ...
%   3  chosen wc, pm, n_N 3 / 10           ff_on 0            'N3' ...
%   4  wc 20 + FF                          ff_on 1            'wc20 FF'
%   5  as 4 + Coulomb compensation         ff_on 1  fc_on 1   'wc20 FF fc'
%   6  disturbance 0.5 V, wc 20 and wc 40  ff_on 1  fc_on 1   'dist wc20' (section 6)
% Constraints: wc <= 50 rad/s, PM on _plant >= 45 deg, Ms <= 1.6, noise <= 0.2-0.3 V/count.
% Do not use start.m here: it puts back the PID gains of setup.

%% 0. Start of the session (once)
addpath(fullfile(fileparts(matlab.desktop.editor.getActiveFilename), '..', '..'));   % scripts/ (setup.m)
setup                                     % answer c
ff_on = 0; fc_on = 0; d_amp_3165 = 0; d_amp_3166 = 0; run_label = '';
root = setup_info.root;                   % repository root (written by setup)
fl = @(t) fullfile(root, 'data', 'lab', [t '.mat']);
mdl = 'CNC_pid_ff';
T  = struct();                            % tags of the saved runs, by label

%% 1. Design: set wc, pm, n_N, n_I in pid_tune.m, then run this section
pid_tune                                  % write down the table: PM, GM, Ms, noise, PM on _plant

%% 2. Switches and label of the test (edit here)
ff_on = 0; fc_on = 0; d_amp_3165 = 0; d_amp_3166 = 0;
run_label = 'wc20';

%% 3. Build (after every change of sections 1 or 2)
qc_build_model(mdl)

%% 4. Robot at home -> connect, then start
qc_connect_model(mdl)

%%
qc_start_model(mdl)

%% 5. When the model has stopped (~80 s): save the run
T.(matlab.lang.makeValidName(run_label)) = run_and_save(mdl);
disp(T)

%% 6. Analysis: edit the runs to compare (labels = run_label)
R = {fl(T.wc20), 'PID', 'wc20'
     fl(T.wc30), 'PID', 'wc30'};
compare_controllers(R(:,1)')              % per lap against the speed
runs = R;  validate_controllers           % frequency + summary (clears runs)
% results in data/lab/analysis/<date>_<label1>_vs_<label2>/

%% 7. Test 6: still trajectory (10 s) with the disturbance, then sections 3-5 (6: validate only)
traj = genera_traiettoria('fermo', 'durata', 10);  traj_ref = traj.dati;
set_param(mdl, 'StopTime', num2str(traj.durata));
ff_on = 1; fc_on = 1; d_amp_3165 = 0.5; d_amp_3166 = 0.5;   % step at t = d_time = 5 s
run_label = 'dist wc20';

%% 8. Back to the final trajectory (rebuild after it)
traj = genera_traiettoria('prova_finale');  traj_ref = traj.dati;
set_param(mdl, 'StopTime', num2str(traj.durata));
d_amp_3165 = 0; d_amp_3166 = 0;
