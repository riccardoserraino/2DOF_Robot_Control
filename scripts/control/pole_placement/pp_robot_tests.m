%% POLE PLACEMENT TESTS ON THE ROBOT - run one section at a time (Ctrl+Enter)
% Same procedure as control/pid_robot_tests.m. Tests (one change at a time):
%   0  final design: wn 30.6, zeta 1.5, ifac 0.15, p_obs 200   ff_on 1  fc_on 1  'pp_final'
%   1  observer p_obs 147 / 293 (obs factor 2 / 4)                        'obs147' ...
%   2  wn 27 / 33                                                         'wn27' ...
%   3  zeta 1.3 / 1.7  (wn re-adjusted for wc ~ 40, Table of Section 7)    'z13' ...
%   4  ifac 0.25 / 0.5 (wn re-adjusted)                                   'i025' ...
%   5  feedforward: T_ff 0 / 4.5 ms, fc_on 0 / 1 on the final design       'Tff0', 'fc0'
%   6  disturbance 0.5 V on the final design (section 7)                  'dist_pp'

%% 0. Start of the session (once)
setup                                     % answer c
ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0; run_label = '';
root = fileparts(which('setup'));
fl = @(t) fullfile(root, 'data', 'lab', [t '.mat']);
mdl = 'CNC_pp_obs';
T  = struct();                            % tags of the saved runs, by label

%% 1. Design: set wn, zeta, ifac, observer in pole_place.m (section 1), then run this section
pole_place                                % write down the table: PM, Ms, wc, chatter, poles

%% 2. Switches and label of the test (edit here)
ff_on = 1; fc_on = 1; d_amp_3165 = 0; d_amp_3166 = 0;  T_ff = 0.0045;
run_label = 'pp_final';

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
R = {fl(T.pp_final), 'PP', 'pp_final'
     fl(T.obs147),   'PP', 'obs147'};
compare_controllers(R(:,1)')              % per lap against the speed
runs = R;  validate_controllers           % frequency + summary (clears runs)

%% 7. Disturbance: still trajectory (10 s) with a 0.5 V step at t = 5 s, then sections 3-5
traj = genera_traiettoria('fermo', 'durata', 10);  traj_ref = traj.dati;
set_param(mdl, 'StopTime', num2str(traj.durata));
d_amp_3165 = 0.5; d_amp_3166 = 0.5;
run_label = 'dist_pp';

%% 8. Back to the final trajectory (rebuild after it)
traj = genera_traiettoria('prova_finale');  traj_ref = traj.dati;
set_param(mdl, 'StopTime', num2str(traj.durata));
d_amp_3165 = 0; d_amp_3166 = 0;
