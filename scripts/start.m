%% START - runs the three models of setup one after the other and compares them
% USE IT ONLY IN SIMULATION (setup answered s: Model_*.slx). On the robot every test is run by
% hand with the *_robot_tests.m script of each controller (control/pid, pole_placement, lqg,
% mpc): build, connect, start and save one test at a time.
% Run setup first (same MATLAB session), then start. The runs go to data/sim/comparisons/.
%
% For every model (order of setup_cfg.models: Model_pid_ff, Model_pp_obs, Model_LQG):
%   1) simulation of the model; the run lasts as the trajectory of setup (prova_finale 47.5 s)
%   2) at the end of the run the data are saved (run_and_save) and moved to
%        data/sim/comparisons/<yyyy-mm-dd_HH-MM>_<trajectory>/<n>_<model>_<date>_<time>.mat
% At the end: compare_controllers on that folder (figures and tables, saved in the folder too).
%
% The sequence runs in the background (MATLAB timer): the command window stays free.
%   cnc_sequence('status')   where the sequence is
%   cnc_sequence('abort')    stops the model that is running and ends the sequence
% The Stop button of the Simulink model works as usual (the run is saved as it is).
%
% Comparing again an old folder:   compare_controllers('data/sim/comparisons/<folder>')
% Last folder:                     compare_controllers

start_opt.models  = [];      % [] = all the models of setup, or e.g. {'Model_LQG'}
start_opt.build   = true;    % build each model before its run (ignored in simulation)
start_opt.ask     = true;    % dialogs before and after every run (none in simulation)
start_opt.compare = true;    % compare_controllers at the end

cnc_sequence('start', start_opt);
clear start_opt
