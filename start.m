%% START - runs the three models of setup one after the other and compares them
% Run setup first (same MATLAB session), then start. setup chooses robot (CNC_*) or
% simulation (Model_*): in simulation there are no dialogs and the runs go to
% data/sim/comparisons/ instead of data/lab/comparisons/.
%
% For every model (order of setup_cfg.models: CNC_pid_ff, CNC_pp_obs, CNC_LQG):
%   1) dialog: put the robot in the home position, Start / Skip / Abort
%   2) Build (QUARC), Connect, Start; the run lasts as the trajectory of setup (prova_finale 103.5 s)
%   3) at the end of the run the data are saved (run_and_save) and moved to
%        data/lab/comparisons/<yyyy-mm-dd_HH-MM>_<trajectory>/<n>_<model>_<date>_<time>.mat
%   4) dialog with the tracking error of the run: Keep / Repeat / Abort
% At the end: compare_controllers on that folder (figures and tables, saved in the folder too).
%
% The sequence runs in the background (MATLAB timer): the command window stays free.
%   cnc_sequence('status')   where the sequence is
%   cnc_sequence('abort')    stops the model that is running and ends the sequence
% The Stop button of the Simulink model works as usual (the run is saved as it is).
%
% Comparing again an old folder:   compare_controllers('data/lab/comparisons/<folder>')
% Last folder:                     compare_controllers

start_opt.models  = [];      % [] = all the models of setup, or e.g. {'CNC_LQG'} / {'Model_LQG'}
start_opt.build   = true;    % build each model before its run (needed after every setup)
start_opt.ask     = true;    % dialog before and after every run (leave true on the real robot)
start_opt.compare = true;    % compare_controllers at the end

cnc_sequence('start', start_opt);
clear start_opt
