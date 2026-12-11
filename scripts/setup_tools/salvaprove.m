function file = salvaprove(model, label)
% SALVAPROVE  Saves the run just done, for validate_controllers (short wrapper of run_and_save).
%
%   salvaprove                       saves the run of the open CNC_* / Model_* model
%   salvaprove('CNC_LQG')            saves the run of CNC_LQG (or CNC_pid_ff, CNC_pp_obs, ...)
%   salvaprove('CNC_LQG', 'theta10') also adds a label at the end of the file name
%   file = salvaprove(...)           full path of the saved file
%
% Bench model (QUARC, external mode): it saves the data of the run you have just done.
% Simulation model (Model_*): it runs the simulation first, then saves (as run_and_save).
% The file holds every To Workspace signal and the controller gains of the workspace
% (PID: kp/ki/kd, PP: Kx/Ki/A_obs/B_obs, LQG: kfxxxx/klqgxxxx): run it right after the run,
% before the design script of another controller.
%
% Comparing controllers on the robot:
%   1) design script: pid_tune / pole_place / setup.m (LQG), same trajectory for all (or just: setup + start)
%   2) build + run CNC_<controller>.slx     3) salvaprove('CNC_<controller>')
%   4) repeat 1-3 for the other controllers 5) list the files in validate_controllers.m

if nargin < 1 || isempty(model)
    model = open_model();
end
[~, model] = fileparts(char(model));       % accepts also 'CNC_LQG.slx'
if nargin < 2, label = ''; end

tag  = run_and_save(model);
file = fullfile(data_folder(model), [tag '.mat']);

label = regexprep(strtrim(char(label)), '[^A-Za-z0-9]+', '_');
if ~isempty(label)
    renamed = fullfile(fileparts(file), [tag '_' label '.mat']);
    movefile(file, renamed);
    file = renamed;
    fprintf('Renamed: %s\n', file);
end
[~, nm, ext] = fileparts(file);
fprintf('To compare it, add this row to the runs of validate_controllers.m:\n   ''%s%s'',  ''%s'',  ''%s''\n', ...
        nm, ext, controller_type(model), strrep(model, '_', ' '));
end

% -------------------------------------------------------------------------
function model = open_model()
% The CNC_* / Model_* model that is open (the current one if there are several)
open_bd = find_system('SearchDepth', 0, 'Type', 'block_diagram');
open_bd = open_bd(~cellfun(@isempty, regexp(open_bd, '^(CNC|Model)_', 'once')));
if isempty(open_bd)
    error('No CNC_* or Model_* model is open: use salvaprove(''CNC_LQG'') (or the model name).');
end
if numel(open_bd) == 1
    model = open_bd{1};
else
    current = bdroot;
    if any(strcmp(open_bd, current))
        model = current;
    else
        error('Several models open (%s): give the name, e.g. salvaprove(''%s'').', ...
              strjoin(open_bd', ', '), open_bd{1});
    end
end
fprintf('Saving the run of %s\n', model);
end

function folder = data_folder(model)
% same rule as run_and_save: data/lab for a model in external mode, data/sim otherwise
root = fileparts(mfilename('fullpath'));
while ~isfolder(fullfile(root, 'data'))
    root = fileparts(root);
end
if strcmpi(get_param(model, 'SimulationMode'), 'external'), sub = 'lab'; else, sub = 'sim'; end
folder = fullfile(root, 'data', sub);
end

function t = controller_type(model)
% type to write in validate_controllers, from the model name
if contains(model, 'LQG', 'IgnoreCase', true),     t = 'LQG';
elseif contains(model, 'pp', 'IgnoreCase', true),  t = 'PP';
else,                                              t = 'PID';
end
end
