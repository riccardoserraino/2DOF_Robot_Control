function V = run_design(file)
%RUN_DESIGN  Runs a design script (pid_tune.m, pole_place.m, ...) in its own workspace.
%   V = run_design(file)
%   V is a struct with every variable the script leaves behind: its own variables and the
%   ones it writes to the base workspace with assignin (pp_core does that).
%   The design scripts start with "clear; clc; close all": run here, the clear only empties
%   this function. The base workspace is emptied during the run (so every variable the
%   script writes there is caught, even if it had the same value before) and then put back
%   exactly as it was.

% base workspace kept outside this workspace (the script clears it)
setappdata(0, 'run_design_base0', base_snapshot());
evalin('base', 'clear');

try
    run(file);
catch rd_err__
    restore_base();
    rethrow(rd_err__);
end

rd_names__ = who;
rd_V__ = struct();
for rd_k__ = 1:numel(rd_names__)
    rd_V__.(rd_names__{rd_k__}) = eval(rd_names__{rd_k__});
end

% variables the script wrote to the base workspace (it was empty)
rd_b1__ = base_snapshot();
rd_nb__ = fieldnames(rd_b1__);
for rd_k__ = 1:numel(rd_nb__)
    rd_V__.(rd_nb__{rd_k__}) = rd_b1__.(rd_nb__{rd_k__});
end
restore_base();
V = rd_V__;
end

function S = base_snapshot()
names = evalin('base', 'who');
S = struct();
for k = 1:numel(names)
    S.(names{k}) = evalin('base', names{k});
end
end

function restore_base()
S = getappdata(0, 'run_design_base0');
evalin('base', 'clear');
for f = fieldnames(S).'
    assignin('base', f{1}, S.(f{1}));
end
rmappdata(0, 'run_design_base0');
end
