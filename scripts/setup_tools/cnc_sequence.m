function cnc_sequence(cmd, opt)
%CNC_SEQUENCE  Runs the models prepared by setup.m one after the other (called by start.m).
%   cnc_sequence('start', opt)   starts the sequence
%   cnc_sequence('abort')        stops the model that is running and ends the sequence
%                                (the runs already saved are kept and compared)
%   cnc_sequence('status')       prints where the sequence is
%
%   For every model: dialog (robot at home?) -> Build -> Connect -> Start -> wait for the end
%   of the run -> save -> dialog (keep / repeat / abort). At the end: compare_controllers.
%
%   The sequence runs on a MATLAB timer, NOT in a loop: between two steps MATLAB is free,
%   so External mode can upload the data (QUARC: "the Simulink external mode interface is
%   not fully functional when a MATLAB script is running"). The command window stays usable.
%
%   opt.models   cell of model names ([] = the models of setup.m, in that order)
%   opt.build    true: build every model before its run (needed after every setup)
%   opt.ask      true: dialog before and after every run (robot at home, keep the run?)
%   opt.folder   output folder ([] = data/lab/comparisons/<yyyy-mm-dd_HH-MM>_<trajectory>)
%   opt.compare  true: compare_controllers on the folder at the end

if nargin < 1, cmd = 'start'; end
switch lower(cmd)
    case 'start',  start_sequence(opt);
    case 'abort',  abort_sequence();
    case 'status', print_status();
    otherwise,     error('cnc_sequence: unknown command %s', cmd);
end
end

%% ======================================================================================
function start_sequence(opt)
if isappdata(0, 'cnc_sequence')
    error('A sequence is already running: cnc_sequence(''abort'') to stop it.');
end
assert(evalin('base', 'exist(''setup_info'', ''var'') && exist(''traj'', ''var'')'), ...
       'Run setup first (setup_info and traj not found in the workspace).');
info = evalin('base', 'setup_info');
traj = evalin('base', 'traj');

def = struct('models', [], 'build', true, 'ask', true, 'folder', [], 'compare', true);
for f = fieldnames(def).'
    if ~isfield(opt, f{1}), opt.(f{1}) = def.(f{1}); end
end
if isempty(opt.models), opt.models = info.cfg.models; end
if ischar(opt.models), opt.models = {opt.models}; end
for k = 1:numel(opt.models)
    assert(isfield(info.designs, opt.models{k}), ...
           '%s was not prepared by setup (setup_cfg.models).', opt.models{k});
    load_system(opt.models{k});
end
if isempty(opt.folder)
    if strcmpi(get_param(opt.models{1}, 'SimulationMode'), 'external'), sub = 'lab'; else, sub = 'sim'; end
    opt.folder = fullfile(info.root, 'data', sub, 'comparisons', ...
                          [datestr(now, 'yyyy-mm-dd_HH-MM') '_' traj.nome]); %#ok<TNOW1,DATST>
end
if ~isfolder(opt.folder), mkdir(opt.folder); end
build_dir = fullfile(info.root, 'build');
if ~isfolder(build_dir), mkdir(build_dir); end
cd(build_dir);                                    % QUARC writes the generated code here

st = struct('opt', opt, 'info', info, 'traj', traj, 'i', 1, 'phase', 'ask', ...
            't0', tic, 'files', {{}}, 'labels', {{}}, 'log', {{}});
setappdata(0, 'cnc_sequence', st);
setappdata(0, 'run_and_save_active', true);       % StopFcn autosave of the team models: skip

fprintf('\n=== Sequence: %s, trajectory ''%s'' (%.1f s each) ===\n', ...
        strjoin(opt.models, ' -> '), traj.nome, traj.durata);
fprintf('Runs saved in %s\n', opt.folder);
fprintf('Emergency stop: Stop button of the model, or  cnc_sequence(''abort'')\n\n');

tm = timer('Name', 'cnc_sequence', 'Period', 0.5, 'ExecutionMode', 'fixedSpacing', ...
           'BusyMode', 'drop', 'TimerFcn', @(~, ~) tick(), 'StartDelay', 0.2);
start(tm);
end

%% ======================================================================================
function tick()
st = getappdata(0, 'cnc_sequence');
if isempty(st), stop_timer(); return; end
m  = st.opt.models{st.i};
nm = numel(st.opt.models);
try
    switch st.phase
        case 'ask'
            if st.opt.ask && is_external(m)
                a = questdlg(sprintf(['Run %d of %d: %s\n\nPut the robot in the HOME position ' ...
                    '(point C at the centre, both links at 0 deg) and keep the work area clear.\n\n' ...
                    'Build (%s) and start the run of %.1f s?'], st.i, nm, m, ...
                    yesno(st.opt.build), st.traj.durata), 'CNC comparison', 'Start', 'Skip', 'Abort', 'Start');
            else
                a = 'Start';
            end
            switch a
                case 'Start', st = set_phase(st, 'build');
                case 'Skip',  st = say(st, sprintf('%s skipped', m));  st = next_model(st);
                otherwise,    finish(st, 'aborted by the user');  return
            end

        case 'build'
            apply_design(st, m);
            clear_signals(m);
            if st.opt.build && is_external(m)
                fprintf('[%s] build ...\n', m);
                quarc(m, 'build');
            end
            if is_external(m)
                st = set_phase(st, 'connect');
            else
                st = set_phase(st, 'simulate');
            end

        case 'simulate'                           % Model_*.slx: normal simulation
            fprintf('[%s] simulation ...\n', m);
            tag = run_and_save(m, true);
            st  = store_run(st, m, tag);
            st  = set_phase(st, 'review');

        case 'connect'
            fprintf('[%s] connect ...\n', m);
            quarc(m, 'connect');
            st = set_phase(st, 'wait_connect');

        case 'wait_connect'
            if strcmp(get_param(m, 'SimulationStatus'), 'external')
                fprintf('[%s] START (%.1f s)\n', m, st.traj.durata);
                quarc(m, 'start');
                st = set_phase(st, 'running');
            elseif toc(st.t0) > 60
                error('%s did not connect within 60 s (is the target running?).', m);
            end

        case 'running'
            if ~strcmp(get_param(m, 'SimulationStatus'), 'external')
                fprintf('[%s] stopped after %.1f s, waiting for the data ...\n', m, toc(st.t0));
                st = set_phase(st, 'collect');
            elseif toc(st.t0) > st.traj.durata + 30
                warning('%s still connected %.0f s after the end of the run: stopping it.', ...
                        m, toc(st.t0) - st.traj.durata);
                quarc(m, 'stop');
                st = set_phase(st, 'collect');
            end

        case 'collect'
            ready = evalin('base', 'exist(''xc_real'', ''var'')');
            if ready || toc(st.t0) > 20
                if ~ready
                    warning('[%s] no data after 20 s: the run is not saved.', m);
                    st = set_phase(st, 'review');
                else
                    tag = run_and_save(m, false);
                    st  = store_run(st, m, tag);
                    st  = set_phase(st, 'review');
                end
            end

        case 'review'
            msg = quick_check(st, m);
            fprintf('[%s] %s\n', m, msg);
            if st.opt.ask && is_external(m)
                a = questdlg(sprintf('%s\n\n%s\n\nKeep this run and go on?', m, msg), ...
                             'CNC comparison', 'Keep', 'Repeat', 'Abort', 'Keep');
            else
                a = 'Keep';
            end
            switch a
                case 'Keep'
                    st = next_model(st);
                case 'Repeat'
                    st = drop_run(st, m);
                    st = set_phase(st, 'ask');
                otherwise
                    setappdata(0, 'cnc_sequence', st);
                    finish(st, 'aborted by the user');
                    return
            end
    end
catch err
    fprintf(2, '[%s] ERROR in phase %s: %s\n', m, st.phase, err.message);
    a = questdlg(sprintf('%s, phase %s:\n%s', m, st.phase, err.message), 'CNC comparison', ...
                 'Retry', 'Skip model', 'Abort', 'Abort');
    switch a
        case 'Retry',      st = set_phase(st, 'ask');
        case 'Skip model', st = next_model(st);
        otherwise,         setappdata(0, 'cnc_sequence', st);  finish(st, 'error');  return
    end
end
if isappdata(0, 'cnc_sequence')
    setappdata(0, 'cnc_sequence', st);
end
end

%% ======================================================================================
function st = set_phase(st, ph)
st.phase = ph;
st.t0 = tic;
end

function st = say(st, txt)
fprintf('%s\n', txt);
st.log{end+1} = txt;
end

function st = next_model(st)
if st.i >= numel(st.opt.models)
    setappdata(0, 'cnc_sequence', st);
    finish(st, 'done');
    st = [];
    return
end
st.i = st.i + 1;
st = set_phase(st, 'ask');
end

function apply_design(st, m)
% the design variables of model m in the base workspace too: run_and_save saves the gains
% it finds there, and they must be the ones of this controller
V = st.info.designs.(m);
for f = fieldnames(V).'
    assignin('base', f{1}, V.(f{1}));
end
end

function clear_signals(m)
% old To Workspace variables would be saved as if they were the new run
blk = find_system(m, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'BlockType', 'ToWorkspace');
names = unique(get_param(blk, 'VariableName'));
if ischar(names), names = {names}; end
evalin('base', ['clear ' strjoin([names(:).', {'out'}], ' ')]);
end

function tf = is_external(m)
tf = strcmpi(get_param(m, 'SimulationMode'), 'external');
end

function quarc(m, what)
% QUARC command, or the Simulink equivalent if QUARC is not on the path
q = struct('build', 'qc_build_model', 'connect', 'qc_connect_model', ...
           'start', 'qc_start_model', 'stop', 'qc_stop_model');
if exist(q.(what), 'file')
    feval(q.(what), m);
elseif strcmp(what, 'build')
    slbuild(m);
else
    set_param(m, 'SimulationCommand', what);
end
end

function st = store_run(st, m, tag)
% moves the file written by run_and_save into the folder of the sequence, with the
% trajectory (phases: laps, figures) and the setup report
src = '';
for sub = {'lab', 'sim'}
    f = fullfile(st.info.root, 'data', sub{1}, [tag '.mat']);
    if isfile(f), src = f; end
end
assert(~isempty(src), 'File of run %s not found in data/lab or data/sim.', tag);
dst = fullfile(st.opt.folder, sprintf('%d_%s.mat', st.i, tag));
movefile(src, dst);
A = struct();
A.traj = st.traj;
A.run_info = struct('model', m, 'order', st.i, 'tag', tag, 'time', now, ...
                    'setup_report', {st.info.report.(m)}); %#ok<TNOW1>
save(dst, '-struct', 'A', '-append');
st.files{st.i}  = dst;
st.labels{st.i} = m;
st = say(st, sprintf('[%s] saved %s', m, dst));
end

function st = drop_run(st, m)
if numel(st.files) >= st.i && ~isempty(st.files{st.i}) && isfile(st.files{st.i})
    delete(st.files{st.i});
    st = say(st, sprintf('[%s] run deleted, repeating it', m));
    st.files{st.i} = '';
end
end

function msg = quick_check(st, m)
if numel(st.files) < st.i || isempty(st.files{st.i})
    msg = 'no data saved';
    return
end
S = load(st.files{st.i});
[t, xr] = read_sig(S, 'xc_real');   [~, yr] = read_sig(S, 'yc_real');
if isempty(xr), [t, xr] = read_sig(S, 'xc_sim');  [~, yr] = read_sig(S, 'yc_sim'); end
[td, xd] = read_sig(S, 'xc_des');   [~, yd] = read_sig(S, 'yc_des');
if isempty(t) || isempty(td)
    msg = 'xc_real / xc_des missing in the saved run';
    return
end
n  = min([numel(t), numel(xr), numel(yr)]);
xd = interp1(td, xd, t(1:n), 'linear', 'extrap');
yd = interp1(td(1:numel(yd)), yd, t(1:n), 'linear', 'extrap');
e  = 1e3*hypot(xr(1:n) - xd, yr(1:n) - yd);
msg = sprintf('recorded %.1f of %.1f s | tracking error RMS %.2f mm, max %.2f mm', ...
              t(n) - t(1), st.traj.durata, sqrt(mean(e.^2)), max(e));
if t(n) - t(1) < st.traj.durata - 0.5
    msg = [msg ' | STOPPED EARLY'];
end
end

function [t, v] = read_sig(S, name)
t = [];  v = [];
f = '';
if isfield(S, 'run_tag') && isfield(S, [name '_' S.run_tag]), f = [name '_' S.run_tag];
elseif isfield(S, name), f = name;
end
if isempty(f), return; end
r = S.(f);
if isa(r, 'timeseries'), t = r.Time(:); v = double(squeeze(r.Data));
elseif isstruct(r) && isfield(r, 'signals')
    v = double(squeeze(r.signals.values));
    if isfield(r, 'time'), t = r.time(:); end
end
v = v(:);
end

function finish(st, why)
stop_timer();
if isappdata(0, 'cnc_sequence'), rmappdata(0, 'cnc_sequence'); end
setappdata(0, 'run_and_save_active', false);
% base workspace back as setup left it (identified k_xxxx_load / tau_xxxx_load)
for mm = {'CNC_pp_obs', 'CNC_pid_ff', 'CNC_LQG'}            % (same designs as Model_*)
    if isfield(st.info.designs, mm{1}), apply_design(st, mm{1}); end
end
files = st.files(~cellfun(@isempty, st.files));
fprintf('\n=== Sequence %s: %d run(s) in %s ===\n', why, numel(files), st.opt.folder);
fid = fopen(fullfile(st.opt.folder, 'sequence_log.txt'), 'a');
if fid > 0
    fprintf(fid, '%s  %s  trajectory %s\n', datestr(now), why, st.traj.nome); %#ok<TNOW1,DATST>
    fprintf(fid, '  %s\n', st.log{:});
    fclose(fid);
end
if st.opt.compare && ~isempty(files)
    compare_controllers(st.opt.folder);
end
end

function stop_timer()
tm = timerfindall('Name', 'cnc_sequence');
if ~isempty(tm)
    stop(tm);
    delete(tm);
end
end

function abort_sequence()
st = getappdata(0, 'cnc_sequence');
if isempty(st)
    fprintf('No sequence running.\n');
    stop_timer();
    return
end
m = st.opt.models{st.i};
if any(strcmp(st.phase, {'running', 'wait_connect'}))
    try, quarc(m, 'stop'); catch, end
end
finish(st, 'aborted');
end

function print_status()
st = getappdata(0, 'cnc_sequence');
if isempty(st), fprintf('No sequence running.\n'); return; end
fprintf('Run %d of %d (%s), phase %s for %.0f s. Folder %s\n', st.i, numel(st.opt.models), ...
        st.opt.models{st.i}, st.phase, toc(st.t0), st.opt.folder);
end

function s = yesno(b)
if b, s = 'yes'; else, s = 'no, already built'; end
end
