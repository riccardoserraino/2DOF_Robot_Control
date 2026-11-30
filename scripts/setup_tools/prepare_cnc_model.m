function rep = prepare_cnc_model(model, traj, opt)
%PREPARE_CNC_MODEL  Checks a bench model (CNC_*.slx) before a run. It does NOT change blocks.
%   rep = prepare_cnc_model(model, traj, opt)
%   Called by setup.m. The blocks are added and wired by hand; this function only CHECKS them
%   and prints what is missing. The only things it sets are run settings, in memory (the
%   .slx file is never saved here):
%     Stop time = trajectory length, External mode buffer = whole run,
%     single simulation output off (To Workspace variables straight to the base workspace).
%
%   CHECKS (warning if not met)
%   1) a From Workspace block with Data = traj_ref ([t x y vx vy ax ay]) exists
%   2) manual switches choosing between a Step and the trajectory are on the trajectory
%   3) rate limiters on the joint references are faster than the joints in the trajectory
%   4) no InitFcn loading multisine_design.mat (it fails if the file is missing)
%
%   opt.slew_margin  rate limiter should be >= slew_margin x fastest joint speed (1.2)
%   rep              text lines (checks and settings)

if nargin < 3, opt = struct(); end
if ~isfield(opt, 'Ts'),          opt.Ts = 0.002;       end
if ~isfield(opt, 'slew_margin'), opt.slew_margin = 1.2; end
rep = {};
load_system(model);

%% 1) From Workspace traj_ref
fw = find_system(model, 'LookUnderMasks', 'all', 'BlockType', 'FromWorkspace');
if ~isempty(fw) && any(strcmp(get_param(fw, 'VariableName'), 'traj_ref'))
    rep{end+1} = 'OK  From Workspace traj_ref found';
else
    rep{end+1} = ['!!  NO From Workspace with Data = traj_ref: the model does not run the ' ...
                  'trajectory of setup. Add it (sample time 0.002, "Holding final value") in ' ...
                  'front of the [x y vx vy ax ay] Demux of the inverse kinematics.'];
    warning('%s: From Workspace traj_ref missing.', model);
end

%% 2) Manual switches Step / trajectory
sw = find_system(model, 'SearchDepth', 1, 'BlockType', 'ManualSwitch');
for k = 1:numel(sw)
    pc  = get_param(sw{k}, 'PortConnectivity');
    pin = pc(arrayfun(@(p) ~isempty(p.SrcBlock), pc));          % the two inputs, in order
    if numel(pin) ~= 2 || any([pin.SrcBlock] < 0), continue; end   % disturbance switch: one input free
    is_step = arrayfun(@(p) p.SrcBlock > 0 && strcmp(get_param(p.SrcBlock, 'BlockType'), 'Step'), pin);
    if sum(is_step) ~= 1, continue; end
    % 'sw' = '1': the upper input (input 1) passes, '0': the lower one (input 2)
    if is_step(1), want = '0'; else, want = '1'; end
    nm = strrep(get_param(sw{k}, 'Name'), newline, ' ');
    if strcmp(get_param(sw{k}, 'sw'), want)
        rep{end+1} = sprintf('OK  switch "%s" on the trajectory', nm); %#ok<AGROW>
    else
        rep{end+1} = sprintf('!!  switch "%s" is on the STEP, not on the trajectory', nm); %#ok<AGROW>
        warning('%s: switch "%s" on the Step.', model, nm);
    end
end

%% 3) Rate limiters of the joint references
rl = find_system(model, 'SearchDepth', 1, 'BlockType', 'RateLimiter');
if ~isempty(rl)
    vmax = joint_speed_max_deg(traj);
    for k = 1:numel(rl)
        up = str2double(get_param(rl{k}, 'RisingSlewLimit'));
        nm = strrep(get_param(rl{k}, 'Name'), newline, ' ');
        if ~isnan(up) && up < opt.slew_margin*vmax
            rep{end+1} = sprintf(['!!  rate limiter "%s" at %g deg/s, the trajectory reaches %.0f ' ...
                                  'deg/s on the joints: it cuts the fast laps (raise it to >= %.0f)'], ...
                                 nm, up, vmax, ceil(opt.slew_margin*vmax/50)*50); %#ok<AGROW>
            warning('%s: rate limiter "%s" slower than the trajectory.', model, nm);
        else
            rep{end+1} = sprintf('OK  rate limiter "%s" (%s deg/s)', nm, get_param(rl{k}, 'RisingSlewLimit')); %#ok<AGROW>
        end
    end
end

%% 4) InitFcn loading the multisine
if contains(get_param(model, 'InitFcn'), 'multisine')
    rep{end+1} = ['!!  the InitFcn loads multisine_design.mat with a relative path: it fails if ' ...
                  'the file is not there (Model Properties > Callbacks > InitFcn)'];
end

%% Run settings (in memory, not saved)
N = ceil(traj.durata/opt.Ts) + 1000;
set_param(model, 'StopTime', sprintf('%.3f', traj.durata));
set_param(model, 'ExtModeTrigDuration', sprintf('%d', N));
if strcmp(get_param(model, 'ReturnWorkspaceOutputs'), 'on')
    set_param(model, 'ReturnWorkspaceOutputs', 'off');
end
rep{end+1} = sprintf(['set (not saved): Stop time %.2f s, External mode buffer %d samples, ' ...
                      'signals straight to the workspace'], traj.durata, N);
end

function v = joint_speed_max_deg(traj)
% fastest joint speed of the trajectory [deg/s] (closed-form inverse kinematics, home branch)
if isfield(traj, 'verifica') && isfield(traj.verifica, 'vel_max')
    v = max(traj.verifica.vel_max)*180/pi;
    return
end
l = 0.127;
x = traj.x;  y = traj.y;
phi = atan2(y, x) - acos(min(hypot(x, y)/(2*l), 1));
th  = atan2(y, x - 2*l) - acos(min(hypot(x - 2*l, y)/(2*l), 1)) - pi/2;
v = max(abs([gradient(phi, traj.Ts); gradient(th, traj.Ts)]))*180/pi;
end
