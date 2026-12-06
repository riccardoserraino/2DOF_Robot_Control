function update_cnc_models(models, do_save)
% UPDATE_CNC_MODELS  Same changes as in the Model_* (commits of 2026-12-06) on the bench models.
% Run ONCE on the lab PC (QUARC installed), then commit the CNC_*.slx and delete this file.
%   PP:  feedforward gains on k/tau_load with ff_on, Taylor lead removed, friction_comp with
%        fc_on instead of the Stribeck feedforward, path from traj_ref (From Workspace)
%   all: feedforward lead T_ff (add_ff_lead)
if nargin < 1 || isempty(models), models = {'CNC_pid_ff', 'CNC_pp_obs', 'CNC_LQG'}; end
if nargin < 2, do_save = true; end   % false: changes in memory only (check)
for m = models
    load_system(m{1});
    pp_blocks(m{1});
    add_ff_lead(m{1});
    if do_save, save_system(m{1}); end
end
end

function pp_blocks(m)
g = find_system(m, 'LookUnderMasks', 'all', 'BlockType', 'Gain');
for i = 1:numel(g)                                    % feedforward gains on the model
    v = get_param(g{i}, 'Gain');
    w = regexprep(v, '^-\(1/k_(\d+)_plant\)\*tau_\1_plant$', 'ff_on*(-(1/k_$1_load)*tau_$1_load)');
    w = regexprep(w, '^-\(1/k_(\d+)_plant\)$', 'ff_on*(-(1/k_$1_load))');
    if ~strcmp(v, w), set_param(g{i}, 'Gain', w); end
end
fl = find_system(m, 'LookUnderMasks', 'all', 'Regexp', 'on', 'Name', '^FF lead \d+');
for i = 1:numel(fl)                                   % Taylor lead: FF lead gain + speed ahead sum
    sys = get_param(fl{i}, 'Parent');
    lh = get_param(fl{i}, 'LineHandles');  sa = getfullname(get_param(lh.Outport, 'DstBlockHandle'));   % speed ahead sum
    delete_line(lh.Inport);  delete_line(lh.Outport);  delete_block(fl{i});
    bypass(sa);
    a = find_system(sys, 'FindAll', 'on', 'Type', 'annotation');
    for k = 1:numel(a), if contains(get_param(a(k), 'Text'), 'make_fflead'), delete(a(k)); end, end
end
c = sfroot().find('-isa', 'Stateflow.EMChart');
for i = 1:numel(c)
    if ~startsWith(c(i).Path, [m '/']), continue, end
    if contains(c(i).Script, 'function y = friction_ff_'), friction_comp(c(i)); end
    if contains(c(i).Script, 'traj_select(') && strcmp(get_param(c(i).Path, 'Parent'), m), from_workspace(c(i).Path); end
end
end

function friction_comp(c)
% Stribeck feedforward -> compensator of the PID, then a Gain fc_on before its destinations
n = regexp(c.Script, 'friction_ff_(\d+)', 'tokens', 'once');  n = n{1};
b = c.Path;  ph = get_param(b, 'PortHandles');
for k = 2:numel(ph.Inport)                           % a_ref input: its From is removed
    ln = get_param(ph.Inport(k), 'Line');  s = get_param(ln, 'SrcBlockHandle');
    delete_line(ln);  if isempty(get_param(get_param(s, 'PortHandles').Outport, 'Line')) || get_param(get_param(s, 'PortHandles').Outport, 'Line') == -1, delete_block(s); end
end
c.Script = sprintf(['function y = friction_comp(w_ref, Vc_%s_ff, w_eps, bv_%s)\n' ...
    '%% Friction compensator (parameters.m, section 7): Coulomb friction minus the viscous part\n' ...
    '%% already given by the linear feedforward. y enters Add with a MINUS: u_comp = -y.\n' ...
    'y = Vc_%s_ff*tanh(w_ref/w_eps) - bv_%s*w_ref;\n'], n, n, n, n);
for v = {['Vc_' n '_ff'], 'w_eps', ['bv_' n]}, d = c.find('-isa', 'Stateflow.Data', 'Name', v{1}); d.Scope = 'Parameter'; end
sys = get_param(b, 'Parent');  ph = get_param(b, 'PortHandles');  ln = get_param(ph.Outport, 'Line');
dst = get_param(ln, 'DstPortHandle');  delete_line(ln);  p = get_param(b, 'Position');
g = add_block('simulink/Math Operations/Gain', [sys '/Gain fc_on'], 'Gain', 'fc_on', 'Position', [p(3)+30 p(2)+10 p(3)+60 p(2)+40]);
add_line(sys, ph.Outport, get_param(g, 'PortHandles').Inport);
for k = 1:numel(dst), add_line(sys, get_param(g, 'PortHandles').Outport, dst(k), 'autorouting', 'on'); end
end

function from_workspace(b)
% path block (Clock + traj_id -> traj_select) -> From Workspace traj_ref + Demux
m = get_param(b, 'Parent');  p = get_param(b, 'Position');  ph = get_param(b, 'PortHandles');
f = add_block('simulink/Sources/From Workspace', [m '/traj_ref'], 'VariableName', 'traj_ref', 'SampleTime', '0.002', ...
              'OutputAfterFinalValue', 'Holding final value', 'Position', [p(1)-170 p(2)+20 p(1)-90 p(2)+50]);
d = add_block('simulink/Signal Routing/Demux', [m '/Demux traj'], 'Outputs', '6', 'Position', [p(1)+20 p(2) p(1)+25 p(4)]);
add_line(m, get_param(f, 'PortHandles').Outport, get_param(d, 'PortHandles').Inport);
q = get_param(d, 'PortHandles');
for k = 1:6
    ln = get_param(ph.Outport(k), 'Line');  dst = get_param(ln, 'DstPortHandle');  delete_line(ln);
    for j = 1:numel(dst), add_line(m, q.Outport(k), dst(j), 'autorouting', 'on'); end
end
lh = get_param(b, 'LineHandles');
for k = 1:numel(lh.Inport), s = get_param(lh.Inport(k), 'SrcBlockHandle');  delete_line(lh.Inport(k));  delete_block(s); end
delete_block(b);
end

function bypass(b)
% remove block b (first input used) and connect that input to its destinations
sys = get_param(b, 'Parent');  ph = get_param(b, 'PortHandles');
src = get_param(get_param(ph.Inport(1), 'Line'), 'SrcPortHandle');
dst = get_param(get_param(ph.Outport, 'Line'), 'DstPortHandle');
delete_line(get_param(ph.Inport(1), 'Line'));  delete_line(get_param(ph.Outport, 'Line'));  delete_block(b);
for k = 1:numel(dst), add_line(sys, src, dst(k), 'autorouting', 'on'); end
end
