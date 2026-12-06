function add_ff_lead(m)
% ADD_FF_LEAD  Feedforward and friction compensator read the reference T_ff seconds ahead.
% Adds a second From Workspace (traj_ref shifted by T_ff) and a second inverse kinematics,
% whose speeds/accelerations go to Goto tags dphi_ff, ddphi_ff, dtheta_ff, ddtheta_ff.
% Only the feedforward gains (with ff_on) and the friction_comp functions are moved to
% them; the references used by the feedback stay at time t. T_ff = 0 gives the old model.
%   add_ff_lead('Model_pid_ff'); save_system('Model_pid_ff')
load_system(m);
if ~isempty(find_system(m, 'SearchDepth', 1, 'Name', 'IK ff lead')), disp([m ': already done']); return, end
tags = {'dphi', 'dtheta', 'ddphi', 'ddtheta'};

% inverse kinematics of the model (source of the Goto 'dphi') and its input
g  = find_system(m, 'SearchDepth', 1, 'BlockType', 'Goto', 'GotoTag', 'dphi');
lh = get_param(g{1}, 'LineHandles');
ik = getfullname(get_param(lh.Inport, 'SrcBlockHandle'));
lh = get_param(ik, 'LineHandles');
dm = getfullname(get_param(lh.Inport(1), 'SrcBlockHandle'));
fw = find_system(m, 'SearchDepth', 1, 'BlockType', 'FromWorkspace', 'VariableName', 'traj_ref');

% copies: traj_ref ahead -> demux -> IK, below the original ones
p = get_param(fw{1}, 'Position'); dy = 400;
add_block(fw{1}, [m '/traj ff lead'], 'Position', p + [0 dy 0 dy], ...
          'VariableName', '[traj_ref(:,1) - T_ff, traj_ref(:,2:end)]');
add_block(dm, [m '/Demux ff lead'], 'Position', get_param(dm, 'Position') + [0 dy 0 dy]);
add_block(ik, [m '/IK ff lead'], 'Position', get_param(ik, 'Position') + [0 dy 0 dy]);
add_line(m, 'traj ff lead/1', 'Demux ff lead/1', 'autorouting', 'on');
n = numel(get_param(dm, 'PortHandles').Outport);
for j = 1:n, add_line(m, sprintf('Demux ff lead/%d', j), sprintf('IK ff lead/%d', j), 'autorouting', 'on'); end

% Goto *_ff on the same output ports that feed the original Goto tags
ph = get_param(ik, 'PortHandles'); used = false(1, numel(ph.Outport));
for t = tags
    g  = find_system(m, 'SearchDepth', 1, 'BlockType', 'Goto', 'GotoTag', t{1});
    lh = get_param(g{1}, 'LineHandles');
    k  = get_param(get_param(lh.Inport, 'SrcPortHandle'), 'PortNumber');
    nb = [m '/Goto ' t{1} '_ff'];
    add_block(g{1}, nb, 'GotoTag', [t{1} '_ff'], 'Position', get_param(g{1}, 'Position') + [0 dy 0 dy]);
    add_line(m, sprintf('IK ff lead/%d', k), ['Goto ' t{1} '_ff/1'], 'autorouting', 'on');
    used(k) = true;
end
for k = find(~used)
    b = sprintf('%s/Term ff lead %d', m, k);
    q = get_param([m '/IK ff lead'], 'Position');
    add_block('simulink/Sinks/Terminator', b, 'Position', [q(3)+40, q(2)+25*k, q(3)+55, q(2)+25*k+15]);
    add_line(m, sprintf('IK ff lead/%d', k), sprintf('Term ff lead %d/1', k), 'autorouting', 'on');
end

% move the feedforward uses of every From <tag> to <tag>_ff
for t = tags
    f = find_system(m, 'LookUnderMasks', 'all', 'BlockType', 'From', 'GotoTag', t{1});
    for i = 1:numel(f), rewire(f{i}, [t{1} '_ff']); end
end
fprintf('%s: feedforward ahead by T_ff (set T_ff in parameters.m)\n', m);
end

function rewire(src, tag)
% FF destinations of the output of src get a From <tag>; subsystems are followed inside
sys = get_param(src, 'Parent');
ln  = get_param(get_param(src, 'PortHandles').Outport, 'Line');
dp  = get_param(ln, 'DstPortHandle');
for j = 1:numel(dp)
    b = get_param(dp(j), 'Parent'); k = get_param(dp(j), 'PortNumber');
    if is_ff(b)
        nb = [sys '/From ' tag ' ' num2str(round(rand*1e6))];
        add_block('simulink/Signal Routing/From', nb, 'GotoTag', tag, ...
                  'Position', get_param(b, 'Position') - [80 0 80 0] + [0 0 -10 0]);
        delete_line(sys, [get_param(src, 'Name') '/1'], [get_param(b, 'Name') '/' num2str(k)]);
        add_line(sys, [get_param(nb, 'Name') '/1'], [get_param(b, 'Name') '/' num2str(k)], 'autorouting', 'on');
    elseif strcmp(get_param(b, 'BlockType'), 'SubSystem') && ~is_ff(b)
        in = find_system(b, 'SearchDepth', 1, 'BlockType', 'Inport', 'Port', num2str(k));
        rewire(in{1}, tag);
    end
end
% a From left without destinations is removed
if strcmp(get_param(src, 'BlockType'), 'From')
    ln = get_param(get_param(src, 'PortHandles').Outport, 'Line');
    if ln == -1 || all(get_param(ln, 'DstPortHandle') == -1)
        if ln ~= -1, delete_line(ln); end
        delete_block(src);
    end
end
end

function y = is_ff(b)
% feedforward gain (contains ff_on) or friction compensator (friction_comp)
y = false;
if strcmp(get_param(b, 'BlockType'), 'Gain')
    y = contains(get_param(b, 'Gain'), 'ff_on');
elseif strcmp(get_param(b, 'BlockType'), 'SubSystem')
    c = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', getfullname(b));
    y = ~isempty(c) && contains(c.Script, 'friction_comp');
end
end
