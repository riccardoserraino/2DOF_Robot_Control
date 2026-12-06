function add_ff_lead(m)
% ADD_FF_LEAD  Feedforward and friction compensator read the reference T_ff seconds ahead.
% A second From Workspace (traj_ref shifted by T_ff) and a second inverse kinematics, below
% the original ones, write dphi_ff, ddphi_ff, dtheta_ff, ddtheta_ff. Only the feedforward
% gains (with ff_on) and the friction functions read them; the feedback keeps the reference
% at time t. T_ff = 0 gives the old model.   add_ff_lead('Model_pid_ff'); save_system(...)
load_system(m);
if ~isempty(find_system(m, 'SearchDepth', 1, 'Name', 'IK ff lead')), disp([m ': already done']); return, end
tags = {'dphi', 'dtheta', 'ddphi', 'ddtheta'};

% original chain: From Workspace traj_ref -> Demux -> inverse kinematics -> Goto tags
g  = find_system(m, 'SearchDepth', 1, 'BlockType', 'Goto', 'GotoTag', 'dphi');
ik = getfullname(get_param(get_param(g{1}, 'LineHandles').Inport, 'SrcBlockHandle'));
dm = getfullname(get_param(get_param(ik, 'LineHandles').Inport(1), 'SrcBlockHandle'));
fw = getfullname(get_param(get_param(dm, 'LineHandles').Inport(1), 'SrcBlockHandle'));
G  = cellfun(@(t) find_system(m, 'SearchDepth', 1, 'BlockType', 'Goto', 'GotoTag', t), tags);
P  = cell2mat(cellfun(@(b) get_param(b, 'Position'), [{fw, dm, ik}, G], 'uni', 0)');
dy = max(P(:,4)) - min(P(:,2)) + 80;                        % copy below the original chain
sh = @(b) get_param(b, 'Position') + [0 dy 0 dy];

add_block(fw, [m '/traj ff lead'], 'Position', sh(fw), 'VariableName', '[traj_ref(:,1) - T_ff, traj_ref(:,2:end)]');
add_block(dm, [m '/Demux ff lead'], 'Position', sh(dm));
add_block(ik, [m '/IK ff lead'],    'Position', sh(ik));
add_line(m, 'traj ff lead/1', 'Demux ff lead/1', 'autorouting', 'on');
for j = 1:numel(get_param(dm, 'PortHandles').Outport)
    add_line(m, sprintf('Demux ff lead/%d', j), sprintf('IK ff lead/%d', j), 'autorouting', 'on');
end
ph = get_param([m '/IK ff lead'], 'PortHandles'); used = false(1, numel(ph.Outport));
for i = 1:numel(tags)
    k = get_param(get_param(get_param(G{i}, 'LineHandles').Inport, 'SrcPortHandle'), 'PortNumber');
    add_block(G{i}, [m '/Goto ' tags{i} '_ff'], 'GotoTag', [tags{i} '_ff'], 'ShowName', 'off', 'Position', sh(G{i}));
    add_line(m, sprintf('IK ff lead/%d', k), ['Goto ' tags{i} '_ff/1'], 'autorouting', 'on');
    used(k) = true;
end
xg = max(P(4:end, 3)) + 60;                              % right of the Goto blocks
for k = find(~used)                                       % angles of the lead IK: not used
    p = get_param(ph.Outport(k), 'Position');
    add_block('simulink/Sinks/Terminator', sprintf('%s/Term ff lead %d', m, k), 'ShowName', 'off', 'Position', [xg p(2)-7+dy*0 xg+14 p(2)+7]);
    add_line(m, sprintf('IK ff lead/%d', k), sprintf('Term ff lead %d/1', k));
end

% feedforward uses of every From <tag> move to <tag>_ff
for i = 1:numel(tags)
    f = find_system(m, 'LookUnderMasks', 'all', 'BlockType', 'From', 'GotoTag', tags{i});
    for j = 1:numel(f), rewire(f{j}, [tags{i} '_ff']); end
end
fprintf('%s: feedforward ahead by T_ff\n', m);
end

function rewire(src, tag)
% FF destinations of src get their own From <tag>; subsystems are followed inside
sys = get_param(src, 'Parent');
dp  = get_param(get_param(get_param(src, 'PortHandles').Outport, 'Line'), 'DstPortHandle');
for j = 1:numel(dp)
    b = get_param(dp(j), 'Parent');
    if is_ff(b)
        q = get_param(dp(j), 'Position');
        nb = add_block('simulink/Signal Routing/From', [sys '/From ' tag], 'MakeNameUnique', 'on', ...
                       'GotoTag', tag, 'ShowName', 'off', 'Position', [q(1)-120 q(2)-10 q(1)-50 q(2)+10]);
        delete_line(sys, get_param(src, 'PortHandles').Outport, dp(j));
        add_line(sys, get_param(nb, 'PortHandles').Outport, dp(j));
    elseif strcmp(get_param(b, 'BlockType'), 'SubSystem')
        in = find_system(b, 'SearchDepth', 1, 'BlockType', 'Inport', 'Port', num2str(get_param(dp(j), 'PortNumber')));
        rewire(in{1}, tag);
    end
end
% a From left without destinations is removed
ln = get_param(get_param(src, 'PortHandles').Outport, 'Line');
if strcmp(get_param(src, 'BlockType'), 'From') && (ln == -1 || all(get_param(ln, 'DstPortHandle') == -1))
    if ln ~= -1, delete_line(ln); end
    delete_block(src);
end
end

function y = is_ff(b)
% feedforward gain (contains ff_on) or friction function of the feedforward
y = false;
if strcmp(get_param(b, 'BlockType'), 'Gain')
    y = contains(get_param(b, 'Gain'), 'ff_on');
elseif strcmp(get_param(b, 'BlockType'), 'SubSystem')
    c = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', getfullname(b));
    y = ~isempty(c) && ~isempty(regexp(c.Script, 'friction_(comp|ff)', 'once'));
end
end
