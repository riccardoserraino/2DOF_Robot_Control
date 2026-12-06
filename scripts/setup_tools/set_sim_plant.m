function set_sim_plant(models)
% SET_SIM_PLANT  Same simulated motor in every Model_*: input -> ZOH (Ts_ctrl, the DAC hold)
% -> motor -> Transport Delay Td_xxxx -> ZOH (Ts_ctrl, encoder read) -> quantizer. Delays elsewhere are removed.
%   set_sim_plant({'Model_pid_ff','Model_pp_obs','Model_LQG','Model_MPC'}); then save_system
for m = models
    load_system(m{1});
    mot = find_system(m{1}, 'SearchDepth', 1, 'Regexp', 'on', 'BlockType', 'SubSystem', 'Name', '^motor model \d+$');
    td  = find_system(m{1}, 'LookUnderMasks', 'all', 'BlockType', 'TransportDelay');
    for i = 1:numel(td), bypass(td{i}); end                    % old delays (controller or top level)
    for i = 1:numel(mot)
        n = regexp(mot{i}, '\d+$', 'match', 'once');
        z = find_system(mot{i}, 'SearchDepth', 1, 'BlockType', 'ZeroOrderHold');
        set_param(z{1}, 'SampleTime', 'Ts_ctrl');               % encoder read every Ts_ctrl
        g = find_system(mot{i}, 'SearchDepth', 1, 'BlockType', 'Gain');
        insert_after(g{1}, 'simulink/Continuous/Transport Delay', [mot{i} '/Delay'], {'DelayTime', ['Td_' n]});
        in = find_system(mot{i}, 'SearchDepth', 1, 'BlockType', 'Inport');
        insert_after(in{1}, 'simulink/Discrete/Zero-Order Hold', [mot{i} '/ZOH (DAC)'], {'SampleTime', 'Ts_ctrl'});
    end
    fprintf('%s: %d motors, %d old delays removed\n', m{1}, numel(mot), numel(td));
end
end

function bypass(b)
% remove block b and connect its source to its destinations
sys = get_param(b, 'Parent'); ph = get_param(b, 'PortHandles');
src = get_param(get_param(ph.Inport, 'Line'), 'SrcPortHandle');
dst = get_param(get_param(ph.Outport, 'Line'), 'DstPortHandle');
delete_line(get_param(ph.Inport, 'Line')); delete_line(get_param(ph.Outport, 'Line')); delete_block(b);
for k = 1:numel(dst), add_line(sys, src, dst(k), 'autorouting', 'on'); end
end

function swap(b, lib, name, prm, p)
% replace block b (1 in, 1 out) with a new block of type lib
sys = get_param(b, 'Parent'); ph = get_param(b, 'PortHandles');
src = get_param(get_param(ph.Inport, 'Line'), 'SrcPortHandle');
dst = get_param(get_param(ph.Outport, 'Line'), 'DstPortHandle');
delete_line(get_param(ph.Inport, 'Line')); delete_line(get_param(ph.Outport, 'Line')); delete_block(b);
nb = add_block(lib, name, 'Position', p, prm{:}); q = get_param(nb, 'PortHandles');
add_line(sys, src, q.Inport, 'autorouting', 'on');
for k = 1:numel(dst), add_line(sys, q.Outport, dst(k), 'autorouting', 'on'); end
end

function insert_after(b, lib, name, prm)
% put a new block (1 in, 1 out) between block b and its destinations
sys = get_param(b, 'Parent'); ph = get_param(b, 'PortHandles'); ln = get_param(ph.Outport, 'Line');
dst = get_param(ln, 'DstPortHandle'); p = get_param(b, 'Position');
delete_line(ln);
nb = add_block(lib, name, 'Position', p + [60 -5 70 5], prm{:}); q = get_param(nb, 'PortHandles');
add_line(sys, ph.Outport, q.Inport, 'autorouting', 'on');
for k = 1:numel(dst), add_line(sys, q.Outport, dst(k), 'autorouting', 'on'); end
end
