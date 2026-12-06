function add_test_switches(do_save)
%ADD_TEST_SWITCHES  Adds the test switches to the six models (run once).
%   add_test_switches          modifies the models in memory and saves them
%   add_test_switches(false)   modifies them in memory only (to check)
%
%   ff_on        multiplies every feedforward gain (1 = on, 0 = off)
%   fc_on        multiplies the Coulomb compensation Vc_xxxx*tanh(dphi_ref/w_eps), added to the
%                feedforward of every controller (it was only in Model_pid_ff, Model_pp_obs)
%   d_amp_xxxx   input disturbance [V], a step at t = d_time added to the voltage of the motor
%                after the controller saturation, logged as d_xxxx (0 = no disturbance)
%   Default values in parameters.m. Running it again changes nothing.
%
%   Same settings in every model:
%   - Model_LQG: its motor models are replaced by the ones of Model_pid_ff (plant k/tau_plant +
%     Coulomb friction) with a Transport Delay Td_xxxx in front, as in the other two Model_*.
%   - PID models: the rate limiters on the joint references go from 100 deg/s (it cut the fast
%     laps of prova_finale, 147 deg/s) to 5730 deg/s = 100 rad/s, the value of the LQG ones.
%   Needs QUARC and Simscape Multibody installed (the models must load without warnings).

if nargin < 1, do_save = true; end
root   = fileparts(fileparts(fileparts(mfilename('fullpath'))));
models = {'Model_pid_ff', 'Model_pp_obs', 'Model_LQG', 'CNC_pid_ff', 'CNC_pp_obs', 'CNC_LQG'};
mot    = {'3165', '3166'};
load_system(fullfile(root, 'slx', 'Model_pid_ff.slx'));      % source of the copied blocks

for i = 1:numel(models)
    m = models{i};
    load_system(fullfile(root, 'slx', [m '.slx']));
    fprintf('\n=== %s ===\n', m);

    % 0) Model_LQG: same plant as the other simulation models (before the disturbance!)
    if strcmp(m, 'Model_LQG')
        for k = 1:2
            b = [m '/motor model ' mot{k}];
            if ~isempty(find_system(b, 'SearchDepth', 1, 'Name', 'MATLAB Function')), continue; end
            replace_motor(m, b, ['Model_pid_ff/motor model ' mot{k}], ...
                          ['Model_pid_ff/PID+FF ' mot{k} '/Transport Delay'], ['Td_' mot{k}]);
            fprintf('  plant : %s = Model_pid_ff (k/tau_plant, Coulomb) + delay Td_%s\n', clean(b), mot{k});
        end
    end

    % 1) ff_on in front of every feedforward gain (the gains that use k_xxxx_load)
    g = find_system(m, 'LookUnderMasks', 'all', 'BlockType', 'Gain');
    for j = 1:numel(g)
        v = get_param(g{j}, 'Gain');
        if ~isempty(regexp(v, 'k_316\d_load', 'once')) && ~contains(v, 'ff_on')
            set_param(g{j}, 'Gain', ['ff_on*(' v ')']);
            fprintf('  ff_on : %s\n', clean(g{j}));
        end
    end

    % 2) Coulomb compensation x fc_on in every controller
    for k = 1:2
        c = find_system(m, 'SearchDepth', 1, 'BlockType', 'SubSystem');
        c = c(endsWith(c, mot{k}) & (contains(c, 'PID+FF') | contains(c, 'pp + luenberg') | contains(c, 'LQG')));
        c = c{1};
        if ~isempty(find_system(c, 'SearchDepth', 1, 'Name', 'Gain fc_on')), continue; end
        f = find_system(c, 'SearchDepth', 1, 'Name', 'MATLAB Function');
        if isempty(f)                                    % not there: copied from Model_pid_ff
            add_coulomb(c, ['Model_pid_ff/PID+FF ' mot{k} '/MATLAB Function']);
            fprintf('  fc_on : Coulomb compensation added in %s\n', clean(c));
        else                                             % already there (Model_*): only fc_on
            insert_gain(c, f{1}, 'Gain fc_on', 'fc_on');
            fprintf('  fc_on : %s\n', clean(c));
        end
    end

    % 2b) rate limiters on the joint references (PID models): 100 deg/s -> 100 rad/s
    rl = find_system(m, 'SearchDepth', 1, 'BlockType', 'RateLimiter');
    for j = 1:numel(rl)
        if ~strcmp(get_param(rl{j}, 'RisingSlewLimit'), '5730')
            set_param(rl{j}, 'RisingSlewLimit', '5730', 'FallingSlewLimit', '-5730');
            fprintf('  rate limiter %s: 5730 deg/s\n', clean(rl{j}));
        end
    end

    % 3) input disturbance d_xxxx
    if any(strcmp(m, {'Model_pid_ff', 'Model_pp_obs'}))
        % existing Step -> Manual Switch -> Sum -> motor model: Step driven by variables,
        % switch fixed on the Step (d_amp = 0 switches it off)
        for k = 1:2
            sw = src_of([m '/motor model ' mot{k}], 1);          % Sum in front of the motor
            sw = src_of(sw, 2);                                  % Manual Switch
            st = src_of(sw, 1);                                  % Step
            set_param(st, 'Time', 'd_time', 'Before', '0', 'After', ['d_amp_' mot{k}]);
            set_param(sw, 'sw', '1');
            fprintf('  d_%s  : %s -> d_amp_%s\n', mot{k}, clean(st), mot{k});
        end
    else
        if startsWith(m, 'CNC_')
            dst = {[m '/Motors Commands'], [m '/Motors Commands']};  port = [1 2];
        else
            dst = {[m '/motor model 3165'], [m '/motor model 3166']};  port = [1 1];
        end
        tw = find_system(m, 'SearchDepth', 1, 'BlockType', 'ToWorkspace');   % template
        for k = 1:2
            if getSimulinkBlockHandle([m '/Sum d_' mot{k}]) > 0, continue; end
            insert_disturbance(m, dst{k}, port(k), mot{k}, tw{1});
            fprintf('  d_%s  : added in front of %s port %d\n', mot{k}, clean(dst{k}), port(k));
        end
    end

    if do_save
        save_system(m);
        fprintf('  saved\n');
    end
end
end

%% ----------------------------------------------------------------------------------------
function insert_gain(sys, blk, name, value)
% blk -> [Gain value] -> everything blk was feeding
op  = get_param(blk, 'PortHandles');  op = op.Outport(1);
ln  = get_param(op, 'Line');
dst = get_param(ln, 'DstPortHandle');
delete_line(ln);
pos = get_param(blk, 'Position');
gb  = add_block('simulink/Math Operations/Gain', [sys '/' name], 'Gain', value, ...
                'Position', [pos(3)+15, pos(2), pos(3)+45, pos(2)+30]);
gp  = get_param(gb, 'PortHandles');
add_line(sys, op, gp.Inport(1), 'autorouting', 'on');
for d = dst(:)', add_line(sys, gp.Outport(1), d, 'autorouting', 'on'); end
end

function add_coulomb(c, mf_template)
% reference velocity (input of the velocity feedforward gain) -> [Coulomb] -> [fc_on] -> a new
% input of the sum that the velocity feedforward goes to, with the same sign as that term
g  = find_system(c, 'SearchDepth', 1, 'BlockType', 'Gain');
gv = g(~cellfun(@isempty, regexp(get_param(g, 'Gain'), 'k_316\d_load', 'once')) ...
       & ~contains(get_param(g, 'Gain'), 'tau'));           % gain 1/k on the velocity
gv = gv{1};
gp  = get_param(gv, 'PortHandles');
src = get_param(get_param(gp.Inport(1), 'Line'), 'SrcPortHandle');
dst = get_param(get_param(gp.Outport(1), 'Line'), 'DstPortHandle');  dst = dst(1);
sb  = get_param(dst, 'Parent');                             % the sum
sg  = strrep(get_param(sb, 'Inputs'), '|', '');
neg = ~isempty(regexp(get_param(gv, 'Gain'), '^(ff_on\*\()?-', 'once'));
if xor(neg, sg(get_param(dst, 'PortNumber')) == '-'), s = '-'; else, s = '+'; end
set_param(sb, 'Inputs', [get_param(sb, 'Inputs') s]);
pos = get_param(gv, 'Position');
mf = add_block(mf_template, [c '/MATLAB Function'], 'Position', [pos(1), pos(4)+40, pos(1)+90, pos(4)+80]);
gb = add_block('simulink/Math Operations/Gain', [c '/Gain fc_on'], 'Gain', 'fc_on', ...
               'Position', [pos(1)+120, pos(4)+45, pos(1)+150, pos(4)+75]);
mp = get_param(mf, 'PortHandles');  bp = get_param(gb, 'PortHandles');  sp = get_param(sb, 'PortHandles');
add_line(c, src, mp.Inport(1), 'autorouting', 'on');
add_line(c, mp.Outport(1), bp.Inport(1), 'autorouting', 'on');
add_line(c, bp.Outport(1), sp.Inport(end), 'autorouting', 'on');
end

function insert_disturbance(m, dst, port, mt, tw_template)
% source -> [Sum] -> dst(port), with Step(d_time, d_amp_mt) on the second input, logged as d_mt
ph  = get_param(dst, 'PortHandles');
ln  = get_param(ph.Inport(port), 'Line');
src = get_param(ln, 'SrcPortHandle');
delete_line(ln);
pos = get_param(dst, 'Position');
y0  = pos(4) + 60 + 110*(str2double(mt) - 3165);              % below the destination block
x0  = pos(1) - 260;
sb = add_block('simulink/Math Operations/Sum', [m '/Sum d_' mt], 'Inputs', '++', ...
               'Position', [x0+150, y0, x0+180, y0+30]);
st = add_block('simulink/Sources/Step', [m '/Step d_' mt], 'Time', 'd_time', ...
               'Before', '0', 'After', ['d_amp_' mt], 'Position', [x0, y0+45, x0+40, y0+75]);
tw = add_block(tw_template, [m '/To Workspace d_' mt], 'VariableName', ['d_' mt], ...
               'Position', [x0+80, y0+90, x0+160, y0+115]);
sp = get_param(sb, 'PortHandles');  tp = get_param(st, 'PortHandles');  wp = get_param(tw, 'PortHandles');
add_line(m, src, sp.Inport(1), 'autorouting', 'on');
add_line(m, tp.Outport(1), sp.Inport(2), 'autorouting', 'on');
add_line(m, tp.Outport(1), wp.Inport(1), 'autorouting', 'on');
add_line(m, sp.Outport(1), ph.Inport(port), 'autorouting', 'on');
end

function replace_motor(m, b, new_motor, delay_template, Td)
% b is replaced by a copy of new_motor; source -> [Transport Delay Td] -> b -> same destinations
ph   = get_param(b, 'PortHandles');
lin  = get_param(ph.Inport(1), 'Line');   src = get_param(lin,  'SrcPortHandle');
lout = get_param(ph.Outport(1), 'Line');  dst = get_param(lout, 'DstPortHandle');
delete_line(lin);  delete_line(lout);
pos = get_param(b, 'Position');
delete_block(b);
add_block(new_motor, b, 'Position', pos);
db  = add_block(delay_template, [b ' delay'], 'DelayTime', Td, ...
                'Position', [pos(1)-70, pos(2), pos(1)-30, pos(2)+30]);
np = get_param(b, 'PortHandles');  dp = get_param(db, 'PortHandles');
add_line(m, src, dp.Inport(1), 'autorouting', 'on');
add_line(m, dp.Outport(1), np.Inport(1), 'autorouting', 'on');
for d = dst(:)', add_line(m, np.Outport(1), d, 'autorouting', 'on'); end
end

function s = src_of(blk, port)
pc = get_param(blk, 'PortConnectivity');
s  = getfullname(pc(port).SrcBlock);
end

function s = clean(p)
s = strrep(p, newline, ' ');
end
