function add_friction_ff(mdl)
%ADD_FRICTION_FF  Adds the friction feedforward to Model_MPC.slx or CNC_MPC.slx.
%   add_friction_ff('Model_MPC')     add_friction_ff('CNC_MPC')
%   Run prepare_mpc first (REF_qd, ff, sgn, Ts must be in the workspace).
%
%   Before:  MPC -> Saturation -> motors,              Saturation -> Unit Delay -> u_prev
%   After:   MPC + u_ff -> Saturation -> motors,      (Saturation - u_ff) -> Unit Delay -> u_prev
%   so the Kalman filter and the MPC see only the part of the voltage that is NOT used
%   against friction, and the disturbance estimate does not compensate it a second time.
%   Also: logging of u_ff (uff_3165, uff_3166) and, in Model_MPC only, static friction
%   (Stribeck) in the simulated plant (Vs_3165, Vs_3166, ws_plant from parameters.m).

here = fileparts(mfilename('fullpath'));
open_system(fullfile(here, '..', '..', 'slx', [mdl '.slx']));
ffb = [mdl '/Friction FF'];
if getSimulinkBlockHandle(ffb) ~= -1
    fprintf('%s: friction feedforward already present, nothing to do.\n', mdl);  return
end
mpc = [mdl '/MATLAB Function1'];          % MPC block (mpc_step)
clk = [mdl '/Digital Clock'];
P   = @(b) get_param(b, 'PortHandles');

%% 1. Find the Saturation after the MPC and the Unit Delay after the Saturation
lMPC = get_param(P(mpc).Outport(1), 'Line');
satPort = [];  otherMPC = [];
for p = get_param(lMPC, 'DstPortHandle')'
    if strcmp(get_param(get_param(p, 'Parent'), 'BlockType'), 'Saturate')
        satPort = p;  sat = get_param(p, 'Parent');
    else
        otherMPC(end+1) = p; %#ok<AGROW>
    end
end
assert(~isempty(satPort), 'Saturation after the MPC block not found.');
lSat = get_param(P(sat).Outport(1), 'Line');
udPort = [];  otherSat = [];
for p = get_param(lSat, 'DstPortHandle')'
    if strcmp(get_param(get_param(p, 'Parent'), 'BlockType'), 'UnitDelay')
        udPort = p;
    else
        otherSat(end+1) = p; %#ok<AGROW>
    end
end
assert(~isempty(udPort), 'Unit Delay after the Saturation not found.');
delete_line(lMPC);  delete_line(lSat);

%% 2. New blocks
pm = get_param(mpc, 'Position');  ps = get_param(sat, 'Position');
add_block('simulink/User-Defined Functions/MATLAB Function', ffb, 'Position', pm + [0 130 0 130]);
ch = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', ffb);
ch.Script = sprintf(['function u_ff = fcn(t, REF_qd, ff, sgn, Ts)\n' ...
                     '%% Friction feedforward from the reference speed (scripts/mpc/friction_ff.m)\n' ...
                     'u_ff = friction_ff(t, REF_qd, ff, sgn, Ts);\nend\n']);
for nm = {'REF_qd', 'ff', 'sgn', 'Ts'}
    d = ch.find('-isa', 'Stateflow.Data', 'Name', nm{1});  d.Scope = 'Parameter';
end
add  = [mdl '/Add FF'];
sub  = [mdl '/Remove FF'];
add_block('simulink/Math Operations/Sum', add, 'Inputs', '++', ...
          'Position', [ps(1)-60, ps(2), ps(1)-30, ps(4)]);
add_block('simulink/Math Operations/Sum', sub, 'Inputs', '+-', ...
          'Position', [ps(3)+40, ps(2)+70, ps(3)+70, ps(4)+70]);

%% 3. Wiring
ar = {'autorouting', 'on'};
add_line(mdl, P(mpc).Outport(1), P(add).Inport(1), ar{:});          % MPC   -> Add FF
for p = otherMPC, add_line(mdl, P(mpc).Outport(1), p, ar{:}); end   % MPC   -> u_* logging (unchanged)
add_line(mdl, P(ffb).Outport(1), P(add).Inport(2), ar{:});          % u_ff  -> Add FF
add_line(mdl, P(add).Outport(1), satPort, ar{:});                   % Add   -> Saturation
for p = otherSat, add_line(mdl, P(sat).Outport(1), p, ar{:}); end   % Sat   -> motors / usat (unchanged)
add_line(mdl, P(sat).Outport(1), P(sub).Inport(1), ar{:});          % Sat   -> Remove FF (+)
add_line(mdl, P(ffb).Outport(1), P(sub).Inport(2), ar{:});          % u_ff  -> Remove FF (-)
add_line(mdl, P(sub).Outport(1), udPort, ar{:});                    % Remove FF -> Unit Delay
add_line(mdl, P(clk).Outport(1), P(ffb).Inport(1), ar{:});          % clock -> Friction FF

%% 4. Logging uff_3165, uff_3166 (same format as the existing u_3165 block)
tw = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'ToWorkspace', 'VariableName', 'u_3165');
dm = [mdl '/Demux FF'];
pf = get_param(ffb, 'Position');
add_block('simulink/Signal Routing/Demux', dm, 'Outputs', '2', ...
          'Position', [pf(3)+40, pf(2)+60, pf(3)+45, pf(2)+110]);
add_line(mdl, P(ffb).Outport(1), P(dm).Inport(1), ar{:});
names = {'uff_3165', 'uff_3166'};
for i = 1:2
    b = [mdl '/To Workspace ' names{i}];
    if ~isempty(tw)
        add_block(tw{1}, b, 'VariableName', names{i});
    else
        add_block('simulink/Sinks/To Workspace', b, 'VariableName', names{i});
    end
    set_param(b, 'Position', [pf(3)+90, pf(2)+50+40*(i-1), pf(3)+160, pf(2)+70+40*(i-1)]);
    add_line(mdl, P(dm).Outport(i), P(b).Inport(1), ar{:});
end

%% 5. Model_MPC only: static friction (Stribeck) in the simulated plant
for m = {'3165', '3166'}
    cp = [mdl '/motor model ' m{1} '/Coulomb friction'];
    if getSimulinkBlockHandle(cp) == -1, continue; end
    c = find(sfroot, '-isa', 'Stateflow.EMChart', 'Path', cp);
    c.Script = sprintf(['function V_fric = coulomb_friction(omega, Vc_%s, w_eps, Vs_%s, ws_plant)\n' ...
        '%%#codegen\n' ...
        '%% Friction as an equivalent voltage at the motor input: static + Coulomb (Stribeck).\n' ...
        '%% omega: motor speed [rad/s]; Vc, Vs: Coulomb and static voltage [V]; ws_plant: Stribeck speed\n' ...
        'V_fric = (Vc_%s + (Vs_%s - Vc_%s)*exp(-(omega/ws_plant)^2)) * tanh(omega / w_eps);\nend\n'], ...
        m{1}, m{1}, m{1}, m{1}, m{1});
    for nm = {['Vs_' m{1}], 'ws_plant'}
        d = c.find('-isa', 'Stateflow.Data', 'Name', nm{1});  d.Scope = 'Parameter';
    end
    fprintf('%s: static friction added to the simulated plant of motor %s\n', mdl, m{1});
end

save_system(mdl);
fprintf('%s: friction feedforward added and saved.\n', mdl);
end
