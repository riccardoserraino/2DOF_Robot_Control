function sync_cnc_mpc()
%SYNC_CNC_MPC  Copies the latest controller changes from Model_MPC.slx to CNC_MPC.slx.
%   1. MPC block code (extra output time_to_complete) + its To Workspace block
%   2. friction feedforward: Friction FF, Add FF, Remove FF, Demux FF, uff_3165/uff_3166
%      wired as in Model_MPC:
%        MPC + u_ff -> Saturation -> motors,   (Saturation - u_ff) -> Unit Delay -> u_prev
%   The blocks are COPIED from Model_MPC, so code and parameter settings are identical.
%   Run prepare_mpc first (REF_qd, ff, sgn, Ts must be in the workspace).

src  = 'Model_MPC';  dst = 'CNC_MPC';
here = fileparts(mfilename('fullpath'));
slx  = fullfile(here, '..', '..', '..', 'slx');
load_system(fullfile(slx, [src '.slx']));
open_system(fullfile(slx, [dst '.slx']));
if getSimulinkBlockHandle([dst '/Friction FF']) ~= -1
    fprintf('%s already has the friction feedforward: nothing to do.\n', dst);  return
end
P  = @(b) get_param(b, 'PortHandles');
ar = {'autorouting', 'on'};
rt = sfroot;

%% 1. MPC block: same code as in Model_MPC (adds the output time_to_complete)
mpc = [dst '/MATLAB Function1'];
cs  = rt.find('-isa', 'Stateflow.EMChart', 'Path', [src '/MATLAB Function1']);
cd_ = rt.find('-isa', 'Stateflow.EMChart', 'Path', mpc);
cd_.Script = cs.Script;
fprintf('MPC block code copied (outputs: u, qp_it, time_to_complete).\n');

%% 2. Saturation after the MPC and Unit Delay after the Saturation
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

%% 3. Copy the blocks from Model_MPC (placed next to the MPC / Saturation of CNC_MPC)
pm = get_param(mpc, 'Position');  ps = get_param(sat, 'Position');
sz = @(b) get_param([src '/' b], 'Position') * [-1 0 1 0; 0 -1 0 1]' ;   % [width height]
put = @(b, x, y) add_block([src '/' b], [dst '/' b], 'Position', [x, y, x + sz(b)*[1;0], y + sz(b)*[0;1]]);
put('Friction FF', pm(1), pm(4) + 60);
put('Add FF',      ps(1) - 70, ps(2));
put('Remove FF',   ps(3) + 40, ps(4) + 40);
pf = get_param([dst '/Friction FF'], 'Position');
put('Demux FF',    pf(3) + 60, pf(2));
put('To Workspace uff_3165', pf(3) + 120, pf(2) - 10);
put('To Workspace uff_3166', pf(3) + 120, pf(2) + 40);
add_block([src '/To Workspace'], [dst '/To Workspace time_to_complete'], ...
          'Position', [pm(3) + 40, pm(4) + 10, pm(3) + 160, pm(4) + 40]);   % time_to_complete

%% 4. Wiring (as in Model_MPC)
ffb = [dst '/Friction FF'];  add = [dst '/Add FF'];  sub = [dst '/Remove FF'];  dm = [dst '/Demux FF'];
add_line(dst, P(mpc).Outport(1), P(add).Inport(1), ar{:});          % MPC   -> Add FF
for p = otherMPC, add_line(dst, P(mpc).Outport(1), p, ar{:}); end   % MPC   -> u_* logging
add_line(dst, P(ffb).Outport(1), P(add).Inport(2), ar{:});          % u_ff  -> Add FF
add_line(dst, P(add).Outport(1), satPort, ar{:});                   % Add   -> Saturation
for p = otherSat, add_line(dst, P(sat).Outport(1), p, ar{:}); end   % Sat   -> motors / usat
add_line(dst, P(sat).Outport(1), P(sub).Inport(1), ar{:});          % Sat   -> Remove FF (+)
add_line(dst, P(ffb).Outport(1), P(sub).Inport(2), ar{:});          % u_ff  -> Remove FF (-)
add_line(dst, P(sub).Outport(1), udPort, ar{:});                    % Remove FF -> Unit Delay
add_line(dst, P([dst '/Digital Clock']).Outport(1), P(ffb).Inport(1), ar{:});
add_line(dst, P(ffb).Outport(1), P(dm).Inport(1), ar{:});
add_line(dst, P(dm).Outport(1), P([dst '/To Workspace uff_3165']).Inport(1), ar{:});
add_line(dst, P(dm).Outport(2), P([dst '/To Workspace uff_3166']).Inport(1), ar{:});
add_line(dst, P(mpc).Outport(3), P([dst '/To Workspace time_to_complete']).Inport(1), ar{:});

save_system(dst);
fprintf('%s updated and saved: friction feedforward + time_to_complete, as in %s.\n', dst, src);
end
