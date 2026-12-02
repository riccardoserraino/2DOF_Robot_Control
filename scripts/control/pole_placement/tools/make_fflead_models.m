function make_fflead_models(models)
% MAKE_FFLEAD_MODELS  Adds the lead of the model feedforward DIRECTLY in Model_pp_obs.slx.
%                     A backup of the model is saved first; the robot model is not changed.
%
% HOW TO USE
%   save your work in Model_pp_obs (the script stops if it has unsaved changes), then:
%       make_fflead_models                    % changes slx/Model_pp_obs.slx (default)
%   1. backup:  slx/Model_pp_obs_before_fflead.slx  (the model as it was; to go back,
%               delete Model_pp_obs.slx and rename the backup)
%   2. change:  2 new blocks per controller (names end with "(NEW)"), a note explains it;
%               no colors are changed in the model
%   3. saved:   slx/Model_pp_obs.slx
%   Running it again does not add anything; it only removes the colors that an earlier
%   version of this script had set (yellow / orange), so the model looks as before.
%   Later, for the robot: make_fflead_models({'CNC_pp_obs'})
%   The model then reads ff_lead_model [s] from the workspace: pole_place.m and pp_tune.m
%   set it. ff_lead_model = 0 gives exactly the old controller.
%
% WHAT CHANGES (inside "pp + luenberg 3165" and "pp + luenberg 3166")
%   before:  u_model = -(1/k) * (dphi + tau*ddphi)                    dphi, ddphi at time t
%   after :  u_model = -(1/k) * ((dphi + ff_lead_model*ddphi) + tau*ddphi)
%            dphi + T*ddphi = reference speed at time t + T (first-order Taylor)
%   and the two gains read k_xxxx_plant, tau_xxxx_plant instead of k_xxxx_load, tau_xxxx_load:
%   the same numbers that pp_core already copied into the *_load names (pp_core designs Kx,
%   Ki, L with k_plant, tau_plant and writes them into k_xxxx_load for the old blocks), but
%   now the model says it explicitly and does not depend on that copy.
%
% WHY
%   The model feedforward is the inverse of the motor, G = k/(s(tau s + 1)): alone it would
%   make the motor follow the reference exactly. But the voltage reaches the motor
%   Td = 4.5 ms later (1 ms zero-order hold + 3.5 ms input delay, the Transport Delay at the
%   output of the same subsystem). So the motor follows the reference of 4.5 ms ago:
%       error ~ Td * (reference speed)
%   a lag that grows with the speed (fast laps) and that the feedback must remove. Computing
%   the feedforward with the speed 4.5 ms ahead removes it at the source. The feedforward is
%   outside the loop L = -Cy*G*exp(-s Td): PM, Ms, wc and the poles do not change.
%   The friction feedforward already does the same with ff_lead (parameters.m, section 6);
%   a separate variable ff_lead_model keeps the two comparable one at a time.
%   The inertia term tau*ddphi is not taken ahead: it would need the jerk, and its share of
%   the voltage is small.

here = fileparts(mfilename('fullpath'));                          % .../pole_placement/tools
slx  = fullfile(here, '..', '..', '..', '..', 'slx');
if nargin < 1, models = {'Model_pp_obs'}; end                     % simulation model only
for m = models
    mdl = m{1};
    if bdIsLoaded(mdl)
        assert(strcmp(get_param(mdl, 'Dirty'), 'off'), ...
               '%s has unsaved changes: save it (or close it without saving), then run again.', mdl);
    else
        load_system(fullfile(slx, [mdl '.slx']));
    end
    if ~isempty(find_system(mdl, 'LookUnderMasks', 'all', 'Regexp', 'on', 'Name', '^FF lead'))
        uncolor(mdl);                                             % change already there
        if strcmp(get_param(mdl, 'Dirty'), 'on'), save_system(mdl); end
        fprintf('%s: the feedforward lead is already there; colors removed.\n', mdl);
        continue
    end
    bak = fullfile(slx, [mdl '_before_fflead.slx']);
    copyfile(fullfile(slx, [mdl '.slx']), bak);                   % backup of the file on disk
    n = add_lead(mdl);
    save_system(mdl);
    fprintf('%s.slx changed (%d controllers), backup in %s\n', mdl, n, bak);
end
end


function n = add_lead(mdl)
% Adds  dphi + ff_lead_model*ddphi  in front of the speed gain -(1/k_xxxx_load) of every controller.
g = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Regexp', 'on', ...
                'BlockType', 'Gain', 'Gain', '^-\(1/k_\d{4}_load\)$');   % speed gain
n = numel(g);
assert(n > 0, '%s: no gain -(1/k_xxxx_load) found.', mdl);
for i = 1:n
    blk = g{i};  sub = get_param(blk, 'Parent');
    mot = regexp(get_param(blk, 'Gain'), '\d{4}', 'match', 'once');
    acc = find_system(sub, 'SearchDepth', 1, 'BlockType', 'Gain', ...
                      'Gain', ['-(1/k_' mot '_load)*tau_' mot '_load']);  % inertia gain
    assert(~isempty(acc), '%s: inertia gain of motor %s not found.', sub, mot);

    % signals: dphi enters the speed gain, ddphi enters the inertia gain
    pv = get_param(blk, 'PortHandles');   pa = get_param(acc{1}, 'PortHandles');
    dphi  = get_param(get_param(pv.Inport(1), 'Line'), 'SrcPortHandle');
    ddphi = get_param(get_param(pa.Inport(1), 'Line'), 'SrcPortHandle');

    % remove only the connection dphi -> speed gain
    sname = strrep(get_param(get_param(dphi, 'Parent'), 'Name'), '/', '//');
    delete_line(sub, sprintf('%s/%d', sname, get_param(dphi, 'PortNumber')), ...
                [strrep(get_param(blk, 'Name'), '/', '//') '/1']);

    % new blocks, to the left of the speed gain
    p = get_param(blk, 'Position');                               % [left top right bottom]
    h = p(4) - p(2);
    bL = add_block('simulink/Math Operations/Gain', [sub '/FF lead ' mot ' (NEW)'], ...
                   'MakeNameUnique', 'on', 'Gain', 'ff_lead_model', ...
                   'Position', [p(1)-170, p(2)+h+25, p(1)-110, p(4)+h+25]);
    bS = add_block('simulink/Math Operations/Sum', [sub '/speed ahead ' mot ' (NEW)'], ...
                   'MakeNameUnique', 'on', 'Inputs', '++', ...
                   'Position', [p(1)-60, p(2), p(1)-35, p(4)]);
    % same values, explicit names: the identified plant used by the whole controller
    set_param(blk,    'Gain', ['-(1/k_' mot '_plant)']);
    set_param(acc{1}, 'Gain', ['-(1/k_' mot '_plant)*tau_' mot '_plant']);

    hL = get_param(bL, 'PortHandles');   hS = get_param(bS, 'PortHandles');
    add_line(sub, dphi,          hS.Inport(1), 'autorouting', 'smart');   % dphi
    add_line(sub, ddphi,         hL.Inport(1), 'autorouting', 'smart');   % ddphi (branch)
    add_line(sub, hL.Outport(1), hS.Inport(2), 'autorouting', 'smart');   % ff_lead_model*ddphi
    add_line(sub, hS.Outport(1), pv.Inport(1), 'autorouting', 'smart');   % -> -(1/k)

    txt = sprintf(['NEW - feedforward lead (make_fflead_models.m)\n' ...
        'The voltage reaches the motor Td = 4.5 ms after it is computed (ZOH + input delay),\n' ...
        'so the model feedforward -(1/k)(dphi + tau ddphi) made the motor follow the\n' ...
        'reference of 4.5 ms ago: a lag ~ Td x speed (fast laps).\n' ...
        'Now the speed used is the one ff_lead_model seconds AHEAD: dphi + ff_lead_model*ddphi.\n' ...
        'ff_lead_model = 0 -> old controller;  0.0045 -> lag removed.\n' ...
        'The two -(1/k) gains: same values as before, now read from k_plant, tau_plant.\n' ...
        'Outside the feedback loop: PM, Ms, wc and the poles do not change.']);
    try                                                           % note next to the change
        a = Simulink.Annotation([sub '/NEW feedforward lead ' mot]);
        a.Text = txt;
        try, a.Position = [p(1)-480, p(2)-170, p(1)-40, p(2)-70]; catch, end   % [l t r b]
    catch err
        warning('Note not added in %s (%s): the blocks named (NEW) show the change.', sub, err.message);
    end
end
end


function uncolor(mdl)
% Back to the default colors for the blocks and notes of this change (earlier script version).
b = [find_system(mdl, 'LookUnderMasks', 'all', 'Regexp', 'on', 'Name', '^(FF lead|speed ahead)'); ...
     find_system(mdl, 'LookUnderMasks', 'all', 'Regexp', 'on', 'BlockType', 'Gain', ...
                 'Gain', '^-\(1/k_\d{4}_plant\)')];
for i = 1:numel(b)
    set_param(b{i}, 'BackgroundColor', 'white', 'ForegroundColor', 'black');
end
a = find_system(mdl, 'FindAll', 'on', 'LookUnderMasks', 'all', 'Type', 'annotation');
for i = 1:numel(a)
    if contains(get_param(a(i), 'Text'), 'feedforward lead')
        set_param(a(i), 'BackgroundColor', 'white');
    end
end
end
