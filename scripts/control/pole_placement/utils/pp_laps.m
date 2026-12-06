function E = pp_laps(sig, traj_id)   % traj_id: struct of genera_traiettoria or traj_id
% PP_LAPS  Tip errors of one run split by SPEED LEVEL of the path (slow, medium, fast laps).
%
% HOW TO USE
%   [~, sig] = pp_metrics(file, t_skip, f_hf);      % signals after t_skip
%   E = pp_laps(sig, traj_id);
%   E(j) = level j of every shape (1 = slowest): .level, .speeds (one per shape),
%          .con_rms, .con_max, .tip_rms, .tip_max [mm]
%   E is empty for a path with one speed only (the "all" values of pp_metrics are enough).
%
% WHY BY LEVEL
%   slow laps : small accelerations, the voltage is mostly friction -> the error is made at
%               the velocity reversals; it depends on the friction feedforward and on the SLOW
%               poles (integral pole lambda, slow pole of the pair)
%   fast laps : the voltage is mostly inertia and back-EMF -> the error is a lag; it depends on
%               the BANDWIDTH (wn, fast pole) and is limited by the 4.5 ms delay
%   Splitting the error shows which of the two a parameter changes.
%
% HOW THE LEVELS ARE FOUND
%   The path answers the query traj_select(-1 - i, traj_id) with level i of the whole run:
%   x = speed, y = start time, vx = end time, vy = shape code. Levels of the same shape are
%   consecutive, so the position inside its shape (1, 2, 3, ...) is the speed index.

E = struct('level', {}, 'speeds', {}, 'con_rms', {}, 'con_max', {}, 'tip_rms', {}, 'tip_max', {});
Lv = traj_levels(traj_id);  nLev = numel(Lv);           % laps of the path (traj_levels.m)
if nLev == 0 || isempty(sig.t), return; end

lvl = zeros(size(sig.t));        % speed index of every sample (0 = not in a lap)
spd = {};                        % speeds of each index, one per shape
prev = NaN;  j = 0;
for i = 1:nLev
    s = Lv(i).speed;  t0 = Lv(i).t0;  t1 = Lv(i).t1;  code = Lv(i).code;
    if ~isequal(code, prev), j = 1; prev = code; else, j = j + 1; end   % new shape: restart at 1
    lvl(sig.t >= t0 & sig.t < t1) = j;
    if numel(spd) < j, spd{j} = []; end
    spd{j}(end+1) = s;
end

rms_ = @(x) sqrt(mean(x.^2));
for j = 1:max(lvl)
    k = lvl == j;
    if ~any(k), continue; end
    E(end+1) = struct('level', j, 'speeds', spd{j}, ...
                      'con_rms', rms_(sig.con(k)), 'con_max', max(sig.con(k)), ...
                      'tip_rms', rms_(sig.tip(k)), 'tip_max', max(sig.tip(k))); %#ok<AGROW>
end
end
