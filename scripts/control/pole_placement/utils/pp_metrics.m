function [m, sig] = pp_metrics(file, t_skip, f_hf)
% PP_METRICS  Trajectory errors of one saved run (the .mat file written by run_and_save).
%
% HOW TO USE
%   m = pp_metrics(file, 1.5, 20)
%   m = [joint RMS 3165 [deg], joint RMS 3166 [deg], tip RMS [mm], tip max [mm],
%        contour RMS [mm], contour max [mm], HF voltage [V]]      (NaN = not computable)
%   sig = signals after t_skip, for plots: .t [s], .tip and .con [mm], .u1 and .u2 [V]
% Used by pp_tune_analyze.m and pp_optimize.m, so both measure the errors in the same way.
% Same definitions as scripts/plot/validate_controllers.m:
%   joint error   r - theta, after t_skip
%   tip tracking  distance between the actual and the desired tip AT THE SAME INSTANT
%   contour       distance of the actual tip from the desired PATH (polyline): a lag along
%                 the path does not count, only the deviation normal to it
%   HF voltage    RMS of u above f_hf [Hz] (FFT, Parseval), worst motor: vibrations

S = load(file);
r1 = get_ts(S, 'r_3165');   y1 = get_ts(S, 'y_3165');   u1 = get_ts(S, 'u_3165');
r2 = get_ts(S, 'r_3166');   y2 = get_ts(S, 'y_3166');   u2 = get_ts(S, 'u_3166');
[xd, t] = get_ts(S, 'xc_des');   yd = get_ts(S, 'yc_des');
if any(startsWith(fieldnames(S), 'xc_sim_'))      % simulation model
    xs = get_ts(S, 'xc_sim');    ys = get_ts(S, 'yc_sim');
else                                               % robot (CNC_*): measured tip
    xs = get_ts(S, 'xc_real');   ys = get_ts(S, 'yc_real');
end
k  = t >= t_skip;                                   % periodic regime only
Ts = median(diff(t));
m  = nan(1, 7);                                     % NaN = not computable (always 7 values)
sig = struct('t', [], 'tip', [], 'con', [], 'u1', [], 'u2', []);
if nnz(k) < 4
    warning('%s: run of %.2f s has no samples after t_skip = %g s: lower t_skip.', ...
            file, t(end), t_skip);
    return
end

e1 = r1(k) - y1(k);  e2 = r2(k) - y2(k);
tip = 1000*hypot(xs(k) - xd(k), ys(k) - yd(k));     % [mm]
con = 1000*dist_to_path(xs(k), ys(k), xd(k), yd(k));% [mm]
hf  = max(hf_rms(u1(k), Ts, f_hf), hf_rms(u2(k), Ts, f_hf));

rms_ = @(x) sqrt(mean(x.^2));                      % RMS (no toolbox needed)
m = [rms_(e1), rms_(e2), rms_(tip), max(tip), rms_(con), max(con), hf];
sig = struct('t', t(k), 'tip', tip, 'con', con, 'u1', u1(k), 'u2', u2(k));
end

%% ---------------- local functions ----------------
function [x, t] = get_ts(S, prefix)
% The signal whose variable name starts with prefix_ (e.g. r_3165_Model_pp_obs_<tag>).
f = fieldnames(S);
name = f(startsWith(f, [prefix '_']));
ts = S.(name{1});                                   % timeseries
x = squeeze(ts.Data);
t = ts.Time;
end

function d = dist_to_path(xs, ys, xd, yd)
% Distance of each actual tip point from the desired path seen as a POLYLINE: the point is
% projected on every segment between two desired samples and the nearest projection is kept,
% so the result does not depend on how densely the path is sampled.
xd = xd(:);  yd = yd(:);
ax = xd(1:end-1);   ay = yd(1:end-1);                 % start of each segment
bx = diff(xd);      by = diff(yd);                    % segment vectors
L2 = max(bx.^2 + by.^2, eps);
d  = zeros(size(xs));
for n = 1:numel(xs)
    s = min(max(((xs(n) - ax).*bx + (ys(n) - ay).*by)./L2, 0), 1);   % position on each segment
    d(n) = sqrt(min((xs(n) - ax - s.*bx).^2 + (ys(n) - ay - s.*by).^2));
end
end

function v = hf_rms(u, Ts, f_hf)
% RMS of the part of u above f_hf, from the FFT (Parseval): no toolbox needed.
u = u - mean(u);
N = numel(u);
U = fft(u);
f = (0:N-1)'/(N*Ts);
f = min(f, 1/Ts - f);                               % two-sided: |frequency|
v = sqrt(sum(abs(U(f > f_hf)).^2))/N;
end
