function [v, val, lim, names, is_min] = pp_check(r, p, req)
% PP_CHECK  The requirements of ONE motor, on the same scale (same as pp_tune / pp_tune_analyze).
%
% HOW TO USE
%   r = closed_loop(mot(1), req, g, beta);
%   [v, val, lim, names, is_min] = pp_check(r, p, req);
%   val(k)    measured value of requirement k
%   lim(k)    EFFECTIVE limit = limit of pp_setup with its tolerance req.tol applied
%   is_min(k) true = the value must be ABOVE the limit (">="), false = below ("<=")
%   v(k)      relative violation:  v <= 0 met,  v = 0.1 -> 10 % beyond the effective limit
%             (all on the same scale, so the search can add them up)
% The crossover mismatch between the two motors is not here (it needs both motors):
% it is computed by pp_search and pp_report.

%  name                    value       pp_setup field   ">=" ?
R = {'overshoot [%]',        r.OS,        'OS_max',      false;
     'settling 2% [s]',      r.ts,        'ts_max',      false;
     'peak voltage [V]',     r.u_peak,    'u_peak_max',  false;
     'phase margin [deg]',   r.PM,        'PM_min',      true;
     'gain margin [dB]',     r.GM,        'GM_min',      true;
     'Ms [-]',               r.Ms,        'Ms_max',      false;
     'chatter [V]',          r.noise,     'chatter',     false;
     'slowest pole [rad/s]', min(abs(p)), 'lam_min',     true;
     'crossover max [rad/s]',r.wc,        'wc_max',      false;
     'crossover min [rad/s]',r.wc,        'wc_min',      true};

n = size(R, 1);
names  = R(:, 1);
val    = cell2mat(R(:, 2));
is_min = cell2mat(R(:, 4));
lim = zeros(n, 1);   v = zeros(n, 1);
for k = 1:n
    f = R{k, 3};
    t = 0;
    if isfield(req, 'tol') && isfield(req.tol, f), t = req.tol.(f); end
    if is_min(k)
        lim(k) = req.(f)*(1 - t);            % e.g. PM >= 45*(1 + 0.05) with tol = -0.05
        v(k)   = 1 - val(k)/lim(k);          % must be ABOVE
    else
        lim(k) = req.(f)*(1 + t);            % e.g. peak <= 4.8*(1 - 0.2) with tol = -0.2
        v(k)   = val(k)/lim(k) - 1;          % must be BELOW
    end
    if lim(k) == 0 && is_min(k), v(k) = -1; end      % ">= 0": switched off
    if isinf(lim(k)), v(k) = -1; end                 % "<= Inf": switched off
    if isnan(v(k)), v(k) = 1; end                    % failed computation counts as violated
end
end
