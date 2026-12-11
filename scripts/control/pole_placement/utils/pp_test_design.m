function [des, used] = pp_test_design(t, fix)
% PP_TEST_DESIGN  Design of one test of pp_robot_tests.m, for a tuning done in sequence.
%
% INPUTS
%   t     one element of pp_tests: .id .wn .zeta .ifac .p_obs   (NaN = value fixed before)
%   fix   values fixed by the steps already done (pp_fix of pp_robot_tests.m):
%         .p_obs  step 1, observer poles [rad/s]
%         .wn     step 2, wn chosen WITH zeta = fix.zeta0, ifac = fix.ifac0 (B0 values): it
%                 fixes the crossover wc of the whole tuning
%         .zeta   step 3            .ifac   step 4
%         .zeta0, .ifac0  zeta and ifac used in step 2 (1.5 and 0.25)
% OUTPUTS
%   des   struct read by pole_place.m (pp_des): wn, zeta, ifac, obs_pole, obs_factor
%   used  the values really used: .wn .zeta .ifac .p_obs .wc_target (NaN if wn was given)
%
% THEORY
%   Tuning in sequence: each step changes one parameter and keeps the ones fixed before.
%   The bandwidth (crossover wc) is fixed in step 2. zeta and ifac change wc too (the loop
%   gain near wc depends on wn, zeta and ifac together), so in steps 3 and 4 wn is re-solved
%   so that wc stays the one of step 2: what changes in PM, Ms and errors comes only from
%   the parameter of the step. wc grows monotonically with wn, so a bisection finds wn.
%   wc is computed exactly as in pole_place.m: pp_core + margin of L = -Cy*G with the delay.

% 1. Fill the values fixed before (NaN in the test); a step not done yet (NaN in fix) stops here
need(t, fix);
used.zeta  = pick(t.zeta,  fix.zeta);
used.ifac  = pick(t.ifac,  fix.ifac);
used.p_obs = pick(t.p_obs, fix.p_obs);
used.wn    = t.wn;
used.wc_target = NaN;

% 2. wn not given: re-solve it so that wc = wc of the design chosen in step 2
if isnan(used.wn)
    used.wc_target = wc_of(fix.wn, fix.zeta0, fix.ifac0, used.p_obs);
    lo = 5;  hi = 80;                                   % [rad/s] search interval of wn
    if wc_of(lo, used.zeta, used.ifac, used.p_obs) > used.wc_target || ...
       wc_of(hi, used.zeta, used.ifac, used.p_obs) < used.wc_target
        error('pp_test_design: %s, no wn in [%g %g] gives wc = %.1f rad/s.', t.id, lo, hi, used.wc_target);
    end
    for k = 1:25                                        % bisection: 75/2^25 rad/s precision
        mid = (lo + hi)/2;
        if wc_of(mid, used.zeta, used.ifac, used.p_obs) < used.wc_target, lo = mid; else, hi = mid; end
    end
    used.wn = round((lo + hi)/2, 2);
    fprintf('%s: zeta %g, ifac %g, p_obs %g -> wn %.2f for wc %.2f rad/s (step 2 design)\n', ...
            t.id, used.zeta, used.ifac, used.p_obs, used.wn, used.wc_target);
end

% 3. Struct for pole_place.m
des = struct('wn', used.wn, 'zeta', used.zeta, 'ifac', used.ifac);
if isnan(used.p_obs)
    des.obs_pole = [];                    des.obs_factor = [2.5; 2.5];
else
    des.obs_pole = [1; 1]*used.p_obs;     des.obs_factor = [NaN; NaN];
end
end

function need(t, fix)
% the test needs the steps before it: stop with a clear message if one is not done yet
names = {'p_obs', 'step 1 (observer)'; 'wn', 'step 2 (wn)'; 'zeta', 'step 3 (zeta)'; 'ifac', 'step 4 (ifac)'};
for k = 1:4
    f = names{k, 1};
    % NaN in the test -> the value comes from fix (wn NaN -> needs fix.wn for the target wc)
    if isnan(t.(f)) && isnan(fix.(f))
        error('pp_test_design: %s needs %s: write the chosen value in pp_fix (section 1).', t.id, names{k, 2});
    end
end
end

function v = pick(v_test, v_fix)
% value of the test, or the fixed one when the test has NaN
if isnan(v_test), v = v_fix; else, v = v_test; end
end

function wc = wc_of(wn, zeta, ifac, p_obs)
% crossover wc [rad/s] of a design, max of the two motors, as in pole_place.m section 3
% cfg: same values as pole_place.m section 1 (keep them equal)
cfg.Ts      = 0.002;
cfg.obs_max = [1; 1]/cfg.Ts;
cfg.Td      = 0.5*cfg.Ts + 0.0035;
cfg.beta    = 1;
cfg.R       = 3;
cfg.q       = 360/4096;
cfg.w_noise = 100;
d = struct('wn', wn, 'zeta', zeta, 'ifac', ifac, 'lambda', ifac*zeta*wn);
if isnan(p_obs), d.obs_pole = [];  d.obs_factor = [2.5; 2.5];
else,            d.obs_pole = [1; 1]*p_obs;  d.obs_factor = [NaN; NaN]; end
[k, tau] = motor_model();
[~, ctrl] = pp_core(k, tau, d, cfg);       % (also writes the gains in the base workspace:
w = zeros(1, 2);                           %  pole_place, run after, writes the right ones)
for i = 1:2
    G = ss(ctrl(i).A, ctrl(i).B, [1, 0], 0);   G.InputDelay = cfg.Td;
    [~, ~, ~, w(i)] = margin(-ctrl(i).Cy*G);   % 4th output = gain crossover
end
wc = max(w);
end

function [k, tau] = motor_model()
% controller model of both motors, read from parameters.m as pole_place.m does
% (run here, in the function: the base workspace is not needed and not changed)
persistent k_m tau_m
if isempty(k_m)
    here = fileparts(mfilename('fullpath'));                  % .../pole_placement/utils
    run(fullfile(here, '..', '..', '..', 'parameters.m'));    % scripts/parameters.m
    k_m   = [eval('k_3165_load'),   eval('k_3166_load')];     % eval: variables created by run
    tau_m = [eval('tau_3165_load'), eval('tau_3166_load')];
end
k = k_m;  tau = tau_m;
end
