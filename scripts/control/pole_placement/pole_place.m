%% POLE_PLACE - pole placement + Luenberger observer of both joints (no search)
%
% CONTROLLER (state x = [theta; omega] in encoder degrees, integral eI' = r - theta)
%   u = u_ff + Kx*(x_ref - xhat) - Ki*eI          (u_ff, x_ref built in Simulink)
% CLOSED-LOOP POLES (separation principle: controller and observer chosen independently)
%   controller : roots of s^2 + 2*zeta*wn*s + wn^2   (complex pair if zeta < 1, two real
%                poles if zeta > 1)   and   -lambda (integral action)
%   integral   : lambda = ifac*zeta*wn, a multiple of the real part of the pair (as pp_tune)
%   observer   : -obs_factor x fastest controller pole, never faster than obs_max,
%                or the observer poles given directly in rad/s (des.obs_pole)
% TWO WAYS to give the poles (section 1):
%   mode = 'params' : wn, zeta, ifac (+ obs_factor) -> the poles above, same on both motors
%   mode = 'poles'  : the 3 controller poles directly, one set PER MOTOR (e.g. copied from
%                     design A / design B / explore_poles); the observer still follows
%                     obs_factor x fastest pole of each motor
% The requirements are only CHECKED (table, * = not met): the poles stay as written here.
% Gains, checks and Simulink variables are computed by pp_core.m, the same function used by
% pp_tune.m: the tuned design and the final design are computed by the same code.

% keep the lab-session variables (run list T, file helpers, switches, trajectory):
% everything else is cleared, so every design starts from a clean workspace
% (pp_over: settings of one robot run, written by pp_robot_run.m)
clearvars -except T fl fs root fc_on d_amp_3165 d_amp_3166 run_label traj traj_ref pp_over
clc; close all
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, 'utils'));                % pp_core.m is there
run(fullfile(here, '..', '..', 'parameters.m'));   % motor models, limits, simulated plant
if ~exist('ws_plant', 'var')        % Stribeck speed of the simulated plant (static friction),
    ws_plant = 0.05;                % [rad/s] read by 'motor model' blocks; missing in parameters.m
end

%% 1. Settings (the only lines to change)
if ~exist('traj_ref', 'var')     % path read by the model: prova_finale, unless setup.m set another one
    evalc('traj = genera_traiettoria(''prova_finale'');');  traj_ref = traj.dati;
end
mode    = 'params';              % 'params' = wn, zeta, ifac below;  'poles' = p_3165, p_3166

% ---- mode 'poles': one set of 3 controller poles per motor [rad/s] ----
% (one complex pair + one real pole, or three real poles; can differ between the motors)
% (example: the same design as the params below, wn 24 z1.1 i0.5 -> pair -15.4, -37.4, lambda 13.2)
p_3165 = [-15.4, -37.4, -13.2];
p_3166 = [-15.4, -37.4, -13.2];

% ---- mode 'params' (and observer factor for both modes) ----

% design parameters: copy them from the design chosen by pp_tune_analyze
% (label wn<wn> z<zeta> i<ifac> obs<obs_factor>, e.g. wn20 z1.2 i0.7 obs3)
des.wn     = 27.9;               % [rad/s] speed of the pair: higher = less error, more noise
des.zeta   = 1.5;                % [-]     damping of the pair (> 1: two real poles)
des.ifac   = 0.25;               % [-]     integral pole = ifac x zeta*wn (same as pp_tune)
des.obs_factor = [2.5; 2.5];     % [-]     observer poles = obs_factor x fastest controller pole
des.obs_pole   = [200; 200];     % [rad/s] observer poles given directly (label ...p200 of
                                 %         pp_tune); [] = use obs_factor

% ---- feedforward (Model_pp_obs after tools/make_fflead_models.m; CNC_pp_obs ignores
% ff_lead_model until the same change is made there): outside the feedback loop, so PM, Ms and wc of the
% table below do not depend on these two lines; they change only the tracking errors ----
ff_lead_model = 0;               % [s] the model feedforward uses the reference speed this much
                                 %     AHEAD (0 = as the old model; 0.0045 = loop delay Td)
ff_scale      = 0.5;             % [-] friction compensation, 0 = off, 1 = full identified
                                 %     friction (overrides parameters.m, section 6)

% ---- robot session: the run chosen in pp_robot_run.m replaces the lines above ----
if exist('pp_over', 'var') && isstruct(pp_over)
    des.wn = pp_over.wn;  des.zeta = pp_over.zeta;  des.ifac = pp_over.ifac;
    des.obs_pole = pp_over.obs_pole(:);
    ff_lead_model = pp_over.ff_lead_model;  ff_scale = pp_over.ff_scale;
    mode = 'params';
    fprintf('pole_place: settings of run %s (pp_robot_run)\n', pp_over.id);
    clear pp_over                        % used once: a later manual run uses section 1
end

des.lambda = des.ifac*des.zeta*des.wn;   % [rad/s] integral pole used by pp_core:
                                         %         friction errors removed in ~4/lambda s

cfg.Ts      = 0.002;             % [s]     sample time of QUARC
cfg.obs_max = [1; 1]/cfg.Ts;     % [rad/s] cap on the observer poles (500 rad/s: lets the
                                 %         observer study reach obs 6; was [0.5; 0.6]/Ts)
cfg.Td      = 0.5*cfg.Ts + 0.0035; % [s]   loop delay: ZOH (Ts/2) + measured input delay
cfg.beta    = 1;                 % [-]     weight of the angle reference (1 = trajectories)
cfg.R       = 3;                 % [deg]   test step for the peak voltage
cfg.q       = 360/4096;          % [deg]   one encoder count
cfg.w_noise = 100;               % [rad/s] chatter = largest controller gain above this frequency

% requirements (checked, not imposed), in the order of the table
lim    = [4.8;    % [V]     peak voltage on the test step (80 % of Vmax: disturbance margin)
          60;     % [deg]   phase margin, with the delay Td
          1.6;    % [-]     Ms = peak of |1/(1+L)|, with the delay Td (GM >= 2.7, PM >= 36 deg)
          0.25;   % [V]     chatter: voltage jump from one encoder count (same as pp_tune)
          10;     % [rad/s] slowest pole
          40;     % [rad/s] crossover wc (|L| = 1), with the delay Td: upper limit.
                  %         Above ~40 rad/s the loop relies on the model beyond the
                  %         mechanical pole 1/tau (~26 rad/s) and amplifies encoder noise
          6];     % [dB]    gain margin, with the delay Td (Ms <= 1.6 already gives >= 8.5 dB)


%% 2. Design (controller model = plant of parameters.m) and Simulink variables
if strcmp(mode, 'poles')
    des.p = [p_3165(:), p_3166(:)];          % 3 x 2, one column per motor (pp_core uses these)
    for i = 1:2                              % theory check: stable, complex poles in pairs
        if numel(des.p(:, i)) ~= 3 || any(real(des.p(:, i)) >= 0) || abs(sum(imag(des.p(:, i)))) > 1e-9
            error('pole_place: each motor needs 3 stable poles, complex ones with their conjugate.');
        end
    end
elseif ~strcmp(mode, 'params')
    error('pole_place: mode must be ''params'' or ''poles''.');
end
[res, ctrl] = pp_core([k_3165_load, k_3166_load], [tau_3165_load, tau_3166_load], des, cfg);
mots = {'3165', '3166'};

% CNC_pp_obs.slx still contains an unused PID side loop (PID -> model -> scope) that reads
% kp/ki/kd_xxxx: zero gains only let the model compile. Delete that loop and these lines can go.
for i = 1:2
    assignin('base', ['kp_' mots{i}], 0);
    assignin('base', ['ki_' mots{i}], 0);
    assignin('base', ['kd_' mots{i}], 0);
end

%% 3. Crossover frequency wc (6th requirement) and gain margin GM (7th)
% Loop opened at the motor input, L = -Cy*G, with the delay Td (same loop as PM and Ms in
% pp_core). wc is where |L(j wc)| = 1: roughly the closed-loop bandwidth of the joint.
for i = 1:2
    G = ss(ctrl(i).A, ctrl(i).B, [1, 0], 0);   G.InputDelay = cfg.Td;
    [gm, ~, ~, res(6, i)] = margin(-ctrl(i).Cy*G);         % 4th output = gain crossover
    res(7, i) = 20*log10(gm);                              % [dB]
end

%% 4. Table (* = not met)
lab    = {'peak voltage [V]', 'phase margin [deg]', 'Ms [-]', 'chatter [V]', ...
          'slowest pole [rad/s]', 'crossover wc [rad/s]', 'gain margin [dB]'};
is_min = [false; true; false; false; true; false; true];   % true = the value must be ABOVE the limit
if strcmp(mode, 'params')
    fprintf('pole_place (params): wn %g rad/s, zeta %g, lambda = %g x zeta*wn = %.2f rad/s\n', ...
            des.wn, des.zeta, des.ifac, des.lambda);
else
    fprintf('pole_place (poles): poles given per motor\n');
end
if ~isempty(des.obs_pole)
    fprintf('observer poles fixed at %s rad/s\n\n', mat2str(des.obs_pole(:).'));
else
    fprintf('observer %s x fastest controller pole\n\n', mat2str(des.obs_factor(:).'));
end
fprintf('%-22s %10s %9s %9s\n', 'requirement', 'limit', '3165', '3166');
for j = 1:numel(lim)
    if is_min(j), sgn = '>='; bad = res(j, :) < lim(j);
    else,         sgn = '<='; bad = res(j, :) > lim(j);
    end
    mark = {' ', ' '};   mark(bad) = {'*'};
    fprintf('%-22s %s %7.3g %8.3f%s %8.3f%s\n', lab{j}, sgn, lim(j), ...
            res(j, 1), mark{1}, res(j, 2), mark{2});
end

%% 5. Poles [rad/s], per motor
% Separation principle: the closed loop has 5 poles = 3 controller poles + 2 observer poles.
% Each motor's 3 poles are also written as the pp_tune pattern (pattern() below: slowest real
% pole = integral pole lambda, the other two = the pair), so a design found with mode 'poles'
% can be swept with pp_tune. Check: the poles of the whole loop (motor + observer +
% controller, delay left out) are computed directly and must be the same 5 numbers.
fprintf('\nPOLES [rad/s]\n');
for i = 1:2
    p = ctrl(i).p;   po = ctrl(i).p_obs;
    [wn, zeta, ifac, lam] = pattern(p);
    pc = p(abs(imag(p)) > 1e-9);
    fprintf('motor %s\n', mots{i});
    if ~isempty(pc)
        fprintf('  controller pair  : %7.2f +- %6.2fj   (wn = %.2f, zeta = %.3f)\n', ...
                real(pc(1)), abs(imag(pc(1))), wn, zeta);
    else
        pr = sort(real(p), 'descend');                    % slow -> fast
        fprintf('  controller pair  : %7.2f  %7.2f   (real, wn = %.2f, zeta = %.3f)\n', ...
                pr(2), pr(3), wn, zeta);
    end
    fprintf('  integral pole    : %7.2f   (ifac = %.3f)\n', -lam, ifac);
    fprintf('  observer         : %7.2f  %7.2f   (%.1f and %.1f x fastest pole)\n', ...
            po(1), po(2), abs(po(1))/max(abs(p)), abs(po(2))/max(abs(p)));
    if ~isempty(des.obs_pole)
        fprintf('  pp_tune label    : wn%.4g z%.3g i%.3g p%g\n', wn, zeta, ifac, abs(po(1)));
    else
        fprintf('  pp_tune label    : wn%.4g z%.3g i%.3g obs%g\n', wn, zeta, ifac, des.obs_factor(1));
    end
    G0   = ss(ctrl(i).A, ctrl(i).B, [1, 0], 0);           % motor model, no delay
    p_cl = pole(feedback(G0, ctrl(i).Cy, +1));             % u = Cy*y (sign inside Cy)
    [~, o] = sort(abs(p_cl));   p_cl = p_cl(o);
    txt = arrayfun(@(z) sprintf('%.1f%+.1fj', real(z), imag(z)), p_cl, 'UniformOutput', false);
    fprintf('  closed loop (check): %s\n', strjoin(txt.', '   '));
end

fprintf('\nSimulink variables written. Run the model.\n');


%% ---------------- local functions ----------------
function [wn, zeta, ifac, lambda] = pattern(p)
% 3 poles -> pp_tune parameters (same rule as tools/../utils/pp_pattern.m):
%   complex pair + real pole : wn = |p_pair|, zeta = -Re/|p|, lambda = |real pole|
%   three real poles         : lambda = slowest, pair -a, -b: wn = sqrt(a b), zeta = (a+b)/(2 wn)
p = p(:);   isc = abs(imag(p)) > 1e-9;
if any(isc)
    pc = p(isc);   wn = abs(pc(1));   zeta = -real(pc(1))/wn;   lambda = abs(real(p(find(~isc, 1))));
else
    sp = sort(abs(real(p)));   lambda = sp(1);
    wn = sqrt(sp(2)*sp(3));    zeta = (sp(2) + sp(3))/(2*wn);
end
ifac = lambda/(zeta*wn);
end
