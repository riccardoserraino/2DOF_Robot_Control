function [mot, req] = pp_setup()
% PP_SETUP  Motor models, PID and requirements: the starting point of every script in tools/.
%
% HOW TO USE
%   [mot, req] = pp_setup();
%   mot(1) is motor 3165, mot(2) is motor 3166. Each one has:
%       mot(1).k, mot(1).tau        model G(s) = k/(s(tau s + 1)) = k/tau_xxxx_load of parameters.m (identified model)
%       mot(1).A, .B, .C, .G        state-space model in encoder degrees
%       mot(1).Ai, .Bi              the same model with the integral state added
%       mot(1).Cpid, .p_pid         the PID of pid_tune.m and its closed-loop poles
%                                   (only READ, never retuned: it is the reference to compare with)
%   req holds every requirement (section 1), its tolerance (section 2) and the settings
%   (section 3). They are the SAME values used by pp_tune.m (limits) and pp_tune_analyze.m
%   (tolerances and targets): keep them equal, so the searches of design_pp.m (design A) and
%   design_B.m look for the same kind of design that pp_tune / pp_tune_analyze accept.

%% 1. Requirements (limits). Same as pp_tune.m section 1 (lim) and pp_tune_analyze.m (tgt)
% All the loop quantities are computed on the loop opened at the motor input, L = -Cy*G,
% with the delay Td, on the worst of the two motors. Inf (or 0 for a ">=" limit) = off.
req.R          = 3;     % [deg]   test step (peak voltage, overshoot, settling refer to it)
req.u_peak_max = 4.8;   % [V]     peak voltage on the test step: 80 % of Vmax (disturbance margin)
req.PM_min     = 45;    % [deg]   phase margin
req.GM_min     = 6;     % [dB]    gain margin. Note: Ms <= 1.6 already implies GM >= 8.5 dB,
                        %         so this limit becomes active only if Ms_max is relaxed
req.Ms_max     = 1.6;   % [-]     peak of |S| = |1/(1+L)|: GM >= Ms/(Ms-1), PM >= 2 asin(1/(2 Ms))
req.chatter    = 0.25;  % [V]     voltage jump from one encoder count at high frequency
req.lam_min    = 10;    % [rad/s] slowest controller pole: integral errors gone in ~4/10 = 0.4 s
req.wc_max     = 40;    % [rad/s] crossover |L| = 1: above it the model is not reliable and
                        %         encoder noise is amplified
req.wc_min     = 20;    % [rad/s] crossover at least the PID bandwidth (target of pp_tune_analyze)
req.wc_match   = 0.15;  % [-]     max crossover mismatch of the two motors, (max-min)/mean:
                        %         same bandwidth on both axes = no distortion of the shape
req.OS_max     = Inf;   % [%]     overshoot of the step: OFF (beta = 1 on trajectories always
req.ts_max     = Inf;   % [s]     settling 2 %: OFF    gives overshoot; the design scripts
                        %         switch both on only with beta = 'star')

%% 2. Tolerances (same as tol in pp_tune_analyze.m), fraction of the limit
% 0 = met exactly, > 0 = may miss the limit by that fraction, < 0 = STRICTER.
% Effective limit:  "<=" limits -> lim*(1 + tol),   ">=" limits -> lim*(1 - tol)
%   peak voltage -0.2 -> <= 3.84 V      PM -0.05 -> >= 47.25 deg      wc +0.05 -> <= 42 rad/s
req.tol.u_peak_max = -0.2;
req.tol.PM_min     = -0.05;
req.tol.GM_min     = 0;
req.tol.Ms_max     = 0;
req.tol.chatter    = 0;
req.tol.lam_min    = 0;
req.tol.wc_max     = 0.05;
req.tol.wc_min     = 0;
req.tol.wc_match   = 0;

%% 3. Settings (not requirements: they define the controller and the simulation)
req.Ts         = 0.002;             % [s]     sample time of the real controller (QUARC)
% OBSERVER SPEED: observer pole i = obs_factor(i) x fastest controller pole, at most obs_max(i).
% Separation principle: it does not move the 3 controller poles, it sets how fast the speed
% estimate converges. Professor's guideline: only 2-3 times faster than the controller.
% Put here the observer chosen with pp_tune (rows of obs_list, e.g. [3; 3]).
req.obs_factor = [3; 3];            % [-]
req.obs_max    = [0.5; 0.6]/req.Ts; % [rad/s] 250 and 300: what a 2 ms Euler (ode1) observer follows
req.Td = 0.5*req.Ts + 0.0035;       % [s]   loop delay: ZOH (Ts/2) + measured input delay (3.5 ms)
req.Vmax = 6;                       % [V]   saturation of the amplifier (plots, Simulink)
req.t  = linspace(0, 1.5, 1500)';   % [s]   simulation time of the steps (column)
req.d  = 0.5;                       % [V]   load step, only plotted by explore_poles / tune_poles
req.q  = 360/4096;                  % [deg] one encoder count
req.w_noise = 100;                  % [rad/s] chatter = max controller gain above this frequency
req.w  = 1e4;                       % weight of the penalty in the search (pp_search)
req.N_pid = 100;                    % [rad/s] derivative filter of the PID block in CNC_pid_ff.slx
                                    %         (used only to simulate the PID for the comparison)

%% 4. Run pid_tune.m and take the PID gains (only for the comparison and as start of design B)
% It runs inside the local function read_pid_tune, so its variables do not fill your workspace.
this_folder = fileparts(mfilename('fullpath'));            % .../pole_placement/utils
pid_file    = fullfile(this_folder, '..', '..', 'pid', 'pid_tune.m');
v = read_pid_tune(pid_file);

%% 5. Build the two motor models from the plant of parameters.m
P = read_parameters(fullfile(this_folder, '..', '..', '..', 'parameters.m'));
mot(1) = make_motor('3165', P.k_3165, P.tau_3165, v.pid_3165);
mot(2) = make_motor('3166', P.k_3166, P.tau_3166, v.pid_3166);

% two guide lines drawn by explore_poles (they are not requirements)
req.p_max  = 3/max(mot(1).tau, mot(2).tau);
req.wn_max = 1.5/max(mot(1).tau, mot(2).tau);
end

%% ---------------- local functions (only this file can call them) ----------------
function m = make_motor(name, k, tau, Cpid)
% Model of one motor:  tau*theta'' + theta' = b*u,   b = -k*180/pi
% k is in rad/(V s); 180/pi converts to degrees; the minus sign is the encoder direction.
b = -k*180/pi;
m.name = name;   m.k = k;   m.tau = tau;   m.b = b;

% state x = [theta; omega]:   theta' = omega,   omega' = -omega/tau + (b/tau)*u
m.A = [0, 1;
       0, -1/tau];
m.B = [0;
       b/tau];
m.C = [1, 0];                         % only the angle is measured
m.G = ss(m.A, m.B, m.C, 0);

% integral state added: z = [theta; omega; eI],  eI' = r - theta  (r = 0 for the design)
m.Ai = [m.A,  [0; 0];
        -m.C,  0   ];
m.Bi = [m.B;
        0  ];

% PID of pid_tune.m. With r = 0 it is the state feedback u = -[Kp, Kd, -Ki]*z,
% so its closed-loop poles are the eigenvalues of Ai - Bi*[Kp, Kd, -Ki].
m.Cpid  = Cpid;
K_pid   = [Cpid.Kp, Cpid.Kd, -Cpid.Ki];
m.p_pid = eig(m.Ai - m.Bi*K_pid);
end

function v = read_pid_tune(pid_file)
% Runs pid_tune.m here (its "clear" only clears this small function).
run(pid_file);
v.pid_3165 = contr_3165;
v.pid_3166 = contr_3166;
end

function P = read_parameters(params_file)
% Runs parameters.m here and copies the plant model the controller is designed on.
run(params_file);
P.k_3165 = k_3165_load;    P.tau_3165 = tau_3165_load;
P.k_3166 = k_3166_load;    P.tau_3166 = tau_3166_load;
end
