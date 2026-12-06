%% PARAMETERS - static constants of the CNC plotter (no computations here)
% Loaded by every script with run('../parameters.m') (from a scripts/ subfolder).
% Nothing here is tuned: only datasheet values and identification results.

%% 1. Motor + gearbox (Quanser SRV02 datasheet, high-gear configuration)
Rm = 2.6;              % Armature resistance [Ohm]
Lm = 0.18e-3;          % Armature inductance [H]

kt = 7.68e-3;          % Torque constant [N*m/A]
km = 7.68e-3;          % Back-EMF constant [V/(rad/s)]

Kg = 70;               % Total gear ratio [-]
nm = 0.69;             % Motor efficiency [-]
ng = 0.90;             % Gearbox efficiency [-]

Jm_rotor = 3.9e-7;     % Rotor inertia, motor side [kg*m^2]
Jeq      = 2.087e-3;   % Equivalent inertia, load side [kg*m^2]
beta_eq  = 0.015;      % Equivalent viscous friction, load side [N*m*s/rad]

%% 2. Limits
fmax      = 50;        % Maximum input frequency [Hz]
Imax      = 1;         % Maximum continuous current [A]
omega_max = 628.3;     % Maximum motor speed [rad/s]
Vmax      = 6;         % Voltage saturation used in the Simulink models [V]

%% 3. Four-bar linkage
m = 0.065;             % Link mass [kg]
l = 0.127;             % Link length, all four links are equal [m]

%% 4. Identified models: G(s) = k / (s*(tau*s + 1)),  k in [rad/(V*s)], tau in [s]
% Results of model_id/identification.m (periodic multisine, procest 'P1I').
% "noload" = motor alone, "load" = four-bar linkage attached.
w_id = [5.50 51.05];   % band excited by the multisine [rad/s]: the model is valid only here
k_3165_noload   = 1.601288977178586;
tau_3165_noload = 0.020622907170894;
k_3166_noload   = 1.528072828084566;
tau_3166_noload = 0.021821915834148;

k_3165_load     = 1.436697278373122;
tau_3165_load   = 0.037421535883333;
k_3166_load     = 1.381159339691515;
tau_3166_load   = 0.038119941238613;

%% 5. Model with separated Coulomb friction (model_id/fit_friction.m, mean of the two seeds)
% Same data and structure as section 4, plus Coulomb friction as input voltage and an input delay:
%   tau*dw = -w + k*(u(t - Td) - Vc*tanh(w/w_eps))
% k is higher than k_load because here the friction is not absorbed in the linear part.
k_3165_fric = 1.78;   tau_3165_fric = 0.0435;   Vc_3165_fric = 0.12;   % Vc [V]
k_3166_fric = 1.74;   tau_3166_fric = 0.0451;   Vc_3166_fric = 0.14;
Td_fric = 0.0035;     % pure input delay [s] (ZOH of the 2 ms controller excluded)
w_eps   = 0.02;       % [rad/s] width of the smooth sign (tanh); results insensitive in 0.005-0.05

%% 6. Plant used in simulation
% Controller, observers and feedforward use *_load (the model we know).
% The simulated motor uses *_plant, so model and "real" plant differ as on the bench: linear,
% with k/tau of section 5 as a realistic error on the parameters, the delay Td and the ZOH of
% the 2 ms controller (setup_tools/set_sim_plant.m). Coulomb friction off (Vc = 0): the friction
% compensator is evaluated only on the robot.
Ts_ctrl = 0.002;           % [s] sample time of the controller (ZOH at the motor input)
use_real_plant = true;     % true -> linear part of section 5 + delay, false -> plant equal to the model

if use_real_plant
    k_3165_plant = k_3165_fric;   tau_3165_plant = tau_3165_fric;   Td_3165 = Td_fric;   Vc_3165 = 0;
    k_3166_plant = k_3166_fric;   tau_3166_plant = tau_3166_fric;   Td_3166 = Td_fric;   Vc_3166 = 0;
else
    k_3165_plant = k_3165_load;   tau_3165_plant = tau_3165_load;   Td_3165 = 0;   Vc_3165 = 0;
    k_3166_plant = k_3166_load;   tau_3166_plant = tau_3166_load;   Td_3166 = 0;   Vc_3166 = 0;
end

%% 7. Friction compensator of the controllers (independent of use_real_plant)
% u_comp = -(Vc_ff*tanh(w_ref/w_eps) - bv*w_ref): adds the Coulomb friction and removes the
% viscous part that the linear feedforward already gives (k_load identified with friction inside).
Vc_3165_ff = Vc_3165_fric;   bv_3165 = 1/k_3165_load - 1/k_3165_fric;   % bv [V/(rad/s)]
Vc_3166_ff = Vc_3166_fric;   bv_3166 = 1/k_3166_load - 1/k_3166_fric;

%% 7b. Feedforward lead (setup_tools/add_ff_lead.m)
% Feedforward and friction compensator read the reference T_ff ahead, so that the voltage reaches
% the motor in time: T_ff = loop delay = Td_fric + ZOH of the 2 ms controller. 0 = no lead.
if ~exist('T_ff', 'var'), T_ff = Td_fric + 0.002/2; end   % [s]

%% 8. Test switches (blocks added by setup_tools/add_test_switches.m)
% Default values only if not set yet: a value written in the command window (ff_on = 0) is kept.
% setup.m sets them from setup_cfg.test; run_and_save stores them in every run.
if ~exist('ff_on', 'var'),      ff_on      = 1; end   % feedforward: 1 on, 0 off
if ~exist('fc_on', 'var'),      fc_on      = 0; end   % friction compensator (section 7): 1 on, 0 off
if ~exist('d_amp_3165', 'var'), d_amp_3165 = 0; end   % input disturbance on motor 3165 [V] (0 = none)
if ~exist('d_amp_3166', 'var'), d_amp_3166 = 0; end   % input disturbance on motor 3166 [V]
if ~exist('d_time', 'var'),     d_time     = 5; end   % time of the disturbance step [s]

%% 9. PP models (origin/riky) and MPC scripts (origin/giulz) - to remove when the
% friction compensator is the same for every controller
% Stribeck of the simulated plant: friction = [Vc + (Vs - Vc) exp(-(w/ws)^2)] tanh(w/w_eps)
ws_plant = 0.05;                                   % [rad/s] Stribeck speed
Vs_3165 = 0;  Vs_3166 = 0;                         % no friction in the simulated plant
% friction feedforward of the PP: u_ff = ff_scale*[Vc + (Vs - Vc) exp(-(w/ws)^2)]*tanh(w/w_eps)
ff_scale = 0.5;        % [-] 0 = off, 1 = full identified friction
ff_lead  = 0.004;      % [s] reference speed taken ahead
