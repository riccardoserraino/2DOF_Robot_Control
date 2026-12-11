%% PID DESIGN + WORKSPACE LOADER
% Run before Model_pid_ff.slx / CNC_pid_ff.slx (setup.m runs it). No 'clear': trajectory and
% test switches already in the workspace are kept.
% Controller of the Simulink PID block: C(s) = Kp + Ki/s + Kd*N*s/(s + N)
clc; close all
here = fileparts(mfilename('fullpath'));
run(fullfile(here, '..', '..', 'parameters.m'));         % identified k, tau, delay, w_id

%% 1. Specifications (same for both motors)
wc  = 30;       % crossover [rad/s], at most w_id(2): above it the model was not identified
pm  = 60;       % phase margin [deg], delay included
n_N = 5;        % derivative filter N = n_N*wc [rad/s]
n_I = 5;        % integral zero Ki/Kp = wc/n_I [rad/s]
Ts  = 0.002;    % controller sample time (ZOH = Ts/2 of delay)
enc = 360/4096; % one encoder count [deg]

N_pid = n_N*wc;
wI    = wc/n_I;
if wc > w_id(2)
    warning('wc = %g rad/s is above the identified band (%g rad/s): the model is not reliable there.', wc, w_id(2));
end

%% 2. Design: L(j*wc) = 1 at angle -180 + pm, solved for Kp and Kd (C is linear in them)
s = tf('s');
w = logspace(-1, 4, 4000);
fprintf('wc %g rad/s, PM %g deg, N %g rad/s, Ki/Kp %g rad/s (identified band %g-%g rad/s)\n\n', ...
        wc, pm, N_pid, wI, w_id);
fprintf('motor   Kp       Ki       Kd        PM [deg]  GM [dB]  Ms     noise [V/count]  PM on plant\n');
for m = {'3165', '3166'}
    k   = eval(['k_'   m{1} '_load']);
    tau = eval(['tau_' m{1} '_load']);
    Td  = eval(['Td_'  m{1}]) + Ts/2;
    % identified model, output in encoder degrees (V > 0 gives a negative angle)
    G = tf(k*(-180/pi), [tau 1 0], 'InputDelay', Td);

    jw = 1j*wc;
    c  = exp(1j*deg2rad(-180 + pm)) / freqresp(G, wc);    % C(j*wc) needed
    a  = 1 + wI/jw;                                       % C = Kp*a + Kd*b at j*wc
    b  = N_pid*jw/(jw + N_pid);
    x  = [real(a) real(b); imag(a) imag(b)] \ [real(c); imag(c)];
    Kp = x(1);  Kd = x(2);  Ki = Kp*wI;
    if sign(Kd) ~= sign(Kp)
        warning('Motor %s: Kd has the wrong sign, the specs cannot be met with this N.', m{1});
    end

    % checks: margins, Ms, encoder noise on u, phase margin on the simulated plant
    C  = Kp + Ki/s + Kd*N_pid*s/(s + N_pid);
    L  = C*G;
    [gm, pm_r] = margin(L);
    Lw = squeeze(freqresp(L, w));
    Cw = squeeze(freqresp(C, w));
    Ms = max(abs(1./(1 + Lw)));
    noise = max(abs(Cw./(1 + Lw)))*enc;
    Gp = tf(eval(['k_' m{1} '_plant'])*(-180/pi), [eval(['tau_' m{1} '_plant']) 1 0], 'InputDelay', Td);
    [~, pm_p] = margin(C*Gp);
    fprintf('%s    %-8.4f %-8.4f %-9.5f %-9.1f %-8.1f %-6.2f %-16.3f %.1f\n', ...
            m{1}, Kp, Ki, Kd, pm_r, 20*log10(gm), Ms, noise, pm_p);

    %% 3. Gains used by the PID blocks in Simulink
    eval(['kp_' m{1} ' = Kp;  ki_' m{1} ' = Ki;  kd_' m{1} ' = Kd;']);
end
clear m k tau Td G jw c a b x Kp Ki Kd C L gm pm_r Lw Cw Ms noise Gp pm_p w s
