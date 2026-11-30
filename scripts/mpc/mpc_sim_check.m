%% MPC_SIM_CHECK - closed-loop test of the MPC in plain MATLAB (no Simulink)
% Uses exactly the same functions as the Simulink blocks (refWindow, kalman_step,
% mpc_step, friction_ff) on a "realistic" plant: *_plant gains, input delay Td,
% static + Coulomb friction (Stribeck), encoder quantization, optional step disturbance.
% Run prepare_mpc.m first (it leaves everything needed in the workspace).
% Set ff.scale = 0 before running to compare without friction feedforward.

if ~exist('Fq', 'var') || ~exist('REF_qd', 'var')
    error('Run prepare_mpc.m first.');
end

%% Settings
step_dist = false;    % 0.5 V input step on motor 3165 at t = 5 s
REST      = 1000;     % samples simulated after the end of the trajectory (robot at rest)
nsub      = 20;       % plant integration sub-steps per sample

kp  = [k_3165_plant, k_3166_plant];   taup = [tau_3165_plant, tau_3166_plant];
Td  = [Td_3165, Td_3166];             Vcp  = [Vc_3165, Vc_3166];
if exist('Vs_3165', 'var'), Vsp = [Vs_3165, Vs_3166]; else, Vsp = Vcp; end
if ~exist('ws_plant', 'var'), ws_plant = 0.05; end
h = Ts/nsub;  nd = round(Td/h);  qdeg = 360/4096;

%% Simulation
clear kalman_step                          % reset the persistent filter state
nT = n + REST;
q = [0; 0];  wk = [0; 0];  ubuf = zeros(2, max(nd) + 1);  u_prev = [0; 0];
Q = zeros(2, nT);  U = zeros(2, nT);  UF = zeros(2, nT);  IT = zeros(1, nT);  TQP = zeros(1, nT);
for k = 0:nT-1
    t = k*Ts;
    y = deg2rad(qdeg*round(rad2deg(q)/qdeg));                       % quantized encoder [rad]
    [xhat, dhat] = kalman_step(y, u_prev, Aa, Ba, Ca, x0, L);
    [Qw, Eyw]    = refWindow(t, Qref, Eyflat, N, Ts);
    [u_mpc, it, tq] = mpc_step(Qw, Eyw, xhat, dhat, u_prev, Fq, Gq, umax, Dm, E0, qp_iter, w);
    uff = friction_ff(t, REF_qd, ff, sgn, Ts);
    u   = min(max(u_mpc + uff, -Vmax), Vmax);                       % Add FF + Saturation
    dist = [0; 0];
    if step_dist && t >= 5, dist(1) = 0.5; end
    for s = 1:nsub
        ubuf = [u, ubuf(:, 1:end-1)];
        for i = 1:2
            wm = sgn(i)*wk(i);                                       % motor speed
            F  = (Vcp(i) + (Vsp(i) - Vcp(i))*exp(-(wm/ws_plant)^2))*tanh(wm/w_eps);
            wm = wm + h*(kp(i)*(ubuf(i, nd(i)+1) + dist(i) - F) - wm)/taup(i);
            wk(i) = sgn(i)*wm;
        end
        q = q + h*wk;
    end
    Q(:, k+1) = q;  U(:, k+1) = u;  UF(:, k+1) = uff;  IT(k+1) = it;  TQP(k+1) = tq;
    u_prev = u - uff;                                                % Remove FF -> Unit Delay
end

%% Errors with the exact FK
P = zeros(2, nT);
for k = 1:nT, P(:,k) = FK_classic(Q(1,k), Q(2,k), l); end
Pref = REF_p(:, 1:n);
mov  = round(topts.T_app/Ts) + 1 : n;                                % path only (no approach, no rest)
e_cont = zeros(1, numel(mov));
for j = 1:numel(mov), e_cont(j) = min(vecnorm(Pref - P(:, mov(j)))); end
e_track = vecnorm(P(:, mov) - Pref(:, mov));
rest = nT-500:nT;
fprintf('\n--- MPC closed loop (%s, ff.scale = %.2f) ---\n', ref.shape, ff.scale);
fprintf('contour error : RMS %.3f mm, max %.3f mm\n', 1e3*sqrt(mean(e_cont.^2)), 1e3*max(e_cont));
fprintf('tracking error: RMS %.3f mm, max %.3f mm\n', 1e3*sqrt(mean(e_track.^2)), 1e3*max(e_track));
fprintf('input chatter std(du) %.3f V, at rest peak-to-peak %.3f V, |u| max %.2f V\n', ...
        std(reshape(diff(U, 1, 2), [], 1)), max(max(U(:,rest), [], 2) - min(U(:,rest), [], 2)), max(abs(U(:))));
fprintf('QP: max %d active-set iterations, time mean %.3f ms / max %.3f ms\n', ...
        max(IT), 1e3*mean(TQP(2:end)), 1e3*max(TQP(2:end)));

tt = (0:nT-1)*Ts;
figure('Name', 'MPC closed-loop check');
subplot(2,2,1); plot(Pref(1,:)*1e3, Pref(2,:)*1e3, 'k', P(1,:)*1e3, P(2,:)*1e3, 'r--');
axis equal; grid on; xlabel('x [mm]'); ylabel('y [mm]'); legend('reference', 'pen'); title('Path');
subplot(2,2,2); plot(tt(mov), e_cont*1e3, tt(mov), e_track*1e3); grid on;
xlabel('t [s]'); ylabel('[mm]'); legend('contour', 'tracking'); title('Errors');
subplot(2,2,3); plot(tt, U, '-', tt, UF, ':'); grid on; xlabel('t [s]'); ylabel('[V]');
legend('u_{3165}', 'u_{3166}', 'u_{ff,3165}', 'u_{ff,3166}'); title('Input (dotted: friction FF)');
subplot(2,2,4); plot(tt, IT); grid on; xlabel('t [s]'); title('QP active-set iterations');
