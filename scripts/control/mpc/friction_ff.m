function u_ff = friction_ff(t, REF_qd, ff, sgn, Ts)
%#codegen
% Friction feedforward from the REFERENCE joint speed (static + Coulomb, Stribeck).
%   u_ff_i = sgn_i * scale * [Vc + (Vs - Vc) exp(-(w/ws)^2)] * tanh(w/eps),  w = motor speed
% t: time [s];  REF_qd [2 x n] reference joint speed [rad/s] (prepare_mpc)
% ff: struct with fields scale, Vc[1x2], Vs[1x2], ws, eps, lead (samples)
k   = round(t/Ts);
i   = min(k + 1 + ff.lead, size(REF_qd, 2));   % reference speed slightly ahead (actuator delay)
u_ff = zeros(2, 1);
for m = 1:2
    w = sgn(m)*REF_qd(m, i);                  % motor speed (V > 0 -> w > 0)
    F = (ff.Vc(m) + (ff.Vs(m) - ff.Vc(m))*exp(-(w/ff.ws)^2)) * tanh(w/ff.eps);
    u_ff(m) = ff.scale * F;                   % voltage with the sign of the motor speed
end
end
