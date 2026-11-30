function [Qw, Eyw] = refWindow(t, Qref, Eyflat, N, Ts)
%#codegen
% MATLAB Function block: preview window r_{k+1} ... r_{k+N} for the MPC.
%   t      : time [s] (input port, from the Digital Clock);  Ts: sample time (parameter, non-tunable)
%   Qref   = REF_q   [2 x n]  joint reference [rad]
%   Eyflat = REF_Ey  [4 x n]  contour/lag maps Ey = [n'; t']*J, column-major
%   N      = mpc horizon
%   (Qref, Eyflat, N: declare them as PARAMETERS in the Ports and Data Manager)
% Outputs, one column per horizon step j = 1..N:
%   Qw [2xN] joint reference,  Eyw [4xN] (reshape column j to 2x2 to get Ey_{k+j})
k   = round(t/Ts);                 % sample index (0-based) from the time
nS  = size(Qref, 2);
idx = min(k + (2:N+1), nS);
Qw  = Qref(:, idx);
Eyw = Eyflat(:, idx);
end
