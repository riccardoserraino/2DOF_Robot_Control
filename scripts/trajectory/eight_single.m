function [x, y, vx, vy, ax, ay] = eight_single(t)
% EIGHT_SINGLE  Figure eight (infinity sign) for the tip C, one speed, for a MATLAB Function block.
%   1. t < t_app          : straight line from home to the start point (no step)
%   2. t < t_app + t_wait : stop at the start point
%   3. then               : laps; the curve parameter follows a quintic time law over each
%                           lap (zero speed and acceleration at the start of every lap)
%
% SHAPE (Lissajous curve 1:2, centred at c, long axis along x; rot turns it if needed)
%   p = c + R(rot)*[Ax sin(th); Ay sin(2 th)],   th = 0 -> 2 pi in one lap
%   th = 0 is the crossing point at the centre: every lap starts and ends there.
%   Velocity and acceleration are the exact derivatives (chain rule in th):
%     v = R*dp/dth * th',   a = R*(d2p/dth2 * th'^2 + dp/dth * th'')
% HORIZONTAL (rot = 0): the lobes are left and right of the centre. It loads motor 3165
% more than 3166 (at 6 V on 3165, 3166 is at 3.9 V); rot = 27 gives equal peak voltages.
% SIZE: 84 x 60 mm -> joints within 16.0 / 19.6 deg (circle of the benchmark: 19.7 deg).
% Speeds for the benchmark (row "eight" of traj_sequence.m): check_trajectory.m, traj_id = 8.

%% Settings (change here)
speed  = 1;                 % [-] 1 = one lap in T0; 2 = twice as fast (acceleration x4)
T0     = 4;                 % [s] lap time at speed = 1
Ax     = 0.042;             % [m] half width of the eight (along x)
Ay     = 0.030;             % [m] height of each lobe (along y)
rot    = 0;                 % [deg] 0 = horizontal (27 = same peak voltage on both motors)
c      = [0.127; 0.127];    % [m] centre (crossing point) of the eight
home   = [0.127; 0.127];    % [m] tip position at t = 0
t_app  = 1.0;               % [s] time of the approach home -> start point
t_wait = 0.5;               % [s] stop at the start point before the laps
n_laps = 2;                 % number of laps, then stop at the start point
t_tail = 0.5;               % [s] still time after the last lap
ccw    = true;              % true = right lobe counter-clockwise

%% Query (t < 0, never used by Simulink, only by check_trajectory.m / traj_select(-1, id)):
%   x = Stop Time to set, y = start of the laps, vx = lap time, vy = speed, ax = end of the motion
T  = T0/speed;                              % [s] lap time
t0 = t_app + t_wait;                        % [s] start of the laps
if t < 0
    x = t0 + n_laps*T + t_tail;  y = t0;  vx = T;  vy = speed;  ax = t0 + n_laps*T;  ay = 0;
    return
end

%% Approach, stop, laps
R  = [cosd(rot), -sind(rot); sind(rot), cosd(rot)];   % rotation of the eight
P0 = c;                                     % start point: the crossing at the centre
tl = t - t_app - t_wait;                    % time since the start of the laps
if t < t_app
    [p, v, a] = quintic(home, P0, t, t_app);
elseif tl < 0 || tl >= n_laps*T
    p = P0;  v = [0; 0];  a = [0; 0];
else
    f     = mod(tl, T)/T;                   % 0 -> 1 inside the lap
    sig   = 10*f^3 - 15*f^4 + 6*f^5;
    dsig  = (30*f^2 - 60*f^3 + 30*f^4)/T;
    ddsig = (60*f - 180*f^2 + 120*f^3)/T^2;
    if ccw, dirn = 1; else, dirn = -1; end
    th   = dirn*2*pi*sig;                   % curve parameter [rad]
    dth  = dirn*2*pi*dsig;                  % its speed [rad/s]
    ddth = dirn*2*pi*ddsig;                 % its acceleration [rad/s^2]
    dp   = [Ax*cos(th);  2*Ay*cos(2*th)];   % dp/dth
    d2p  = [-Ax*sin(th); -4*Ay*sin(2*th)];  % d2p/dth2
    p = c + R*[Ax*sin(th); Ay*sin(2*th)];
    v = R*dp*dth;
    a = R*(d2p*dth^2 + dp*ddth);
end
x = p(1);  y = p(2);  vx = v(1);  vy = v(2);  ax = a(1);  ay = a(2);
end

%% ---------------- local function ----------------
function [p, v, a] = quintic(A, B, tk, Tk)
% Straight line A -> B in Tk seconds with zero speed and acceleration at both ends.
f     = min(max(tk/Tk, 0), 1);
sig   = 10*f^3 - 15*f^4 + 6*f^5;
dsig  = (30*f^2 - 60*f^3 + 30*f^4)/Tk;
ddsig = (60*f - 180*f^2 + 120*f^3)/Tk^2;
d = B - A;
p = A + sig*d;  v = dsig*d;  a = ddsig*d;
end
