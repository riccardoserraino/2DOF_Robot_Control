%% KINEMATICS - forward kinematics, Jacobian and inverse kinematics of the four-bar linkage
% Geometry (A = (0,0), E = (2l,0), all links of length l):
%   B = l*[cos(phi); sin(phi)]                (left motor, angle phi)
%   D = [2l - l*sin(theta); l*cos(theta)]     (right motor, angle theta)
%   C = midpoint of BD + h * (unit vector perpendicular to BD)
% Generates FK_classic.m and J_classic.m (git-ignored): run this script first.
here = fileparts(mfilename('fullpath'));          % folder of kinematics.m
run(fullfile(here, '..', 'parameters.m'));

%% 1. Symbolic forward kinematics
syms phi_s theta_s l_s real

a = 2 - sin(theta_s) - cos(phi_s);       % (Dx - Bx)/l  -> BD/l = [a; b]
b = cos(theta_s) - sin(phi_s);           % (Dy - By)/l
s = sqrt(a^2 + b^2);                     % |BD| / l
h = l_s*sqrt(1 - s^2/4);                 % distance of C from the midpoint of BD

xc = l_s/2*(2 - sin(theta_s) + cos(phi_s)) - h*b/s;
yc = l_s/2*(cos(theta_s) + sin(phi_s))     + h*a/s;
p_sym = [xc; yc];

%% 2. Symbolic Jacobian J = dp/dq, q = [phi; theta]
J_sym = jacobian(p_sym, [phi_s, theta_s]);

%% 3. Generate standalone numerical functions
% Note: J = Jx^-1 * Jq, so det(J) = det(Jq)/det(Jx). det(J) = 0 only shows the
% serial singularities; the parallel ones (det(Jx) = 0) make J blow up.
% For this reason singularities_plot.m uses the constraint form (Jx, Jq).
matlabFunction(p_sym, 'Vars', {phi_s, theta_s, l_s}, 'File', 'FK_classic', 'Optimize', true);
matlabFunction(J_sym, 'Vars', {phi_s, theta_s, l_s}, 'File', 'J_classic',  'Optimize', true);
fprintf('FK_classic.m and J_classic.m generated.\n');

%% 4. Test forward kinematics and Jacobian at home (phi = theta = 0 -> C = (l, l))
p_home = FK_classic(0, 0, l);
J_home = J_classic(0, 0, l);

fprintf('\n--- HOME CONFIGURATION ---\n');
fprintf('x_C = %.6f m\n', p_home(1));
fprintf('y_C = %.6f m\n', p_home(2));
disp('Jacobian at home:');
disp(J_home);

%% 5. Test inverse kinematics
% The target must be inside the safe workspace (see singularities_plot.m).
% q0 = home: it lies in the safe zone and every needed pose is reachable from it
% without crossing a singularity.
p_des = [0.1; 0.08];
q0    = [0; 0];

[q_sol, p_check, position_error, exitflag] = inverse_kinematic(p_des, q0, l, 'iter');

fprintf('\n--- INVERSE KINEMATICS ---\n');
fprintf('phi   = %.6f rad = %.3f deg\n', q_sol(1), rad2deg(q_sol(1)));
fprintf('theta = %.6f rad = %.3f deg\n', q_sol(2), rad2deg(q_sol(2)));
fprintf('Achieved position: x = %.6f m, y = %.6f m\n', p_check(1), p_check(2));
fprintf('Position error = %.3e m\n', position_error);
fprintf('Solver exitflag = %d\n', exitflag);

if exitflag <= 0 || position_error > 1e-5
    warning('Convergence or position accuracy not achieved.');
end

%% 6. Superposition check: why summing the effect of each motor is not enough
% Superposition = move one motor at a time (the other one locked) and add the two motions of C:
%   p_sum(phi, theta) = p0 + [p(phi, 0) - p0] + [p(0, theta) - p0]
% It is exact only if the two effects are independent. Here the two arms are closed on the same
% point C (coupled robot): once phi has moved B, link BC is rotated and theta moves C differently.
% Two error measures, in mm:
%   pos_err  = |p_sum - p_exact|                           distance from the real pen
%   link_err = max(| |p_sum - B| - l |, | |p_sum - D| - l |)  how much a rigid link must stretch
% The first hand-made model (gamma formula, approximate single-motor motions) is also compared.
% Expected: corner (-20,-20) deg -> 8.3 mm (BC stretched 5.3 mm), gamma model 12.7 mm;
%           worst case in the box |q| <= 5 / 10 / 20 deg -> 0.09 / 0.72 / 8.31 mm.

p0  = FK_classic(0, 0, l);                               % home position of C
Bf  = @(phi)   l*[cos(phi); sin(phi)];                   % joint B
Df  = @(theta) [2*l - l*sin(theta); l*cos(theta)];      % joint D
% sum of the EXACT single-motor motions (the best a superposition model can do)
p_sum = @(phi, theta) p0 + (FK_classic(phi, 0, l) - p0) + (FK_classic(0, theta, l) - p0);
% first hand-made model: gamma = acos((1 - cos(phi))/2), so cos(gamma) = (1 - cos(phi))/2
p_gam = @(phi, theta) [l + l/2*(1 - cos(phi))/2 - l*sin(theta);
                       l + l*sin(phi) + l*(cos(theta) - 1)];

% 6a. One pose: the corner of the operating box closest to the singularity
q_t     = deg2rad([-20, -20]);                           % [phi, theta]
p_ex    = FK_classic(q_t(1), q_t(2), l);
p_s     = p_sum(q_t(1), q_t(2));
p_g     = p_gam(q_t(1), q_t(2));
len_BC  = norm(p_s - Bf(q_t(1))) - l;                    % stretch of BC needed by p_sum [m]
len_CD  = norm(p_s - Df(q_t(2))) - l;                    % stretch of CD needed by p_sum [m]

fprintf('\n--- SUPERPOSITION CHECK at phi = %.0f deg, theta = %.0f deg ---\n', rad2deg(q_t));
fprintf('exact C          = (%.1f, %.1f) mm\n', 1e3*p_ex);
fprintf('sum of motions   = (%.1f, %.1f) mm   error %.2f mm\n', 1e3*p_s, 1e3*norm(p_s - p_ex));
fprintf('   link BC stretched by %.2f mm, link CD by %.2f mm\n', 1e3*len_BC, 1e3*len_CD);
fprintf('gamma model      = (%.1f, %.1f) mm   error %.2f mm\n', 1e3*p_g, 1e3*norm(p_g - p_ex));

% 6b. Worst case over the box |phi|, |theta| <= b
b_list = [5 10 20];                                      % [deg] half-width of the box
N      = 41;                                             % grid points per joint
fprintf('\n%8s %14s %14s %14s\n', 'box', 'sum err [mm]', 'link err [mm]', 'gamma err [mm]');
for b = b_list
    g = deg2rad(linspace(-b, b, N));
    e_sum = 0;  e_link = 0;  e_gam = 0;
    for phi = g
        for theta = g
            pe  = FK_classic(phi, theta, l);
            ps  = p_sum(phi, theta);
            e_sum  = max(e_sum, norm(ps - pe));
            e_link = max([e_link, abs(norm(ps - Bf(phi)) - l), abs(norm(ps - Df(theta)) - l)]);
            e_gam  = max(e_gam, norm(p_gam(phi, theta) - pe));
        end
    end
    fprintf('%5g deg %14.2f %14.2f %14.2f\n', b, 1e3*e_sum, 1e3*e_link, 1e3*e_gam);
end

%% ---------------- Local functions (must stay at the end of a script) ----------------
function [q_sol, p_check, position_error, exitflag] = inverse_kinematic(p_des, q0, l, display_mode)
    % Numerical IK: solve FK(q) - p_des = 0 with fsolve, starting from q0
    err_fun = @(q) FK_classic(q(1), q(2), l) - p_des;
    opts = optimoptions('fsolve', 'Display', display_mode, ...
                        'FunctionTolerance', 1e-10, 'StepTolerance', 1e-10);
    [q_sol, ~, exitflag] = fsolve(err_fun, q0, opts);

    p_check        = FK_classic(q_sol(1), q_sol(2), l);
    position_error = norm(p_check - p_des);
end
