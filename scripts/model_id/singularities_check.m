%% SINGULARITIES OF THE FOUR-BAR LINKAGE (joint space and Cartesian space)
% Requires FK_classic.m (run kinematics.m first).
%
% Loop-closure constraints |C-B| = l, |C-D| = l, differentiated in time:
%   Jx * dC = Jq * dq,   Jx = [(C-B)'; (C-D)'],
%   Jq = diag((C-B)'*dB/dphi, (C-D)'*dD/dtheta)
% Serial left  : Jq(1,1) = 0 -> link BC aligned with AB (left arm stretched/folded)
% Serial right : Jq(2,2) = 0 -> link DC aligned with ED (right arm stretched/folded)
% Parallel     : det(Jx) = 0, B ~= D -> B, C, D aligned (|BD| = 2l)
% Degenerate   : B = D -> C is undetermined (it can rotate around B = D)
%
% Geometry:
% A = (0,0), E = (2*l,0)
% B = l*[cos(phi); sin(phi)]
% D = [2*l-l*sin(theta); l*cos(theta)]

clear; clc; close all;
run('../parameters.m');

%% 1. Joint-space grid
N = 601;
g = linspace(-pi, pi, N);
[PH, TH] = meshgrid(g, g);

%% 2. Mechanism geometry
Bx = l*cos(PH);
By = l*sin(PH);

Dx = 2*l - l*sin(TH);
Dy = l*cos(TH);

dx = Dx - Bx;
dy = Dy - By;

s2 = (dx.^2 + dy.^2)/l^2;

% Valid circle intersection, excluding B = D.
valid = s2 <= 4 + 1e-9 & s2 > 1e-10;

% Forward kinematics: "+" branch.
s = l*sqrt(s2);
h = l*sqrt(max(1 - s2/4, 0));

Cx = (Bx + Dx)/2 - h.*dy./s;
Cy = (By + Dy)/2 + h.*dx./s;

Cx(~valid) = NaN;
Cy(~valid) = NaN;

%% 3. Constraint singularity factors
u1x = Cx - Bx;
u1y = Cy - By;

u2x = Cx - Dx;
u2y = Cy - Dy;

% Diagonal terms of Jq.
S1 = (u1x.*(-l*sin(PH)) + ...
      u1y.*( l*cos(PH)))/l^2;

S2 = (u2x.*(-l*cos(TH)) + ...
      u2y.*(-l*sin(TH)))/l^2;

% det(Jx)/l^2.
P = (u1x.*u2y - u1y.*u2x)/l^2;

S1(~valid) = NaN;
S2(~valid) = NaN;
P(~valid)  = NaN;

%% 4. Extract singularity curves
Q_left  = get_curves(g, S1, 0);
Q_right = get_curves(g, S2, 0);

% Ordinary parallel singularity: |BD| = 2*l.
Q_parallel = get_curves(g, s2, 4);

% Degenerate configuration B = D:
% phi = 0, theta = pi/2.
q_degenerate = [0, pi/2];

%% 5. Map serial singularities into Cartesian space
X_left  = map_to_cartesian(Q_left,  l);
X_right = map_to_cartesian(Q_right, l);

% Ordinary parallel singularity:
% C is the midpoint of B and D.
% This avoids numerical issues in FK at h = 0.
X_parallel = map_parallel_midpoint(Q_parallel, l);

% Degenerate Cartesian locus:
% B = D = (l,0); C can be anywhere on the circle
% of radius l centred at (l,0).
alpha = linspace(0, 2*pi, 500);
X_degenerate = [l + l*cos(alpha(:)), l*sin(alpha(:))];

%% 5b. Safe joint margin, valid for BOTH joints at the same time
% Largest square around home  |phi| <= q_safe  and  |theta| <= q_safe  that contains no
% singularity: q_safe is the smallest distance of a singular configuration from home,
% measured as max(|phi|, |theta|) (both joints can be at their limit together).
% Inside the square the forward kinematics exists and both Jacobians are invertible.
sets  = {Q_left, Q_right, Q_parallel, q_degenerate};
types = {'serial left', 'serial right', 'parallel (B,C,D aligned)', 'degenerate (B = D)'};
d     = inf(1, 4);                  % [rad] distance of each type from home
q_at  = nan(4, 2);                  % [rad] nearest singular configuration of each type
for k = 1:4
    Q = sets{k};
    Q = Q(all(isfinite(Q), 2), :);  % drop the NaN separators
    if isempty(Q), continue; end
    [d(k), j]  = min(max(abs(Q), [], 2));
    q_at(k, :) = Q(j, :);
end
[q_safe, k_min] = min(d);

q_lim = 20;                         % [deg] joint limit used for the trajectories
fprintf('SAFE JOINT MARGIN (both joints together, from home)\n');
fprintf('%-26s %10s %22s\n', 'singularity', 'margin', 'nearest [phi, theta]');
for k = 1:4
    fprintf('%-26s %7.1f deg   [%6.1f, %6.1f] deg\n', types{k}, rad2deg(d(k)), rad2deg(q_at(k, :)));
end
fprintf('=> |phi| and |theta| must stay below %.1f deg (limited by: %s)\n', ...
        rad2deg(q_safe), types{k_min});
fprintf('   joint limit %g deg: margin left %.1f deg\n', q_lim, rad2deg(q_safe) - q_lim);

%% 5c. Singularity-free region around home (green in the plots)
% Grid points where S1, S2, P keep their sign of home (S1 = S2 = P = 1), connected to home
% (flood fill on the grid from home): a path cannot leave it without crossing a singularity.
same = valid & S1 > 0 & S2 > 0 & P > 0;
[~, i0] = min(abs(g));
W = false(size(same));  W(i0, i0) = true;
while true
    Wn = same & conv2(double(W), ones(3), 'same') > 0;
    if isequal(Wn, W), break, end
    W = Wn;
end
W_C = fk_rows([PH(W), TH(W)], l);                % tip of every point of the region
green = [0.80 0.95 0.80];

%% 6. Joint-space plot
figure('Name', 'Singularities - Joint Space');
hold on; grid on;

hW = imagesc(g, g, ones([size(W) 3]).*reshape(green, 1, 1, 3));
set(hW, 'AlphaData', 0.8*W);
set(gca, 'YDir', 'normal');
fill(NaN, NaN, green, 'EdgeColor', 'none', ...
    'DisplayName', 'Singularity-free region');                     % legend entry only

plot(Q_left(:,1), Q_left(:,2), ...
    'b-', 'LineWidth', 1.5, ...
    'DisplayName', 'Serial: left');

plot(Q_right(:,1), Q_right(:,2), ...
    'g-', 'LineWidth', 1.5, ...
    'DisplayName', 'Serial: right');

plot(Q_parallel(:,1), Q_parallel(:,2), ...
    'r-', 'LineWidth', 1.5, ...
    'DisplayName', 'Parallel: B,C,D aligned');

plot(q_degenerate(1), q_degenerate(2), ...
    'cp', 'MarkerSize', 16, 'MarkerFaceColor', 'c', ...
    'DisplayName', 'Degenerate: B = D');

plot(0, 0, 'ko', 'MarkerFaceColor', 'y', ...
    'DisplayName', 'Home');

xlabel('\phi [rad]');
ylabel('\theta [rad]');
title('Singularities - Joint Space');
axis equal;
xlim([-pi pi]);
ylim([-pi pi]);
legend('Location', 'best');

%% 7. Cartesian-space plot
figure('Name', 'Singularities - Cartesian Space');
hold on; grid on;

plot(W_C(:,1), W_C(:,2), '.', 'Color', green, 'MarkerSize', 4, 'HandleVisibility', 'off');
fill(NaN, NaN, green, 'EdgeColor', 'none', ...
    'DisplayName', 'Singularity-free region (tip)');               % legend entry only

plot(X_left(:,1), X_left(:,2), ...
    'b-', 'LineWidth', 1.5, ...
    'DisplayName', 'Serial: left');

plot(X_right(:,1), X_right(:,2), ...
    'g-', 'LineWidth', 1.5, ...
    'DisplayName', 'Serial: right');

plot(X_parallel(:,1), X_parallel(:,2), ...
    'r-', 'LineWidth', 1.5, ...
    'DisplayName', 'Parallel: midpoint of BD');

plot(X_degenerate(:,1), X_degenerate(:,2), ...
    'c--', 'LineWidth', 2, ...
    'DisplayName', 'B = D: possible positions of C');

plot([0 l l 2*l 2*l], [0 0 l l 0], ...
    'k-o', 'LineWidth', 1.5, ...
    'MarkerFaceColor', 'k', ...
    'DisplayName', 'Home mechanism');

xlabel('x_C [m]');
ylabel('y_C [m]');
title('Singularities - Cartesian Space');
axis equal;
legend('Location', 'best');

%% 8. Tested path inside the safety region (choose the path here)
% traj_sel: any path of scripts/trajectory
%   - a path file, function of time:  'square_single', 'circle_single', 'traj_sequence', ...
%     (every file [x, y, vx, vy, ax, ay] = name(t) of the folder; t < 0 = query, x = length)
%   - its number of traj_select.m:    1 .. 9
%   - a path of genera_traiettoria:   'prova_finale', 'saturazione_figure', ... or a cell
%                                     with options, e.g. {'quadrato', 'lato', 0.1}
% Checks: the joints stay in the safe square |phi|, |theta| <= q_safe (section 5b) and in
% the singularity-free region around home (S1, S2, P keep their sign of home: S1 = S2 = P = 1).
traj_sel   = 'prova_finale';
joint_zoom = 60;                    % [deg] half-width of the joint-space plot

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
addpath(fullfile(here, '..', 'trajectory'));

tr = load_path(traj_sel);                                       % t, x, y, nome
[q_tr, reach] = ik_home_branch(tr.x, tr.y, l);                  % [rad] [phi theta]
qd_tr  = rad2deg(q_tr);
in_sq  = all(abs(q_tr) <= q_safe, 2);
in_W   = reach & interp2(PH, TH, double(W), q_tr(:,1), q_tr(:,2), 'nearest', 0) > 0;
Q_all  = cell2mat(cellfun(@(Q) Q(all(isfinite(Q), 2), :), sets, 'UniformOutput', false)');
marg   = dist_to_set(q_tr, Q_all);                              % [deg]
[m_min, n_min] = min(marg);

fprintf('\nPATH ''%s'' (%.2f s)\n', tr.nome, tr.durata);
fprintf('  phi   (3165): %7.1f .. %6.1f deg\n', min(qd_tr(:,1)), max(qd_tr(:,1)));
fprintf('  theta (3166): %7.1f .. %6.1f deg\n', min(qd_tr(:,2)), max(qd_tr(:,2)));
fprintf('  safe square +-%.1f deg:        %s\n', rad2deg(q_safe), ...
        ok_text(in_sq, tr.t, sprintf('max |q| = %.1f deg', max(abs(qd_tr(:))))));
fprintf('  singularity-free region:      %s\n', ok_text(in_W, tr.t, ''));
fprintf('  min distance from a singularity: %.1f deg at t = %.2f s, [phi, theta] = [%.1f, %.1f] deg\n', ...
        m_min, tr.t(n_min), qd_tr(n_min, :));

figure('Name', 'Tested path - Joint Space');
hold on; grid on; box on;
gd = rad2deg(g);
hW = imagesc(gd, gd, ones([size(W) 3]).*reshape([0.80 0.95 0.80], 1, 1, 3));
set(hW, 'AlphaData', 0.8*W);
set(gca, 'YDir', 'normal');
fill(NaN, NaN, [0.80 0.95 0.80], 'EdgeColor', 'none', ...
    'DisplayName', 'Singularity-free region');                     % legend entry only
plot(rad2deg(Q_left(:,1)), rad2deg(Q_left(:,2)), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Serial: left');
plot(rad2deg(Q_right(:,1)), rad2deg(Q_right(:,2)), 'g-', 'LineWidth', 1.5, 'DisplayName', 'Serial: right');
plot(rad2deg(Q_parallel(:,1)), rad2deg(Q_parallel(:,2)), 'r-', 'LineWidth', 1.5, ...
    'DisplayName', 'Parallel: B,C,D aligned');
plot(qd_tr(:,1), qd_tr(:,2), 'Color', [0.2 0.2 0.2], 'LineWidth', 1.1, ...
    'DisplayName', ['Path ' strrep(tr.nome, '_', '\_')]);
rx = [min(qd_tr(:,1)) max(qd_tr(:,1))];  ry = [min(qd_tr(:,2)) max(qd_tr(:,2))];
plot(rx([1 2 2 1 1]), ry([1 1 2 2 1]), 'm--', 'LineWidth', 1.3, ...
    'DisplayName', sprintf('Joint range: \\phi %.1f..%.1f, \\theta %.1f..%.1f deg', rx, ry));
plot(qd_tr(n_min,1), qd_tr(n_min,2), 'mo', 'MarkerSize', 9, 'LineWidth', 1.5, ...
    'DisplayName', sprintf('Closest to a singularity (%.1f deg)', m_min));
plot(0, 0, 'ko', 'MarkerFaceColor', 'y', 'DisplayName', 'Home');
xlabel('\phi (3165) [deg]');
ylabel('\theta (3166) [deg]');
title(['Tested path - Joint Space: ' strrep(tr.nome, '_', '\_')]);
axis equal;
xlim(joint_zoom*[-1 1]);
ylim(joint_zoom*[-1 1]);
legend('Location', 'bestoutside');

%% 9. Tested path inside the safety region - Cartesian space
% Singularity-free region mapped with the forward kinematics: the tip must stay inside it.
figure('Name', 'Tested path - Cartesian Space');
hold on; grid on; box on;
plot(W_C(:,1), W_C(:,2), '.', 'Color', [0.80 0.95 0.80], 'MarkerSize', 4, ...
    'HandleVisibility', 'off');
fill(NaN, NaN, [0.80 0.95 0.80], 'EdgeColor', 'none', ...
    'DisplayName', 'Singularity-free region (tip)');               % legend entry only
plot(X_left(:,1), X_left(:,2), 'b-', 'LineWidth', 1.5, 'DisplayName', 'Serial: left');
plot(X_right(:,1), X_right(:,2), 'g-', 'LineWidth', 1.5, 'DisplayName', 'Serial: right');
plot(X_parallel(:,1), X_parallel(:,2), 'r-', 'LineWidth', 1.5, 'DisplayName', 'Parallel: midpoint of BD');
plot(tr.x, tr.y, 'm-', 'LineWidth', 1.3, 'DisplayName', ['Path ' strrep(tr.nome, '_', '\_')]);
plot([0 l l 2*l 2*l], [0 0 l l 0], 'k-o', 'LineWidth', 1.5, 'MarkerFaceColor', 'k', ...
    'DisplayName', 'Home mechanism');
xlabel('x_C [m]');
ylabel('y_C [m]');
title(['Tested path - Cartesian Space: ' strrep(tr.nome, '_', '\_')]);
axis equal;
legend('Location', 'bestoutside');

%% ---------------- Local functions ----------------

function Q = get_curves(g, F, level)
% Extract contour points in [phi, theta] coordinates.
% NaN rows separate disconnected curves.

    M = contourc(g, g, F, [level level]);
    Q = zeros(0,2);
    k = 1;

    while k < size(M,2)
        n = M(2,k);
        Q = [Q; M(:,k+1:k+n).'; NaN NaN]; %#ok<AGROW>
        k = k + n + 1;
    end
end


function XY = map_to_cartesian(Q, l)
% Map singularity curves to Cartesian space.
% Reject configurations outside the real workspace.

    XY = NaN(size(Q));

    for k = 1:size(Q,1)
        if ~all(isfinite(Q(k,:)))
            continue;
        end

        phi = Q(k,1);
        theta = Q(k,2);

        B = l*[cos(phi); sin(phi)];
        D = [2*l - l*sin(theta); l*cos(theta)];

        % Check circle-intersection feasibility.
        s2 = sum((D-B).^2)/l^2;

        if s2 > 4 + 1e-9 || s2 < 1e-10
            continue;
        end

        C = FK_classic(phi, theta, l);

        % Avoid plotting complex or non-finite coordinates.
        if isreal(C) && all(isfinite(C))
            XY(k,:) = C(:).';
        end
    end
end


function XY = map_parallel_midpoint(Q, l)
% For a parallel singularity, C is the midpoint of B and D.
% No square root is required, avoiding complex coordinates.

    XY = NaN(size(Q));

    for k = 1:size(Q,1)
        if ~all(isfinite(Q(k,:)))
            continue;
        end

        phi = Q(k,1);
        theta = Q(k,2);

        B = l*[cos(phi); sin(phi)];
        D = [2*l-l*sin(theta); l*cos(theta)];

        XY(k,:) = ((B+D)/2).';
    end
end


function tr = load_path(sel)
% Tip path as a struct with t, x, y, nome, durata. sel = number of traj_select.m, name of
% a path file of scripts/trajectory ([x, y, vx, vy, ax, ay] = name(t), t < 0 = query:
% x = length of the path) or name / cell of options of genera_traiettoria.
Ts = 0.002;
if isnumeric(sel)
    f = @(t) traj_select(t, sel);
    name = sprintf('traj_select %d', sel);
elseif (ischar(sel) || isstring(sel)) && exist(char(sel), 'file') == 2 ...
        && nargin(char(sel)) == 1 && nargout(char(sel)) == 6
    f = str2func(char(sel));
    name = char(sel);
else
    if ~iscell(sel), sel = {char(sel)}; end
    tr = genera_traiettoria(sel{:}, 'verifica', false);
    return
end
t_end = f(-1);                                   % query: length of the path [s]
t = (0:Ts:t_end)';
x = zeros(size(t));  y = zeros(size(t));
for n = 1:numel(t)
    [x(n), y(n)] = f(t(n));
end
tr = struct('nome', name, 'durata', t_end, 't', t, 'x', x, 'y', y);
end


function [q, reach] = ik_home_branch(x, y, l)
% Closed-form inverse kinematics, branch of home (C = (l,l) -> phi = theta = 0), as in
% genera_traiettoria. reach = false where C is farther than 2l from A or E.
dA = hypot(x(:), y(:));
dE = hypot(x(:) - 2*l, y(:));
reach = dA <= 2*l & dE <= 2*l;
phi = atan2(y(:), x(:)) - acos(min(dA/(2*l), 1));
th  = atan2(y(:), x(:) - 2*l) - acos(min(dE/(2*l), 1)) - pi/2;
q = [phi, th];
end


function C = fk_rows(q, l)
% Tip C ("+" branch, as in section 2) for the rows q = [phi theta] [rad]; NaN rows and
% configurations where the linkage does not close give NaN.
Bx = l*cos(q(:,1));  By = l*sin(q(:,1));
Dx = 2*l - l*sin(q(:,2));  Dy = l*cos(q(:,2));
dx = Dx - Bx;  dy = Dy - By;
s2 = (dx.^2 + dy.^2)/l^2;
s  = l*sqrt(s2);  h = l*sqrt(max(1 - s2/4, 0));
C  = [(Bx + Dx)/2 - h.*dy./s, (By + Dy)/2 + h.*dx./s];
C(~(s2 <= 4 + 1e-9 & s2 > 1e-10), :) = NaN;
end


function m = dist_to_set(q, Q)
% Distance [deg] of every row of q [rad] from the nearest point of Q [rad]
% (Euclidean in the phi-theta plane), in blocks to limit the memory.
qd = rad2deg(q);  Qd = rad2deg(Q);
m  = zeros(size(qd, 1), 1);
blk = 200;
for i = 1:blk:size(qd, 1)
    idx = i:min(i + blk - 1, size(qd, 1));
    d2  = (qd(idx, 1) - Qd(:, 1).').^2 + (qd(idx, 2) - Qd(:, 2).').^2;
    m(idx) = sqrt(min(d2, [], 2));
end
end


function s = ok_text(inside, t, extra)
% 'inside' or the first time the path leaves the region
if all(inside)
    s = 'inside';
else
    s = sprintf('OUTSIDE from t = %.2f s (%.1f%% of the samples)', t(find(~inside, 1)), ...
                100*mean(~inside));
end
if ~isempty(extra), s = [s ', ' extra]; end
end