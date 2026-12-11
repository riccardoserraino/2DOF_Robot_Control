%% FRICTION MODEL - motor model with separated Coulomb friction
% Same data as identification.m (multisine with linkage): estimation seed 30, validation seed 29.
% Model: dtheta = w,  tau*dw = -w + K*(u(t - Td) - Vc*tanh(w/w_eps) - off)
% Output-error fit with fminsearch; the residual is detrended every 2 s (integrator drift).
clear; clc;
here = fileparts(mfilename('fullpath'));          % scripts/model_id: paths work from any folder
run(fullfile(here, '..', 'parameters.m'));            % k_*_load, tau_*_load, w_eps
data_dir = [fullfile(here, '..', '..', 'data', 'id') filesep];
Ts = 0.002;  Td = 0.0035;  win = 1000;  % sample time [s], input delay [s], detrend window [samples]
opt = optimset('MaxFunEvals', 1000);

for m = {'3165', '3166'}
    k_lin = eval(['k_' m{1} '_load']);  tau_lin = eval(['tau_' m{1} '_load']);
    [u30, y30] = load_run(data_dir, m{1}, 30, Td);
    [u29, y29] = load_run(data_dir, m{1}, 29, Td);
    cost = @(p, u, y) fit_cost(p, u, y, Ts, w_eps, win);

    % friction model from three starting points (the result must not depend on them)
    P0 = [k_lin tau_lin 0.05 0;  k_lin tau_lin 0.15 0;  1.2*k_lin 1.2*tau_lin 0.10 0];
    P = zeros(3, 4);  J = zeros(3, 1);
    for i = 1:3
        P(i,:) = fminsearch(@(p) cost(p, u30, y30), P0(i,:), opt);  J(i) = cost(P(i,:), u30, y30);
    end
    [~, b] = min(J);  p = P(b,:);
    p29 = fminsearch(@(p) cost(p, u29, y29), p, opt);              % same fit on the other seed (spread)

    % linear model with the same criterion (Vc = 0), for comparison
    q = fminsearch(@(q) cost([q(1) q(2) 0 q(3)], u30, y30), [k_lin tau_lin 0], opt);
    q = [q(1) q(2) 0 q(3)];

    fprintf('\nMotor %s\n', m{1});
    fprintf('  starts:  K = %s   Vc = %s\n', mat2str(P(:,1)', 4), mat2str(P(:,3)', 3));
    fprintf('  friction model: K = %.3f  tau = %.1f ms  Vc = %.3f V  (seed 29 alone: K = %.3f  tau = %.1f ms  Vc = %.3f V)\n', ...
        p(1), 1e3*p(2), p(3), p29(1), 1e3*p29(2), p29(3));
    fprintf('  residual [deg]   estimation  validation\n');
    fprintf('    linear         %.3f       %.3f\n', rad2deg(sqrt(cost(q, u30, y30))), rad2deg(sqrt(cost(q, u29, y29))));
    fprintf('    with friction  %.3f       %.3f\n', rad2deg(sqrt(cost(p, u30, y30))), rad2deg(sqrt(cost(p, u29, y29))));
    pm = (p + p29)/2;                                               % mean of the two seeds -> parameters.m
    fprintf('  parameters.m (mean of the seeds):  k_%s_fric = %.2f;  tau_%s_fric = %.4f;  Vc_%s_fric = %.2f;   (bv = %.3f V/(rad/s))\n', ...
        m{1}, pm(1), m{1}, pm(2), m{1}, pm(3), 1/k_lin - 1/pm(1));
end

%% ---------------- Local functions ----------------
function [u, y] = load_run(data_dir, m, seed, Td)
    D = load(sprintf('%sdata_%s_seed%d_load.mat', data_dir, m, seed)).data;
    t = D(1,:)';
    u = interp1(t, D(2,:)', t - Td, 'linear', 0);   % input delayed by Td [V]
    y = -D(3,:)'*pi/180;                            % angle [rad], motor sign
end

function th = simulate(p, u, Ts, w_eps)
    % Euler integration with 4 substeps per sample
    K = p(1);  tau = p(2);  Vc = p(3);  off = p(4);  h = Ts/4;
    w = 0;  x = 0;  th = zeros(size(u));
    for i = 1:numel(u)
        th(i) = x;
        for k = 1:4
            w = w + h*(K*(u(i) - off - Vc*tanh(w/w_eps)) - w)/tau;
            x = x + h*w;
        end
    end
end

function J = fit_cost(p, u, y, Ts, w_eps, win)
    % mean square of simulated - measured angle, linear trend removed in each window
    if p(1) <= 0 || p(2) <= 0.005 || p(3) < 0, J = 1e3; return; end
    e = simulate(p, u, Ts, w_eps) - y;
    tt = (0:win-1)';  r = [];
    for i = 1:win:numel(e) - win + 1
        s = e(i:i+win-1);
        r = [r; s - polyval(polyfit(tt, s, 1), tt)]; %#ok<AGROW>
    end
    J = mean(r.^2);
end
