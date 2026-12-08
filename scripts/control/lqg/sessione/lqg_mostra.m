function r = lqg_mostra(file, nome, durata)
%LQG_MOSTRA  Indicatori rapidi e figura "Ultima prova LQG" di una prova salvata.
%   r = lqg_mostra(file)                 (nome e durata presi dal file)
%   r = lqg_mostra(file, nome, durata)
%   Figura: percorso XY (desiderato e reale), errore di inseguimento, tensioni ai motori
%   con i limiti di +-6 V e, per i gradini (_dist), il disturbo stimato d.
%   r = 'durata registrata | errore RMS e max | |u| max e tempo in saturazione'.

S = load(file);
if nargin < 2
    [~, nome] = fileparts(file);
end
if nargin < 3
    if isfield(S, 'traj'), durata = S.traj.durata; else, durata = NaN; end
end

[t, xr] = segnale(S, 'xc_real');  [~, yr] = segnale(S, 'yc_real');
if isempty(xr), [t, xr] = segnale(S, 'xc_sim');  [~, yr] = segnale(S, 'yc_sim'); end
[td, xd] = segnale(S, 'xc_des');  [~, yd] = segnale(S, 'yc_des');
[tu, u5] = segnale(S, 'u_3165');  [~, u6] = segnale(S, 'u_3166');
[tdh, d5] = segnale(S, 'disturb_3165_estim');  [~, d6] = segnale(S, 'disturb_3166_estim');

r = '';  e = [];
if ~isempty(t) && ~isempty(td)
    n  = min([numel(t), numel(xr), numel(yr)]);  t = t(1:n);
    xi = interp1(td, xd, t, 'linear', 'extrap');
    yi = interp1(td(1:numel(yd)), yd, t, 'linear', 'extrap');
    e  = 1e3*hypot(xr(1:n) - xi, yr(1:n) - yi);
    r  = sprintf('durata %.1f/%.1f s | errore RMS %.2f mm, max %.2f mm', t(end) - t(1), durata, ...
                 sqrt(mean(e.^2)), max(e));
    if t(end) - t(1) < durata - 0.5, r = [r ' | FERMATA PRIMA']; end
end
ok_u = ~isempty(u5) && numel(u6) >= numel(u5);
if ok_u
    u = [u5(:), u6(1:numel(u5))];
    r = sprintf('%s | |u| max %.2f / %.2f V, in saturazione %.0f%% / %.0f%%', r, max(abs(u)), ...
                100*mean(abs(u) > 5.95));
end

f = findobj('Type', 'figure', 'Tag', 'lqg_ultima');
if isempty(f), f = figure('Tag', 'lqg_ultima'); end
figure(f);  clf(f);  set(f, 'Name', ['Ultima prova LQG: ' nome], 'NumberTitle', 'off');

subplot(2, 2, [1 3]);
if ~isempty(td), plot(1e3*xd, 1e3*yd, 'k--'); hold on; end
if ~isempty(t), plot(1e3*xr(1:numel(t)), 1e3*yr(1:numel(t)), 'b'); end
axis equal; grid on; xlabel('x [mm]'); ylabel('y [mm]');
title(strrep(nome, '_', '\_')); legend('desiderata', 'reale');

subplot(2, 2, 2);
if ~isempty(e), plot(t - t(1), e); end
grid on; ylabel('errore [mm]'); title('errore di inseguimento');

subplot(2, 2, 4);
if ok_u
    plot(tu - tu(1), u5, tu - tu(1), u6(1:numel(tu)));  hold on;
    plot(tu([1 end]) - tu(1), [6 6], 'k:', tu([1 end]) - tu(1), [-6 -6], 'k:', 'HandleVisibility', 'off');
    leg = {'u 3165', 'u 3166'};
    if ~isempty(strfind(nome, '_dist')) && ~isempty(d5) && numel(d6) >= numel(tdh)
        plot(tdh - tdh(1), d5, '--', tdh - tdh(1), d6(1:numel(tdh)), '--');
        leg = [leg, {'d 3165', 'd 3166'}];
    end
    legend(leg);
end
grid on; xlabel('t [s]'); ylabel('[V]'); title('tensioni');
drawnow;
end

function [t, v] = segnale(S, nome)
% segnale salvato da run_and_save (nome_<run_tag> oppure nome): timeseries, struct o matrice
t = [];  v = [];  f = '';
if isfield(S, 'run_tag') && isfield(S, [nome '_' S.run_tag])
    f = [nome '_' S.run_tag];
elseif isfield(S, nome)
    f = nome;
end
if isempty(f), return; end
x = S.(f);
if isa(x, 'timeseries')
    t = x.Time(:);  v = double(squeeze(x.Data));
elseif isstruct(x) && isfield(x, 'signals')
    v = double(squeeze(x.signals.values));
    if isfield(x, 'time') && ~isempty(x.time), t = x.time(:); end
elseif isnumeric(x)
    v = double(x);
end
if isempty(v), return; end
if size(v, 1) == 1, v = v.'; end
v = v(:, 1);
if isempty(t), t = 0.002*(0:numel(v) - 1).'; end
end