function lqg_genera_config(ids, varargin)
%LQG_GENERA_CONFIG  Crea tutti i file kf_<ID>.mat del piano prove, senza rifare la stima del Kalman.
%   lqg_genera_config              tutte le configurazioni di lqg_piano.m
%   lqg_genera_config('lab')       solo quelle da fare sul robot
%   lqg_genera_config({'A1','E3'}) solo quelle elencate
%   Opzioni: 'base', 'kf_lab.mat'  file di partenza in data/lqg/ (Q_omega, Q_d, modello, R fisica)
%
%   Per ogni configurazione:
%     1) parte da kf3165 / kf3166 del file base: modello [theta, omega, d] (k, tau identificati),
%        Q_omega e Q_d gia' stimati (log-verosimiglianza), R fisica dell'encoder.
%        La stima di Q NON viene rifatta: e' la stessa per tutte le prove.
%     2) Kalman: L = lqe(Aa, I, Ca, diag([0 Q_omega Q_d]), R_fisica * fattore_Rn)
%        serie E: Q_d scelto perche' il polo piu' lento dell'osservatore (stima di d) valga polo_d
%     3) LQR (Bryson): Qx = diag(1/theta_max^2, 1/omega_max^2), Ru = 1/u_max^2, u_max = 6 V
%     4) salva data/lqg/config/kf_<ID>.mat con kf3165, kf3166, klqg3165, klqg3166
%        (stesso formato di kf_lab.mat: si carica con lqg_carica o con load)
%   Alla fine stampa una tabella di controllo: K, poli dell'osservatore e K atteso dal piano.

op = struct('base', 'kf_lab.mat');
for i = 1:2:numel(varargin), op.(varargin{i}) = varargin{i+1}; end

P = lqg_piano();
if nargin < 1 || isempty(ids)
    sel = true(size(P));
elseif ischar(ids) && strcmpi(ids, 'lab')
    sel = [P.lab];
else
    if ischar(ids), ids = {ids}; end
    sel = ismember({P.id}, ids);
    assert(any(sel), 'Nessuna configurazione trovata: %s', strjoin(ids, ', '));
end
P = P(sel);

cart_kf  = fullfile(lqg_root(), 'data', 'lqg');
cart_cfg = fullfile(cart_kf, 'config');
if ~isfolder(cart_cfg), mkdir(cart_cfg); end
base = load(fullfile(cart_kf, op.base), 'kf3165', 'kf3166');
motori = {'3165', '3166'};
u_max  = 6;

fprintf('\nBase: %s  (Q_omega e Q_d gia'' stimati, R fisica %.3g)\n', op.base, base.kf3165.Rn_fisica);
fprintf('%-4s %-4s %6s %5s %11s | %-15s %-17s %7s | %-15s %-17s %7s | %s\n', 'ID', 'lab', ...
        'theta', 'omega', 'fattore R', 'K 3165', 'oss. 3165', 'Q_d', 'K 3166', 'oss. 3166', 'Q_d', 'controllo');
for i = 1:numel(P)
    c = P(i);
    S = struct();
    for m = 1:2
        mot = motori{m};
        kf  = base.(['kf' mot]);
        Aa = kf.Aa;  Ba = kf.Ba;  Ca = kf.Ca;
        Qw = kf.Qn(2,2);
        Rn = kf.Rn_fisica * c.fattore_Rn(m);

        % --- Q_d: quello del file base, oppure scelto per il polo di d (serie E)
        if isempty(c.polo_d)
            Qd = kf.Qn(3,3);
        else
            Qd = qd_per_polo(Aa, Ca, Qw, Rn, c.polo_d(m));
        end
        Qn  = diag([0, Qw, Qd]);
        L   = lqe(Aa, eye(3), Ca, Qn, Rn);
        obs = ss(Aa - L*Ca, [Ba, L], eye(3), 0);

        % --- LQR di Bryson sullo stato [theta, omega]
        th = c.theta_max*pi/180;
        Qx = diag([1/th^2, 1/c.omega_max^2]);
        klqg = lqr(Aa(1:2,1:2), Ba(1:2), Qx, 1/u_max^2);

        kf.L = L;  kf.Qn = Qn;  kf.obs = obs;  kf.Rn = Rn;  kf.fattore_Rn = c.fattore_Rn(m);
        kf.Qd_opt = Qd;
        kf.lqr = struct('theta_max', th, 'omega_max', c.omega_max, 'u_max', u_max);
        kf.config = c.id;
        S.(['kf' mot])   = kf;
        S.(['klqg' mot]) = klqg;
    end
    S.config = c;                                       %#ok<STRNU> (salvata nel file)
    save(fullfile(cart_cfg, ['kf_' c.id '.mat']), '-struct', 'S');

    % --- riga di controllo
    p5 = sort(abs(eig(S.kf3165.obs.A)), 'descend');
    p6 = sort(abs(eig(S.kf3166.obs.A)), 'descend');
    errK = max(abs(S.klqg3165 - c.K3165) ./ max(abs(c.K3165), 1e-9));
    if errK < 0.01, ok = 'OK'; else, ok = sprintf('!! K diverso dal piano (%.0f%%)', 100*errK); end
    fprintf('%-4s %-4s %5.1f° %5.1f %5.3g/%-5.3g | [%6.2f %5.2f] [%4.0f %4.0f %5.1f] %7.3g | [%6.2f %5.2f] [%4.0f %4.0f %5.1f] %7.3g | %s\n', ...
            c.id, ternario(c.lab, 'LAB', 'sim'), c.theta_max, c.omega_max, c.fattore_Rn, ...
            S.klqg3165, p5, S.kf3165.Qn(3,3), S.klqg3166, p6, S.kf3166.Qn(3,3), ok);
end
fprintf('\nSalvati %d file in %s\n', numel(P), cart_cfg);
fprintf('Per una prova:  lqg_carica(''A1'', 0)   (0 = senza FF, 1 = con FF), poi Build.\n');
end

%% ===== funzioni locali =====
function Qd = qd_per_polo(Aa, Ca, Qw, Rn, polo)
% Q_d tale che il polo piu' lento dell'osservatore (stima del disturbo) valga |polo| rad/s.
% Il polo lento cresce con Q_d: bisezione su log10(Q_d).
lento = @(lq) min(abs(eig(Aa - lqe(Aa, eye(3), Ca, diag([0, Qw, 10^lq]), Rn)*Ca)));
a = -10;  b = 6;
assert(lento(a) < polo && lento(b) > polo, 'Polo del disturbo %g rad/s non raggiungibile.', polo);
for k = 1:60
    mid = (a + b)/2;
    if lento(mid) < polo, a = mid; else, b = mid; end
end
Qd = 10^((a + b)/2);
end

function s = ternario(c, a, b)
if c, s = a; else, s = b; end
end
