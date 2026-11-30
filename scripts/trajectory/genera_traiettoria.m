function traj = genera_traiettoria(nome, varargin)
%GENERA_TRAIETTORIA  Tutte le traiettorie del punto C in un solo file.
%   traj = genera_traiettoria(nome)
%   traj = genera_traiettoria(nome, 'periodo', 4, 'giri', 5, ...)
%
%   Restituisce la traiettoria campionata a Ts = 2 ms, pronta per il blocco
%   From Workspace del modello (Data = traj_ref, che setup.m crea da traj.dati):
%     traj.dati = [t, x, y, vx, vy, ax, ay]      (N x 7, metri, m/s, m/s^2)
%   e la tabella delle fasi (giri, figure, spostamenti) usata da analizza_prova.
%
%   NOMI DISPONIBILI (genera_traiettoria('elenco') li stampa):
%     'prova_finale'        quadrato, rombo, cerchio, otto: 5 giri ciascuno a velocita' 1/5 ... 5/5
%                           della massima; ultimo giro con feedforward ~6 V (47.5 s)
%     'saturazione_figure'  come prova_finale ma con giri veloci che superano i 6 V (25.25 s)
%     'saturazione_assi'    spostamenti punto-punto sempre piu' veloci su Y, X e diagonale (43.6 s)
%     'raccolta_dati'       traiettoria ricca per stimare il Kalman (121.7 s)
%     'quadrato'            N giri di quadrato   (opzioni 'periodo', 'giri', 'lato')
%     'rombo'               N giri di rombo      (opzioni 'periodo', 'giri', 'semidiagonale')
%     'cerchio'             N giri di cerchio a velocita' costante (opzioni 'periodo', 'giri', 'raggio')
%     'fermo'               fermo al centro      (opzione 'durata'): per misurare il rumore
%
%   OPZIONI (coppie nome-valore):
%     'Ts'        passo di campionamento [s]                 (default 0.002)
%     'periodo'   durata di un giro [s]   (quadrato, rombo, cerchio; default 4)
%     'giri'      numero di giri          (quadrato, rombo, cerchio; default 5)
%     'durata'    durata [s]              (fermo; default 20)
%     'verifica'  true: controlla angoli, velocita' e tensione di feedforward (default true)
%     'grafico'   true: disegna la traiettoria                (default false)
%
%   Struttura restituita:
%     traj.nome, traj.descrizione, traj.Ts, traj.durata, traj.N
%     traj.t, traj.x, traj.y, traj.vx, traj.vy, traj.ax, traj.ay   (colonne)
%     traj.dati                                                    [t x y vx vy ax ay]
%     traj.fasi   struct array: t_ini, t_fin, tipo, gruppo, giro, periodo
%                 (gruppo = 'quadrato', 'rombo', 'cerchio', 'asse X', ...; vuoto = fermo/raccordo)
%     traj.verifica   angoli, velocita' e tensioni massime (se 'verifica' = true)
%
%   Tutte le traiettorie partono e finiscono ferme al centro (0.127, 0.127) m, cioe' nella
%   configurazione home (angoli 0), con posizione, velocita' e accelerazione continue.

if nargin < 1 || isempty(nome), nome = 'elenco'; end
op = struct('Ts', 0.002, 'periodo', 4, 'giri', 5, 'durata', 20, 'lato', 0.084, ...
            'semidiagonale', 0.055, 'raggio', 0.050, 'verifica', true, 'grafico', false);
for i = 1:2:numel(varargin)
    op.(varargin{i}) = varargin{i+1};
end

c  = [0.127, 0.127];                 % centro = home
S  = struct('tipo', {}, 'D', {}, 'p', {}, 'gruppo', {}, 'giro', {}, 'periodo', {});

switch lower(nome)
    case 'elenco'
        fprintf(['Traiettorie disponibili:\n' ...
                 '  prova_finale, saturazione_figure, saturazione_assi, raccolta_dati,\n' ...
                 '  quadrato, rombo, cerchio, fermo\n']);
        traj = [];
        return

    % ------------------------------------------------------------------
    case 'prova_finale'
        descr = 'Prova finale: quadrato, rombo, cerchio e otto, 5 giri a velocita'' crescente (ultimo ~6 V)';
        % velocita' del giro k = k/5 della massima (periodo = T5*5/k); T5 = periodo con feedforward
        % massimo ~6 V sul modello identificato
        [S, info] = figure_in_sequenza(S, c, [3.75 1.9 1.25 0.95 0.75], [3.5 1.75 1.15 0.9 0.7], ...
                                       [3.5 1.75 1.15 0.9 0.7], 0, [5 2.5 1.65 1.25 1]);
        descr = [descr info];

    case 'saturazione_figure'
        descr = 'Prova in saturazione: figure della prova finale con giri veloci (oltre 6 V)';
        [S, info] = figure_in_sequenza(S, c, [0.8 0.7 0.6 0.55 0.5], [0.7 0.6 0.55 0.5 0.45], ...
                                       [0.7 0.6 0.55 0.5 0.45], 0.6);
        descr = [descr info];

    case 'saturazione_assi'
        descr = ['Prova in saturazione: spostamenti punto-punto andata e ritorno, durata ' ...
                 '0.40 0.30 0.25 0.20 0.17 0.15 s, su asse Y (3165), X (3166) e diagonale'];
        D_liv = [0.40 0.30 0.25 0.20 0.17 0.15];
        dl = 0.040;  dd = 0.030;
        A  = [c(1), c(2)-dl;  c(1)-dl, c(2);  c(1)-dd, c(2)-dd];
        B  = [c(1), c(2)+dl;  c(1)+dl, c(2);  c(1)+dd, c(2)+dd];
        nomi_asse = {'asse Y', 'asse X', 'diagonale'};
        S = seg(S, 'fermo', 1.0, c);
        P = c;
        for a = 1:3
            S = seg(S, 'sposta', 1.0, [P, A(a,:)]);
            for l = 1:numel(D_liv)
                S = seg(S, 'sposta', D_liv(l), [A(a,:), B(a,:)], nomi_asse{a}, 2*l-1, D_liv(l));
                S = seg(S, 'fermo', 0.8, B(a,:));
                S = seg(S, 'sposta', D_liv(l), [B(a,:), A(a,:)], nomi_asse{a}, 2*l,   D_liv(l));
                S = seg(S, 'fermo', 0.8, A(a,:));
            end
            P = A(a,:);
        end
        S = seg(S, 'sposta', 1.0, [P, c]);
        S = seg(S, 'fermo', 1.0, c);

    case 'raccolta_dati'
        descr = ['Raccolta dati per il Kalman: quadrati, cerchi, cerchi piccoli, Lissajous, ' ...
                 'punto-punto e chirp circolare 6 -> 27 rad/s (entrambi i motori)'];
        S = tabella_raccolta_dati(S, c);

    case 'quadrato'
        h = op.lato/2;  T = op.periodo;  n = op.giri;
        descr = sprintf('Quadrato di lato %.0f mm, %d giri da %g s (fermo a ogni vertice)', 2e3*h, n, T);
        P0 = [c(1)-h, c(2)-h];
        S = seg(S, 'fermo', 1.0, c);
        S = seg(S, 'sposta', 1.5, [c, P0]);
        for g = 1:n
            S = seg(S, 'quadrato', T, [c, h, T, 1], 'quadrato', g, T);
        end
        S = seg(S, 'fermo', 1.0, P0);
        S = seg(S, 'sposta', 1.5, [P0, c]);
        S = seg(S, 'fermo', 1.0, c);

    case 'rombo'
        a = op.semidiagonale;  T = op.periodo;  n = op.giri;
        descr = sprintf('Rombo di semidiagonale %.0f mm, %d giri da %g s (fermo a ogni vertice)', 1e3*a, n, T);
        P0 = [c(1)-a, c(2)];
        S = seg(S, 'fermo', 1.0, c);
        S = seg(S, 'sposta', 1.5, [c, P0]);
        for g = 1:n
            S = seg(S, 'rombo', T, [c, a, T, 1], 'rombo', g, T);
        end
        S = seg(S, 'fermo', 1.0, P0);
        S = seg(S, 'sposta', 1.5, [P0, c]);
        S = seg(S, 'fermo', 1.0, c);

    case 'cerchio'
        r = op.raggio;  T = op.periodo;  n = op.giri;  Tr = min(1.0, T/2);
        descr = sprintf(['Cerchio di raggio %.0f mm, %d giri da %g s a velocita'' costante ' ...
                         '(rampe di %.1f s)'], 1e3*r, n, T, Tr);
        P0 = [c(1)-r, c(2)];
        S = seg(S, 'fermo', 1.0, c);
        S = seg(S, 'sposta', 1.2, [c, P0]);
        S = seg(S, 'cerchio', n*T + Tr, [c, r, pi, n, Tr, 1], 'cerchio', 1, T);
        S = seg(S, 'fermo', 1.0, P0);
        S = seg(S, 'sposta', 1.2, [P0, c]);
        S = seg(S, 'fermo', 1.0, c);

    case 'fermo'
        descr = sprintf('Fermo al centro per %g s (misura del rumore)', op.durata);
        S = seg(S, 'fermo', op.durata, c, 'fermo', 1, op.durata);

    otherwise
        error('Traiettoria ''%s'' sconosciuta. genera_traiettoria(''elenco'') mostra i nomi.', nome);
end

%% Campionamento
Ts   = op.Ts;
Dv   = [S.D];
tfin = cumsum(Dv);
tini = tfin - Dv;
dur  = tfin(end);
t    = (0:Ts:dur).';
if t(end) < dur - 1e-9, t(end+1) = dur; end
N    = numel(t);
X    = zeros(N, 6);
k    = 1;
for i = 1:N
    while k < numel(S) && t(i) >= tfin(k) - 1e-12
        k = k + 1;
    end
    X(i,:) = valuta(S(k), t(i) - tini(k));
end

traj.nome        = nome;
traj.descrizione = descr;
traj.Ts          = Ts;
traj.durata      = dur;
traj.N           = N;
traj.t  = t;
traj.x  = X(:,1);  traj.y  = X(:,2);
traj.vx = X(:,3);  traj.vy = X(:,4);
traj.ax = X(:,5);  traj.ay = X(:,6);
traj.dati = [t, X];
traj.fasi = struct('t_ini', num2cell(tini), 't_fin', num2cell(tfin), 'tipo', {S.tipo}, ...
                   'gruppo', {S.gruppo}, 'giro', {S.giro}, 'periodo', {S.periodo});
traj.opzioni = op;

if op.verifica
    traj.verifica = verifica_traiettoria(traj);
end
if op.grafico
    disegna_traiettoria(traj);
end
end

% =========================================================================
%  Sequenze
% =========================================================================
function [S, info] = figure_in_sequenza(S, c, per_q, per_r, per_c, pausa, per_o)
% Quadrato, rombo, cerchio, otto (un giro per segmento, fermo a ogni vertice / a fine giro).
% pausa > 0: fermo di 'pausa' secondi dopo ogni giro (prove in saturazione).
% per_o: periodi dei giri dell'otto (vuoto o assente = niente otto).
if nargin < 7, per_o = []; end
h = 0.042;  a = 0.055;  r = 0.050;
A8 = 0.050;  B8 = 0.070;            % otto: +-50 mm in x, lobi +-35 mm in y (giunti < 24 gradi)
Q0 = [c(1)-h, c(2)-h];  R0 = [c(1)-a, c(2)];  C0 = [c(1)-r, c(2)];
S = seg(S, 'fermo', 1.0, c);
S = seg(S, 'sposta', 1.5, [c, Q0]);
for g = 1:numel(per_q)
    S = seg(S, 'quadrato', per_q(g), [c, h, per_q(g), 1], 'quadrato', g, per_q(g));
    if pausa > 0, S = seg(S, 'fermo', pausa, Q0); end
end
if pausa == 0, S = seg(S, 'fermo', 1.0, Q0); end
S = seg(S, 'sposta', 1.5, [Q0, R0]);
for g = 1:numel(per_r)
    S = seg(S, 'rombo', per_r(g), [c, a, per_r(g), 1], 'rombo', g, per_r(g));
    if pausa > 0, S = seg(S, 'fermo', pausa, R0); end
end
if pausa == 0, S = seg(S, 'fermo', 1.0, R0); end
S = seg(S, 'sposta', 1.0, [R0, C0]);
for g = 1:numel(per_c)
    S = seg(S, 'cerchio_giro', per_c(g), [c, r, pi, 1], 'cerchio', g, per_c(g));
    if pausa > 0, S = seg(S, 'fermo', pausa, C0); end
end
if pausa == 0, S = seg(S, 'fermo', 1.0, C0); end
S = seg(S, 'sposta', 1.5, [C0, c]);
S = seg(S, 'fermo', 1.0, c);
for g = 1:numel(per_o)                                    % l'otto parte e arriva al centro
    S = seg(S, 'otto_giro', per_o(g), [c, A8, B8, 1], 'otto', g, per_o(g));
    if pausa > 0, S = seg(S, 'fermo', pausa, c); end
end
if ~isempty(per_o) && pausa == 0, S = seg(S, 'fermo', 1.0, c); end
info = sprintf(' (quadrato %s s, rombo %s s, cerchio %s s, otto %s s)', mat2str(per_q), ...
               mat2str(per_r), mat2str(per_c), mat2str(per_o));
end

function S = tabella_raccolta_dati(S, c)
% Identica a traj_raccolta_dati (blocco MATLAB Function usato per i dati del Kalman)
cx = c(1);  cy = c(2);
L  = 0.042;  R = 0.045;  r = 0.018;  s2 = sqrt(2)/2;
BL = [cx - L, cy - L];
P0 = [cx - R*s2, cy - R*s2];
c1 = [cx + 0.02, cy + 0.02];   c2 = [cx - 0.02, cy - 0.02];
S1 = c1 - r*s2;                S2 = c2 - r*s2;
S = seg(S, 'fermo', 2.0, c);
S = seg(S, 'sposta', 1.5, [c, BL]);
S = seg(S, 'quadrato', 8.0, [c, L, 4.0,  1], 'quadrato', 1, 4.0);
S = seg(S, 'quadrato', 7.2, [c, L, 2.4, -1], 'quadrato', 2, 2.4);
S = seg(S, 'quadrato', 6.4, [c, L, 1.6,  1], 'quadrato', 3, 1.6);
S = seg(S, 'fermo', 0.5, BL);
S = seg(S, 'sposta', 1.0, [BL, P0]);
S = seg(S, 'cerchio', 9.0, [c, R, 5*pi/4, 2, 1.0,  1], 'cerchio', 1, 4.0);
S = seg(S, 'cerchio', 8.8, [c, R, 5*pi/4, 4, 0.8, -1], 'cerchio', 2, 2.0);
S = seg(S, 'cerchio', 7.8, [c, R, 5*pi/4, 6, 0.6,  1], 'cerchio', 3, 1.2);
S = seg(S, 'fermo', 0.5, P0);
S = seg(S, 'sposta', 1.2, [P0, S1]);
S = seg(S, 'cerchio', 5.0, [c1, r, 5*pi/4, 4, 0.6, -1], 'cerchio piccolo', 1, 1.1);
S = seg(S, 'sposta', 1.2, [S1, S2]);
S = seg(S, 'cerchio', 5.0, [c2, r, 5*pi/4, 4, 0.6,  1], 'cerchio piccolo', 2, 1.1);
S = seg(S, 'sposta', 1.0, [S2, c]);
S = seg(S, 'lissajous', 10.0, [c, 0.035, 0.035, 2*pi/3, 4*pi/3, 1.0], 'lissajous', 1, 3);
S = seg(S, 'lissajous',  8.0, [c, 0.035, 0.035, 2*pi/2, 3*pi/2, 1.0], 'lissajous', 2, 4);
PTS = [ 0.8 -0.6; -0.5  0.9;  0.9  0.7; -0.9 -0.4;  0.1  0.95; -0.7  0.2;
        0.6 -0.9; -0.2 -0.8;  0.95 0.1; -0.95 0.85; 0.3  0.3;  -0.4 -0.95];
TMV = [0.6 0.9 0.5 1.0 0.7 0.5 0.9 0.6 0.8 0.5 0.8 0.6];
TST = [0.4 0.2 0.6 0.3 0.5 0.2 0.4 0.6 0.3 0.4 0.5 0.3];
prec = c;
for i = 1:size(PTS, 1)
    P = [cx + 0.038*PTS(i,1), cy + 0.038*PTS(i,2)];
    S = seg(S, 'sposta', TMV(i), [prec, P], 'punto-punto', i, TMV(i));
    S = seg(S, 'fermo', TST(i), P);
    prec = P;
end
S = seg(S, 'sposta', 1.5, [prec, c]);
S = seg(S, 'fermo', 1.0, c);
S = seg(S, 'chirp', 20.0, [c, 0.03, 6.0, 27.0, 1.0], 'chirp', 1, 20);
S = seg(S, 'fermo', 2.0, c);
end

function S = seg(S, tipo, D, p, gruppo, giro, periodo)
if nargin < 5, gruppo = ''; giro = 0; periodo = 0; end
S(end+1) = struct('tipo', tipo, 'D', D, 'p', p, 'gruppo', gruppo, 'giro', giro, 'periodo', periodo);
end

% =========================================================================
%  Valutazione di un segmento al tempo tt (dall'inizio del segmento)
% =========================================================================
function X = valuta(s, tt)
p = s.p;  D = s.D;
x = p(1);  y = p(2);  vx = 0;  vy = 0;  ax = 0;  ay = 0;
switch s.tipo
    case 'fermo'

    case 'sposta'                     % quintico da (p1,p2) a (p3,p4)
        [q, dq, ddq] = quintica(tt/D, D);
        dx = p(3) - p(1);  dy = p(4) - p(2);
        x = p(1) + q*dx;  y = p(2) + q*dy;
        vx = dq*dx;  vy = dq*dy;  ax = ddq*dx;  ay = ddq*dy;

    case {'quadrato', 'rombo'}        % centro (p1,p2), semilato/semidiagonale p3, periodo p4, verso p5
        cx = p(1);  cy = p(2);  h = p(3);  T = p(4);  verso = p(5);
        if strcmp(s.tipo, 'quadrato')
            if verso > 0, Px = [cx-h, cx+h, cx+h, cx-h, cx-h];  Py = [cy-h, cy-h, cy+h, cy+h, cy-h];
            else,         Px = [cx-h, cx-h, cx+h, cx+h, cx-h];  Py = [cy-h, cy+h, cy+h, cy-h, cy-h]; end
        else
            if verso > 0, Px = [cx-h, cx, cx+h, cx, cx-h];  Py = [cy, cy-h, cy, cy+h, cy];
            else,         Px = [cx-h, cx, cx+h, cx, cx-h];  Py = [cy, cy+h, cy, cy-h, cy]; end
        end
        Tl  = T/4;
        tau = mod(tt, T)/Tl;
        if tt >= D - 1e-12, tau = 4; end              % fine segmento: ultimo vertice
        j   = min(floor(tau), 3);
        f   = tau - j;
        [q, dq, ddq] = quintica(f, Tl);
        dx = Px(j+2) - Px(j+1);  dy = Py(j+2) - Py(j+1);
        x = Px(j+1) + q*dx;  y = Py(j+1) + q*dy;
        vx = dq*dx;  vy = dq*dy;  ax = ddq*dx;  ay = ddq*dy;

    case 'cerchio_giro'               % un giro con profilo quintico sull'angolo (parte e arriva fermo)
        cx = p(1);  cy = p(2);  r = p(3);  th0 = p(4);  verso = p(5);
        [q, dq, ddq] = quintica(tt/D, D);
        th = th0 + verso*2*pi*q;  dth = verso*2*pi*dq;  ddth = verso*2*pi*ddq;
        [x, y, vx, vy, ax, ay] = punto_cerchio(cx, cy, r, th, dth, ddth);

    case 'otto_giro'                  % un giro di otto (lemniscata di Gerono), quintico sul parametro
        cx = p(1);  cy = p(2);  A = p(3);  B = p(4);  verso = p(5);   % p = [cx cy A B verso]
        [q, dq, ddq] = quintica(tt/D, D);
        th = verso*2*pi*q;  dth = verso*2*pi*dq;  ddth = verso*2*pi*ddq;
        x  = cx + A*sin(th);                   y  = cy + B/2*sin(2*th);
        vx = A*cos(th)*dth;                    vy = B*cos(2*th)*dth;
        ax = -A*sin(th)*dth^2 + A*cos(th)*ddth;
        ay = -2*B*sin(2*th)*dth^2 + B*cos(2*th)*ddth;

    case 'cerchio'                    % giri a velocita' costante con rampe: p = [cx cy r th0 giri Tr verso]
        cx = p(1);  cy = p(2);  r = p(3);  th0 = p(4);  giri = p(5);  Tr = p(6);  verso = p(7);
        w0 = 2*pi*giri/(D - Tr);
        if tt < Tr
            f = tt/Tr;  [sg, dsg] = quintica(f, Tr);
            Phi = w0*Tr*integrale_quintica(f);  w = w0*sg;  dw = w0*dsg;
        elseif tt > D - Tr
            g = (D - tt)/Tr;  [sg, dsg] = quintica(g, Tr);
            Phi = w0*(D - Tr) - w0*Tr*integrale_quintica(g);  w = w0*sg;  dw = -w0*dsg;
        else
            Phi = w0*Tr/2 + w0*(tt - Tr);  w = w0;  dw = 0;
        end
        [x, y, vx, vy, ax, ay] = punto_cerchio(cx, cy, r, th0 + verso*Phi, verso*w, verso*dw);

    case 'lissajous'                  % p = [cx cy Ax Ay w1 w2 Tr]
        cx = p(1);  cy = p(2);  Ax = p(3);  Ay = p(4);  w1 = p(5);  w2 = p(6);  Tr = p(7);
        [e, de, dde] = inviluppo(tt, D, Tr);
        s1 = sin(w1*tt);  c1 = cos(w1*tt);  s2 = sin(w2*tt);  c2 = cos(w2*tt);
        x  = cx + Ax*e*s1;                     y  = cy + Ay*e*s2;
        vx = Ax*(de*s1 + e*w1*c1);             vy = Ay*(de*s2 + e*w2*c2);
        ax = Ax*(dde*s1 + 2*de*w1*c1 - e*w1^2*s1);
        ay = Ay*(dde*s2 + 2*de*w2*c2 - e*w2^2*s2);

    case 'chirp'                      % p = [cx cy A0 ws we Tr]: cerchio con pulsazione ws -> we
        cx = p(1);  cy = p(2);  A0 = p(3);  ws = p(4);  we = p(5);  Tr = p(6);
        kw = (we - ws)/D;  w = ws + kw*tt;  ph = ws*tt + 0.5*kw*tt^2;
        A = A0*ws/w;  dA = -A0*ws*kw/w^2;  ddA = 2*A0*ws*kw^2/w^3;
        [e, de, dde] = inviluppo(tt, D, Tr);
        g = e*A;  dg = de*A + e*dA;  ddg = dde*A + 2*de*dA + e*ddA;
        co = cos(ph);  si = sin(ph);
        x  = cx + g*co;                        y  = cy + g*si;
        vx = dg*co - g*w*si;                   vy = dg*si + g*w*co;
        ax = ddg*co - 2*dg*w*si - g*kw*si - g*w^2*co;
        ay = ddg*si + 2*dg*w*co + g*kw*co - g*w^2*si;

    otherwise
        error('Tipo di segmento sconosciuto: %s', s.tipo);
end
X = [x, y, vx, vy, ax, ay];
end

function [x, y, vx, vy, ax, ay] = punto_cerchio(cx, cy, r, th, dth, ddth)
x  = cx + r*cos(th);
y  = cy + r*sin(th);
vx = -r*sin(th)*dth;
vy =  r*cos(th)*dth;
ax = -r*cos(th)*dth^2 - r*sin(th)*ddth;
ay = -r*sin(th)*dth^2 + r*cos(th)*ddth;
end

function [e, de, dde] = inviluppo(tt, D, Tr)
if tt < Tr
    [e, de, dde] = quintica(tt/Tr, Tr);
elseif tt > D - Tr
    [e, de, dde] = quintica((D - tt)/Tr, Tr);  de = -de;
else
    e = 1;  de = 0;  dde = 0;
end
end

function [s, ds, dds] = quintica(f, D)
f   = min(max(f, 0), 1);
s   = 10*f^3 - 15*f^4 + 6*f^5;
ds  = (30*f^2 - 60*f^3 + 30*f^4)/D;
dds = (60*f - 180*f^2 + 120*f^3)/D^2;
end

function S = integrale_quintica(f)
S = 2.5*f^4 - 3*f^5 + f^6;
end

% =========================================================================
%  Verifica e grafico
% =========================================================================
function V = verifica_traiettoria(traj)
% Angoli dei motori (cinematica inversa in forma chiusa del five-bar), velocita' dei giunti,
% tensione di feedforward (dphi + tau*ddphi)/K con i K e tau identificati, se in workspace.
l = 0.127;  lim_ang = 28.5;  u_sat = 6;
[phi, th] = ik_five_bar(traj.x, traj.y, l);
Ts  = traj.Ts;
dq  = [gradient(phi, Ts), gradient(th, Ts)];
ddq = [gradient(dq(:,1), Ts), gradient(dq(:,2), Ts)];
K   = [1.4367, 1.3812];  tau = [0.03742, 0.03812];          % valori identificati (default)
try                                                          % se parameters.m e' stato lanciato
    K   = [evalin('base', 'k_3165_load'),   evalin('base', 'k_3166_load')];
    tau = [evalin('base', 'tau_3165_load'), evalin('base', 'tau_3166_load')];
catch
end
uff = [(dq(:,1) + tau(1)*ddq(:,1))/K(1), (dq(:,2) + tau(2)*ddq(:,2))/K(2)];
V.ang_max_deg  = max(abs([phi, th]))*180/pi;
V.vel_max      = max(abs(dq));
V.uff_max      = max(abs(uff));
V.uff_oltre_sat_pc = 100*mean(abs(uff) > u_sat);
V.v_C_max      = max(hypot(traj.vx, traj.vy));
fprintf('Traiettoria ''%s'': %s\n', traj.nome, traj.descrizione);
fprintf('  durata %.2f s (%d campioni), velocita'' max del punto C %.0f mm/s\n', ...
        traj.durata, traj.N, 1e3*V.v_C_max);
fprintf('  angoli max  3165 %.1f gradi, 3166 %.1f gradi (limite %.1f)\n', V.ang_max_deg, lim_ang);
fprintf('  velocita'' giunti max %.1f / %.1f rad/s, feedforward max %.2f / %.2f V', V.vel_max, V.uff_max);
if any(V.uff_oltre_sat_pc > 0)
    fprintf('  -> oltre %g V per il %.1f%% / %.1f%% del tempo\n', u_sat, V.uff_oltre_sat_pc);
else
    fprintf('\n');
end
if any(V.ang_max_deg > lim_ang)
    warning('La traiettoria supera il limite di %.1f gradi sui giunti!', lim_ang);
end
end

function [phi, th] = ik_five_bar(x, y, l)
% Cinematica inversa in forma chiusa: A = (0,0), E = (2l,0), tutti i link lunghi l.
% Ramo della configurazione home (C = (l,l) -> phi = theta = 0).
dA  = hypot(x, y);
dE  = hypot(x - 2*l, y);
phi = atan2(y, x) - acos(min(dA/(2*l), 1));
th  = atan2(y, x - 2*l) - acos(min(dE/(2*l), 1)) - pi/2;
end

function disegna_traiettoria(traj)
figure('Name', ['Traiettoria ' traj.nome]);
subplot(1,2,1);
plot(1e3*traj.x, 1e3*traj.y, 'k');  hold on;
plot(1e3*traj.x(1), 1e3*traj.y(1), 'go', 'MarkerFaceColor', 'g');
axis equal; grid on; xlabel('x [mm]'); ylabel('y [mm]');
title(strrep(traj.nome, '_', ' '));
subplot(1,2,2);
plot(traj.t, 1e3*hypot(traj.vx, traj.vy));  grid on;
xlabel('t [s]'); ylabel('velocita'' del punto C [mm/s]');
title(sprintf('durata %.2f s', traj.durata));
end
