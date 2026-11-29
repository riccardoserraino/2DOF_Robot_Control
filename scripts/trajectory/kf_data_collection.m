function [x, y, vx, vy, ax, ay] = kf_data_collection(t)
%KF_DATA_COLLECTION  (traj_id = 8 in traj_select) Traiettoria del punto C per raccogliere i dati del KF con ENTRAMBI i motori.
%   [x, y, vx, vy, ax, ay] = kf_data_collection(t)      (ex traj_raccolta_dati)
%   t                tempo [s] (dal blocco Clock)
%   x, y             posizione del punto C [m]
%   vx, vy, ax, ay   velocita' [m/s] e accelerazione [m/s^2], da dare al blocco IK
%
%   Si usa da Simulink con traj_id = 8 (traj_select), come le altre traiettorie.
%   Dopo la prova: salva_dati_kf e datiKFProcessing (scripts/control/lqg).
%
%   Parte e finisce FERMA al centro c = (0.127, 0.127) (configurazione home, angoli 0),
%   con posizione, velocita' e accelerazione continue in tutti i raccordi.
%   Durata totale 121.7 s  ->  con Ts = 2 ms servono almeno 60851 campioni di buffer
%   (metti la Duration di External mode a 65000).
%
%   Verificata con la cinematica del five-bar (l = 0.127 m):
%     - angoli dei motori  |phi|, |theta| <= 25.2 gradi   (limite +-28.5)
%     - lontana dalle singolarita' (cond(J) <= 2.5)
%     - velocita' giunti <= 3.2 rad/s, tensione stimata <= 2.5 V (+ attrito)
%     - contenuto in frequenza fino a 27 rad/s (chirp finale), praticamente nulla sopra 30 rad/s
%     - motori in moto (|omega| > 0.5 rad/s) circa il 45% del tempo
%
%   Sequenza:
%     0.0 -   2.0  fermo al centro
%     2.0 -   3.5  spostamento al vertice in basso a sinistra
%     3.5 -  25.1  QUADRATO (semilato 42 mm), si ferma a ogni vertice:
%                  2 giri da 4 s (antiorario), 3 da 2.4 s (orario), 4 da 1.6 s (antiorario)
%    26.6 -  52.2  CERCHIO grande (r = 45 mm) a velocita' costante, rampe di avvio/arresto:
%                  2 giri da 4 s (antiorario), 4 da 2 s (orario), 6 da 1.2 s (antiorario)
%    53.9 -  65.1  due CERCHI piccoli (r = 18 mm) in due zone diverse, 4 giri da ~1.1 s,
%                  uno orario e uno antiorario
%    66.1 -  84.1  LISSAJOUS: "otto" 1:2 (periodo 3 s) e figura 2:3 (periodo 4 s)
%    84.1 -  98.7  PUNTO-PUNTO: 12 punti sparsi nell'area, spostamenti di 0.5-1 s e soste
%                  di 0.2-0.6 s (partenze, arresti e inversioni: si vede l'attrito)
%    98.7 -  99.7  fermo al centro
%    99.7 - 119.7  CHIRP CIRCOLARE: il punto C gira attorno al centro con pulsazione che sale
%                  linearmente da 6 a 27 rad/s; raggio ~ 1/w (30 mm a 6 rad/s, ~7 mm a 27),
%                  cosi' la velocita' resta costante: giunti entro +-12 gradi, tensione <= 1.5 V.
%                  E' l'ultimo segmento apposta: se il tratto veloce peggiora la stima di Q_d,
%                  in datiKFProcessing si usa finestra_logL = [0 99.7] per escluderlo.
%   119.7 - 121.7  fermo al centro
%
%   Perche' cosi':
%     - tutti e due i motori si muovono insieme nella zona di lavoro vera, quindi il
%       disturbo stimato contiene anche le forze di accoppiamento del meccanismo
%     - velocita' diverse e versi opposti (orario/antiorario): Q_omega e Q_d si separano
%     - tratti a velocita' costante (cerchi) e tante partenze/arresti (quadrati, punto-punto)
%     - frequenze dalla parte lenta fino a 27 rad/s (sotto la banda di 30 rad/s)

c = [0.127; 0.127];

%% Query (t < 0, only for check_trajectory.m): same fields as the other paths
%   x = simulation length [s], y = start of the motion [s], vx = lap time (none: 0),
%   vy = speed (1), ax = end of the motion [s]
if t < 0
    x = 121.7;  y = 2.0;  vx = 0;  vy = 1;  ax = 119.7;  ay = 0;
    return
end

% Table rebuilt at every call (no persistent: works with any sample time of the block)
[TAB, NSEG] = tabella_segmenti(c);

% --- trova il segmento attivo ---
tt = t;
k  = 0;
for i = 1:NSEG
    if tt < TAB(i,2)
        k = i;
        break
    end
    tt = tt - TAB(i,2);
end

x = c(1);  y = c(2);  vx = 0;  vy = 0;  ax = 0;  ay = 0;
if k == 0
    return                          % dopo la fine: fermo al centro
end

tipo = TAB(k,1);  D = TAB(k,2);  p = TAB(k,3:9);

switch tipo
    case 0      % fermo nel punto (p1, p2)
        x = p(1);  y = p(2);

    case 1      % spostamento con profilo quintico da (p1,p2) a (p3,p4)
        [s, ds, dds] = quintica(tt/D, D);
        dx = p(3) - p(1);  dy = p(4) - p(2);
        x  = p(1) + s*dx;   y  = p(2) + s*dy;
        vx = ds*dx;         vy = ds*dy;
        ax = dds*dx;        ay = dds*dy;

    case 2      % quadrato: centro (p1,p2), semilato p3, periodo di un giro p4, verso p5
        cx = p(1);  cy = p(2);  h = p(3);  T = p(4);  verso = p(5);
        Tl = T/4;                               % tempo per un lato
        if verso > 0                            % antiorario: BL -> BR -> TR -> TL -> BL
            Px = [cx-h, cx+h, cx+h, cx-h, cx-h];
            Py = [cy-h, cy-h, cy+h, cy+h, cy-h];
        else                                    % orario:     BL -> TL -> TR -> BR -> BL
            Px = [cx-h, cx-h, cx+h, cx+h, cx-h];
            Py = [cy-h, cy+h, cy+h, cy-h, cy-h];
        end
        tau = mod(tt, T)/Tl;
        j   = min(floor(tau), 3);
        f   = tau - j;
        [s, ds, dds] = quintica(f, Tl);
        dx = Px(j+2) - Px(j+1);  dy = Py(j+2) - Py(j+1);
        x  = Px(j+1) + s*dx;     y  = Py(j+1) + s*dy;
        vx = ds*dx;              vy = ds*dy;
        ax = dds*dx;             ay = dds*dy;

    case 3      % cerchio: centro (p1,p2), raggio p3, angolo iniziale p4, giri p5, rampa p6, verso p7
        cx = p(1);  cy = p(2);  r = p(3);  th0 = p(4);  giri = p(5);  Tr = p(6);  verso = p(7);
        w0 = 2*pi*giri/(D - Tr);                % velocita' angolare a regime
        if tt < Tr                              % rampa di avvio
            f = tt/Tr;
            [sg, dsg] = quintica(f, Tr);
            Phi = w0*Tr*integrale_quintica(f);
            w   = w0*sg;   dw = w0*dsg;
        elseif tt > D - Tr                      % rampa di arresto
            g = (D - tt)/Tr;
            [sg, dsg] = quintica(g, Tr);
            Phi = w0*(D - Tr) - w0*Tr*integrale_quintica(g);
            w   = w0*sg;   dw = -w0*dsg;
        else                                    % velocita' costante
            Phi = w0*Tr/2 + w0*(tt - Tr);
            w   = w0;      dw = 0;
        end
        th = th0 + verso*Phi;  dth = verso*w;  ddth = verso*dw;
        x  = cx + r*cos(th);
        y  = cy + r*sin(th);
        vx = -r*sin(th)*dth;
        vy =  r*cos(th)*dth;
        ax = -r*cos(th)*dth^2 - r*sin(th)*ddth;
        ay = -r*sin(th)*dth^2 + r*cos(th)*ddth;

    case 4      % Lissajous: centro (p1,p2), ampiezze p3,p4, pulsazioni p5,p6, rampa p7
        cx = p(1);  cy = p(2);  Ax = p(3);  Ay = p(4);  w1 = p(5);  w2 = p(6);  Tr = p(7);
        if tt < Tr                              % inviluppo 0 -> 1
            [e, de, dde] = quintica(tt/Tr, Tr);
        elseif tt > D - Tr                      % inviluppo 1 -> 0
            [e, de, dde] = quintica((D - tt)/Tr, Tr);
            de = -de;
        else
            e = 1;  de = 0;  dde = 0;
        end
        s1 = sin(w1*tt);  c1 = cos(w1*tt);
        s2 = sin(w2*tt);  c2 = cos(w2*tt);
        x  = cx + Ax*e*s1;
        y  = cy + Ay*e*s2;
        vx = Ax*(de*s1 + e*w1*c1);
        vy = Ay*(de*s2 + e*w2*c2);
        ax = Ax*(dde*s1 + 2*de*w1*c1 - e*w1^2*s1);
        ay = Ay*(dde*s2 + 2*de*w2*c2 - e*w2^2*s2);

    case 5      % chirp circolare: centro (p1,p2), raggio p3 a w = p4, pulsazione da p4 a p5, rampa p6
        cx = p(1);  cy = p(2);  A0 = p(3);  ws = p(4);  we = p(5);  Tr = p(6);
        kw = (we - ws)/D;                       % la pulsazione cresce linearmente nel tempo
        w  = ws + kw*tt;
        ph = ws*tt + 0.5*kw*tt^2;               % fase = integrale della pulsazione
        A   = A0*ws/w;                          % raggio ~ 1/w: velocita' circa costante
        dA  = -A0*ws*kw/w^2;
        ddA = 2*A0*ws*kw^2/w^3;
        if tt < Tr                              % inviluppo 0 -> 1
            [e, de, dde] = quintica(tt/Tr, Tr);
        elseif tt > D - Tr                      % inviluppo 1 -> 0
            [e, de, dde] = quintica((D - tt)/Tr, Tr);
            de = -de;
        else
            e = 1;  de = 0;  dde = 0;
        end
        g   = e*A;                              % raggio effettivo
        dg  = de*A + e*dA;
        ddg = dde*A + 2*de*dA + e*ddA;
        co = cos(ph);  si = sin(ph);
        x  = cx + g*co;
        y  = cy + g*si;
        vx = dg*co - g*w*si;
        vy = dg*si + g*w*co;
        ax = ddg*co - 2*dg*w*si - g*kw*si - g*w^2*co;
        ay = ddg*si + 2*dg*w*co + g*kw*co - g*w^2*si;
end
end

% =========================================================================
function [TAB, n] = tabella_segmenti(c)
% Una riga per segmento: [tipo, durata, p1 ... p7] (vedi i "case" sopra)
TAB = zeros(60, 9);
n   = 0;
cx = c(1);  cy = c(2);
L  = 0.042;            % semilato del quadrato (angoli <= 25 gradi)
R  = 0.045;            % raggio del cerchio grande (angoli <= 21 gradi)
r  = 0.018;            % raggio dei cerchi piccoli
s2 = sqrt(2)/2;
BL = [cx - L, cy - L];                 % vertice in basso a sinistra del quadrato
P0 = [cx - R*s2, cy - R*s2];           % punto di partenza del cerchio grande (225 gradi)
c1 = [cx + 0.02, cy + 0.02];           % centro cerchio piccolo in alto a destra
c2 = [cx - 0.02, cy - 0.02];           % centro cerchio piccolo in basso a sinistra
S1 = c1 - r*s2;                        % punti di partenza dei cerchi piccoli
S2 = c2 - r*s2;

[TAB, n] = agg(TAB, n, [0, 2.0, cx, cy]);                        % fermo al centro
[TAB, n] = agg(TAB, n, [1, 1.5, cx, cy, BL]);                    % al vertice BL
[TAB, n] = agg(TAB, n, [2, 8.0, cx, cy, L, 4.0,  1]);            % quadrato 2 giri x 4 s, antiorario
[TAB, n] = agg(TAB, n, [2, 7.2, cx, cy, L, 2.4, -1]);            % quadrato 3 giri x 2.4 s, orario
[TAB, n] = agg(TAB, n, [2, 6.4, cx, cy, L, 1.6,  1]);            % quadrato 4 giri x 1.6 s, antiorario
[TAB, n] = agg(TAB, n, [0, 0.5, BL]);
[TAB, n] = agg(TAB, n, [1, 1.0, BL, P0]);                        % al cerchio grande
[TAB, n] = agg(TAB, n, [3, 9.0, cx, cy, R, 5*pi/4, 2, 1.0,  1]); % 2 giri da 4 s, antiorario
[TAB, n] = agg(TAB, n, [3, 8.8, cx, cy, R, 5*pi/4, 4, 0.8, -1]); % 4 giri da 2 s, orario
[TAB, n] = agg(TAB, n, [3, 7.8, cx, cy, R, 5*pi/4, 6, 0.6,  1]); % 6 giri da 1.2 s, antiorario
[TAB, n] = agg(TAB, n, [0, 0.5, P0]);
[TAB, n] = agg(TAB, n, [1, 1.2, P0, S1]);
[TAB, n] = agg(TAB, n, [3, 5.0, c1, r, 5*pi/4, 4, 0.6, -1]);     % cerchio piccolo, orario
[TAB, n] = agg(TAB, n, [1, 1.2, S1, S2]);
[TAB, n] = agg(TAB, n, [3, 5.0, c2, r, 5*pi/4, 4, 0.6,  1]);     % cerchio piccolo, antiorario
[TAB, n] = agg(TAB, n, [1, 1.0, S2, cx, cy]);                    % al centro
[TAB, n] = agg(TAB, n, [4, 10.0, cx, cy, 0.035, 0.035, 2*pi/3, 4*pi/3, 1.0]);  % otto 1:2, 3 s
[TAB, n] = agg(TAB, n, [4,  8.0, cx, cy, 0.035, 0.035, 2*pi/2, 3*pi/2, 1.0]);  % Lissajous 2:3, 4 s

% Punto-punto: punti sparsi nell'area (in unita' di 38 mm dal centro)
PTS = [ 0.8 -0.6; -0.5  0.9;  0.9  0.7; -0.9 -0.4;  0.1  0.95; -0.7  0.2;
        0.6 -0.9; -0.2 -0.8;  0.95 0.1; -0.95 0.85; 0.3  0.3;  -0.4 -0.95];
TMV = [0.6 0.9 0.5 1.0 0.7 0.5 0.9 0.6 0.8 0.5 0.8 0.6];    % durata degli spostamenti [s]
TST = [0.4 0.2 0.6 0.3 0.5 0.2 0.4 0.6 0.3 0.4 0.5 0.3];    % durata delle soste [s]
prec = [cx, cy];
for i = 1:size(PTS, 1)
    P = [cx + 0.038*PTS(i,1), cy + 0.038*PTS(i,2)];
    [TAB, n] = agg(TAB, n, [1, TMV(i), prec, P]);
    [TAB, n] = agg(TAB, n, [0, TST(i), P]);
    prec = P;
end
[TAB, n] = agg(TAB, n, [1, 1.5, prec, cx, cy]);                  % ritorno al centro
[TAB, n] = agg(TAB, n, [0, 1.0, cx, cy]);
[TAB, n] = agg(TAB, n, [5, 20.0, cx, cy, 0.03, 6.0, 27.0, 1.0]);  % chirp circolare 6 -> 27 rad/s
[TAB, n] = agg(TAB, n, [0, 2.0, cx, cy]);                        % fermo al centro
end

function [TAB, n] = agg(TAB, n, riga)
n = n + 1;
TAB(n, :) = 0;
TAB(n, 1:numel(riga)) = riga;
end

function [s, ds, dds] = quintica(f, D)
% Profilo quintico 0 -> 1 con velocita' e accelerazione nulle agli estremi (derivate nel tempo)
f   = min(max(f, 0), 1);
s   = 10*f^3 - 15*f^4 + 6*f^5;
ds  = (30*f^2 - 60*f^3 + 30*f^4)/D;
dds = (60*f - 180*f^2 + 120*f^3)/D^2;
end

function S = integrale_quintica(f)
% Integrale di s(f) da 0 a f (serve per l'angolo durante le rampe del cerchio)
S = 2.5*f^4 - 3*f^5 + f^6;
end
