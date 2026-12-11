%% datiKFProcessing: dai dati del banco ai filtri di Kalman e agli LQR (entrambi i motori)
% Prima di lanciarlo (da qualsiasi cartella):
%   - setup (o almeno parameters.m) -> k_3165_load, tau_3165_load, k_3166_load, tau_3166_load
%   - dati del banco in data/lqg/dati_lab_3165.mat e dati_lab_3166.mat (t, u, theta),
%     scritti da salva_dati_kf dopo una prova con la traiettoria 'raccolta_dati'
% Scrive data/lqg/kf_lab.mat (caricato da setup) e le stime in data/lqg/stime_kf_motoreXXXX.mat.
% Dopo: rilancia setup e rifai il Build.
%
% Per ogni motore trovato:
%   1) controlla che le colonne u/theta non siano scambiate
%   2) controlla il SEGNO di theta (u > 0 deve far crescere theta nel modello)
%   3) prende K e tau identificati (k_XXXX_load, tau_XXXX_load) e controlla che spieghino i dati
%   4) lancia KF.m: Q_omega e Q_d con la log-verosimiglianza
%   5) se Q_d non e' identificabile lo sceglie per BANDA del disturbo
%   6) filtro finale per il controllo con R moltiplicata (fattore_Rn, scelto per ogni motore)
%   7) calcola il guadagno LQR
% Alla fine salva kf_lab.mat (kf3165, klqg3165, kf3166, klqg3166) per Simulink.
% Se manca un motore, nel file restano i risultati precedenti di quel motore.

%% 1. Parametri
motori  = {'3165', '3166'};
% Modello del motore: k_XXXX_load e tau_XXXX_load dal workspace (lancia prima parameters.m)
banda_d = 10;               % [rad/s] velocita' della stima del disturbo, se Q_d non e' identificabile
perdita_max = 20;           % perdita di logL accettata per usare la banda al posto dell'ottimo

% LQR, pesi di Bryson: errori "accettabili" su theta, omega e tensione
% (nomi *_lqr: parameters.m ha gia' un omega_max, la velocita' massima del motore)
theta_max_lqr = 10*pi/180;  omega_max_lqr = 5;  u_max_lqr = 6;
Qx = diag([1/theta_max_lqr^2, 1/omega_max_lqr^2]);
Ru = 1/u_max_lqr^2;

% Detuning dell'observer usato nel controllo: Rn del Kalman moltiplicata per questo fattore.
%   1   = filtro ottimo della log-verosimiglianza (observer piu' veloce)
%   >1  = observer piu' lento, meno sensibile alla quantizzazione dell'encoder (meno vibrazione)
% La log-verosimiglianza (KF.m) usa SEMPRE la R fisica: il fattore vale solo per il filtro finale.
fattore_Rn_mot = struct('m3165', 20, ...   % motore 3165
                        'm3166', 10);       % motore 3166

cartella_kf   = fullfile(lqg_root(), 'data', 'lqg');      % data/lqg della repo
file_simulink = fullfile(cartella_kf, 'kf_lab.mat');
q_enc = 2*pi/4096;          % passo dell'encoder [rad]

%% 2. Filtro e LQR per ogni motore
if isfile(file_simulink)
    risultati = load(file_simulink);        % tiene i motori non rifatti oggi
else
    risultati = struct();
end
fatti = {};

for im = 1:numel(motori)
    mot      = motori{im};
    file_mot = fullfile(cartella_kf, ['dati_lab_' mot '.mat']);
    if ~isfile(file_mot)
        fprintf('\n=== Motore %s: %s non trovato, salto ===\n', mot, file_mot);
        continue
    end
    fprintf('\n================ MOTORE %s ================\n', mot);
    clear t u theta kf nome_uscita
    load(file_mot, 't', 'u', 'theta');
    t = t(:);  u = u(:);  theta = theta(:);
    Ts_m = t(2) - t(1);

    % --- a) colonne scambiate? theta dall'encoder e' un multiplo di 2*pi/4096
    if quantizzato(u, q_enc) && ~quantizzato(theta, q_enc)
        warning('Motore %s: u e theta sembrano scambiati, li inverto. Controlla l''ordine del Mux.', mot);
        tmp = u;  u = theta;  theta = tmp;
    end

    % --- b) segno di theta: u > 0 deve dare omega > 0
    w_m   = gradient(smoothdata(theta, 'sgolay', max(5, round(0.05/Ts_m))), Ts_m);
    segno = sign(mean(w_m(u > 0.3)) - mean(w_m(u < -0.3)));
    if isnan(segno) || segno == 0
        warning('Motore %s: segno di theta non determinabile, uso +1.', mot);
        segno = 1;
    end
    theta = segno*theta;
    fprintf('Segno di theta: %+d  (%s)\n', segno, ...
            ternario(segno < 0, 'invertito: u > 0 fa diminuire l''encoder', 'come l''encoder'));

    % --- c) modello del motore: SEMPRE quelli identificati (k_XXXX_load, tau_XXXX_load)
    assert(exist(['k_' mot '_load'], 'var') && exist(['tau_' mot '_load'], 'var'), ...
           'Mancano k_%s_load / tau_%s_load in workspace (lancia prima parameters.m)', mot, mot);
    K   = eval(['k_' mot '_load']);
    tau = eval(['tau_' mot '_load']);
    % Solo controllo: quanto bene il modello identificato spiega la omega di questa prova
    R2m = bonta_modello(t, u, segno*w_m, K, tau);
    fprintf('Modello identificato: K = %.3f, tau = %.4f  (R^2 su questi dati = %.2f)\n', K, tau, R2m);
    if R2m < 0.7
        warning(['Motore %s: il modello identificato spiega poco questi dati (R^2 = %.2f). ' ...
                 'Il filtro funziona lo stesso, ma d_hat assorbira'' l''errore di modello.'], mot, R2m);
    end

    % --- d) Kalman con scansione di Q (KF.m)
    nome_uscita = fullfile(cartella_kf, ['stime_kf_motore' mot '.mat']);
    run('KF.m');

    % --- e) Q_d: ottimo della logL, oppure per banda se la logL e' piatta in Q_d
    qd_try = logspace(-6, 3, 200);
    polo_d = zeros(size(qd_try));
    for k = 1:numel(qd_try)
        Lk = lqe(Aa, eye(3), Ca, diag([0, Qw_opt, qd_try(k)]), Rn);
        polo_d(k) = min(abs(real(eig(Aa - Lk*Ca))));
    end
    [pu, iu] = unique(polo_d);
    qd_banda = 10^interp1(pu, log10(qd_try(iu)), banda_d, 'linear', 'extrap');
    perdita  = interp1(log10(qd_grid), -Lrel(ib,:), log10(qd_banda), 'linear', 'extrap');

    if Qd_opt >= qd_banda
        qd_fin = Qd_opt;   scelta = 'ottimo logL (disturbo gia'' abbastanza veloce)';
    elseif perdita < perdita_max
        qd_fin = qd_banda; scelta = sprintf('banda %g rad/s (perdita logL %.1f: Q_d poco identificabile)', banda_d, perdita);
    else
        qd_fin = Qd_opt;   scelta = sprintf('ottimo logL (la banda costerebbe %.0f di logL)', perdita);
    end
    fprintf('Q_d: ottimo = %.3g, per banda = %.3g  ->  uso %.3g  [%s]\n', Qd_opt, qd_banda, qd_fin, scelta);

    % --- f) filtro finale
    Qsel = diag([0, Qw_opt, qd_fin]);
    fattore_Rn = fattore_Rn_mot.(['m' mot]);
    L    = lqe(Aa, eye(3), Ca, Qsel, Rn*fattore_Rn);
    obs  = ss(Aa - L*Ca, [Ba, L], eye(3), 0);
    xhat = lsim(obs, [u, theta], t - t(1), x0, 'zoh');
    theta_hat = xhat(:,1);  omega_hat = xhat(:,2);  d_hat = xhat(:,3);

    kf.L = L;  kf.Qn = Qsel;  kf.obs = obs;  kf.Qd_opt = qd_fin;
    kf.Qd_ml = Qd_opt;  kf.segno_theta = segno;
    kf.Rn = Rn*fattore_Rn;  kf.Rn_fisica = Rn;  kf.fattore_Rn = fattore_Rn;
    kf.lqr = struct('theta_max', theta_max_lqr, 'omega_max', omega_max_lqr, 'u_max', u_max_lqr);
    save(nome_uscita, 't', 'u', 'theta', 'theta_hat', 'omega_hat', 'd_hat', 'kf');

    % --- g) LQR
    klqg   = lqr(Aa(1:2,1:2), Ba(1:2), Qx, Ru);
    p_ctrl = eig(Aa(1:2,1:2) - Ba(1:2)*klqg);
    p_obs  = eig(obs.A);

    fprintf('Q_omega = %.3g, Q_d = %.3g, Rn = %.3g (R fisica x%g)\n', Qw_opt, qd_fin, Rn*fattore_Rn, fattore_Rn);
    fprintf('Poli observer:  %s\n', mat2str(p_obs.', 3));
    fprintf('Poli controllo: %s\n', mat2str(p_ctrl.', 3));
    fprintf('klqg%s = [%.4g  %.4g]\n', mot, klqg);
    fprintf('d_hat (in moto): media %.3f V, deviazione %.3f V, range [%.2f, %.2f] V\n', ...
            mean(d_hat(mask)), std(d_hat(mask)), min(d_hat), max(d_hat));
    if max(abs(d_hat)) > 2
        warning('Motore %s: |d_hat| > 2 V: sospetto su segno di theta o su K.', mot);
    end
    v_obs  = sort(abs(p_obs), 'descend');           % i 2 poli piu' veloci: theta e omega
    rapp   = v_obs(2)/min(abs(p_ctrl));           % rispetto al polo LENTO del controllo
    fprintf('Velocita'': observer (theta, omega) %.0f rad/s, controllo (polo lento) %.0f rad/s -> rapporto %.1f\n', ...
            v_obs(2), min(abs(p_ctrl)), rapp);
    if rapp < 2
        warning('Motore %s: observer solo %.1f volte piu'' veloce del controllo (consigliato >= 2): riduci fattore_Rn o aumenta theta_max_lqr.', mot, rapp);
    end

    figure('Name', ['d_hat finale ' mot]);
    plot(t, d_hat); grid on; xlabel('t [s]'); ylabel('d\_hat [V]');
    title(sprintf('Motore %s: disturbo stimato (Q_d = %.2g)', mot, qd_fin));

    risultati.(['kf' mot])   = kf;
    risultati.(['klqg' mot]) = klqg;
    fatti{end+1} = mot; %#ok<SAGROW>
end

%% 3. Salva per Simulink e carica in workspace
assert(~isempty(fieldnames(risultati)), 'Nessun dato trovato: lancia prima salva_dati_kf dopo le prove.');
save(file_simulink, '-struct', 'risultati');
load(file_simulink);
fprintf('\nSalvato %s (rifatti oggi: %s). Contiene: %s\n', file_simulink, ...
        strjoin(fatti, ', '), strjoin(fieldnames(risultati)', ', '));

%% ===== Funzioni locali =====
function s = ternario(c, a, b)
    if c, s = a; else, s = b; end
end

function q = quantizzato(x, passo)
    % true se x e' fatto di multipli del passo dell'encoder
    r = x/passo;
    q = mean(abs(r - round(r))) < 0.05;
end

function R2 = bonta_modello(t, u, omega_mis, K, tau)
    % R^2 della velocita' prevista da K/(tau s + 1) * u rispetto a quella misurata
    omega_mod = lsim(tf(K, [tau 1]), u, t - t(1));
    R2 = 1 - sum((omega_mis - omega_mod).^2) / sum((omega_mis - mean(omega_mis)).^2);
end
fprintf('Ora rilancia setup e rifai il Build.\n');
