%% SALVA_DATI_KF: dati per stimare il Kalman (lancialo SUBITO dopo la prova di raccolta dati)
% Prova: CNC_LQG.slx con setup_cfg.trajectory = 'raccolta_dati' in setup.m (121.7 s) e i blocchi
% "Data Identification" (To Workspace dati_3165 / dati_3166, Mux [tempo, u, theta]) attivi.
% Cerca in 'out' (o direttamente in workspace) le due registrazioni e salva ogni motore che si e'
% mosso in data/lqg/dati_lab_3165.mat / dati_lab_3166.mat (variabili t, u, theta).
% Un motore fermo (escursione < 5 gradi) non viene salvato. La versione precedente di ogni file
% viene copiata in dati_lab_XXXX_prec.mat. Poi: datiKFProcessing.
% (NON e' il salvataggio delle prove per il confronto dei controllori: per quello c'e' salvaprove.)

durata_attesa_ = 121.7;          % [s] durata della prova (traj_raccolta_dati)
motori_  = {'3165', '3166'};
salvati_ = 0;
for k_ = 1:numel(motori_)
    nome_ = ['dati_' motori_{k_}];

    % Il To Workspace scrive dentro 'out' (Single simulation output attivo)
    % oppure direttamente in workspace (External mode / QUARC): provo entrambi
    if exist('out', 'var') && isa(out, 'Simulink.SimulationOutput') && ismember(nome_, out.who)
        reg_ = out.get(nome_);
    elseif exist(nome_, 'var')
        reg_ = eval(nome_);
    else
        continue
    end

    % Matrice dei dati, qualunque sia il formato del To Workspace
    if isa(reg_, 'timeseries')
        X_ = squeeze(reg_.Data);
    elseif isstruct(reg_)                    % Structure With Time
        X_ = squeeze(reg_.signals.values);
    else                                     % Array
        X_ = squeeze(reg_);
    end
    if size(X_,1) == 3 && size(X_,2) ~= 3
        X_ = X_.';                           % 3xN -> Nx3
    end
    if size(X_,2) < 3
        warning('%s ha %d colonne invece di 3 [tempo, u, theta]: controlla il Mux. Non salvato.', ...
                nome_, size(X_,2));
        continue
    end
    M_ = X_(:, 1:3);                         % [tempo, u, theta]

    escursione_ = (max(M_(:,3)) - min(M_(:,3)))*180/pi;
    if escursione_ < 5
        fprintf('Motore %s: fermo (escursione %.1f gradi), non salvato.\n', motori_{k_}, escursione_);
        continue
    end

    t = M_(:,1);  u = M_(:,2);  theta = M_(:,3);
    file_ = fullfile(lqg_root(), 'data', 'lqg', ['dati_lab_' motori_{k_} '.mat']);
    if isfile(file_)
        copyfile(file_, strrep(file_, '.mat', '_prec.mat'));   % la prova precedente non si perde
    end
    save(file_, 't', 'u', 'theta');
    salvati_ = salvati_ + 1;

    fprintf('Motore %s salvato in %s: Ts = %.4g s, durata = %.1f s, u in [%.2f, %.2f] V, theta in [%.1f, %.1f] gradi\n', ...
            motori_{k_}, file_, t(2)-t(1), t(end)-t(1), min(u), max(u), min(theta)*180/pi, max(theta)*180/pi);
    if t(end) - t(1) < durata_attesa_ - 1
        warning('Durata %.1f s < %.1f s: aumenta la Duration del buffer di External mode.', ...
                t(end)-t(1), durata_attesa_);
    end

    figure('Name', ['Prova motore ' motori_{k_}]);
    subplot(2,1,1); plot(t, u); grid on; ylabel('u [V]');
    title(['Motore ' motori_{k_}]);
    subplot(2,1,2); plot(t, theta*180/pi); grid on; ylabel('\theta [gradi]'); xlabel('t [s]');
end
if salvati_ == 0
    warning(['Nessun motore salvato: in workspace non ci sono dati_3165 / dati_3166 ' ...
             '(ne'' dentro out). Controlla i nomi dei To Workspace e scrivi who per vedere cosa c''e''.']);
end
clear durata_attesa_ motori_ salvati_ k_ nome_ reg_ X_ M_ escursione_ file_