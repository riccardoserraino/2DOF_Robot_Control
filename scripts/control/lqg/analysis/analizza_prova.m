function R = analizza_prova(sorgente, varargin)
%ANALIZZA_PROVA  Tutti i grafici e gli indicatori di una prova, in un solo comando.
%   analizza_prova                    usa i segnali in workspace (subito dopo la prova o la
%                                     simulazione: xc_real/yc_real oppure xc_sim/yc_sim)
%   analizza_prova('ultima')          l'ultima prova salvata in data/lqg/prove/
%   analizza_prova('2026-11-23_...')  una prova salvata (nome in data/lqg/prove/, con o senza .mat,
%                                     oppure percorso completo)
%   R = analizza_prova(...)           restituisce gli indicatori
%
%   Opzioni (coppie nome-valore):
%     'grafici'   true/false   disegna le figure                          (default true)
%     'salva'     true/false   salva R in data/lqg/prove/analisi/             (default true se da file)
%     'u_sat'     6            [V] saturazione
%     'f_rumore'  10           [Hz] il "rumore" della tensione e' la parte sopra questa frequenza
%     'finestra'  1.0          [s] errore di contorno: punto piu' vicino del percorso desiderato
%                              cercato entro +-finestra secondi dall'istante attuale
%
%   Figure:
%     1 Piano XY            traiettoria desiderata e reale (una figura per gruppo: quadrato, rombo, ...)
%     2 Inseguimento        x, y nel tempo; errore di inseguimento e di contorno; velocita' del punto C
%     3 Osservatore         theta misurato e stimato, omega stimata, disturbo stimato (due motori)
%     4 Tensioni            u ai motori con la saturazione; scomposizione LQR theta / LQR omega / d / ff
%     5 Rumore              spettro della tensione e dei suoi termini, RMS sopra f_rumore
%     6 Prestazioni         errori, saturazione e tensione per giro, in funzione della velocita'
%
%   Indicatori:
%     errore di INSEGUIMENTO  |p_reale(t) - p_des(t)|       (ritardo compreso)
%     errore di CONTORNO      distanza dal percorso desiderato (non conta il ritardo lungo il percorso)

op = struct('grafici', true, 'salva', [], 'u_sat', 6, 'f_rumore', 10, 'finestra', 1.0);
for i = 1:2:numel(varargin), op.(varargin{i}) = varargin{i+1}; end
if nargin < 1, sorgente = ''; end
Ts = 0.002;
motori = {'3165', '3166'};

%% ===================== Dati =====================
[S, titolo, file] = carica(sorgente);
if isempty(op.salva), op.salva = ~isempty(file); end
info = S.info;

[t,  xr] = leggi_segnale(S, 'xc_real', Ts);
[~,  yr] = leggi_segnale(S, 'yc_real', Ts);
if isempty(xr)                                  % simulazione (Model_*): xc_sim / yc_sim
    [t,  xr] = leggi_segnale(S, 'xc_sim', Ts);
    [~,  yr] = leggi_segnale(S, 'yc_sim', Ts);
end
assert(~isempty(xr), 'Mancano xc_real / yc_real (o xc_sim / yc_sim): non posso analizzare la prova.');
[td, xd] = leggi_segnale(S, 'xc_des', Ts);
[~,  yd] = leggi_segnale(S, 'yc_des', Ts);
traj_nome = '';
if isfield(info, 'traiettoria') && isfield(info.traiettoria, 'nome'), traj_nome = info.traiettoria.nome; end
if isempty(xd)                                  % desiderata non registrata: la rigenero
    assert(~isempty(traj_nome) && ~strcmp(traj_nome, 'sconosciuta'), 'Mancano xc_des / yc_des.');
    tr = genera_traiettoria(traj_nome, 'verifica', false);
    td = tr.t;  xd = tr.x;  yd = tr.y;
end
n  = min(numel(t), numel(yr));  t = t(1:n);  xr = xr(1:n);  yr = yr(1:n);
xd = interp1(td, xd, t, 'linear', 'extrap');
yd = interp1(td(1:numel(yd)), yd, t, 'linear', 'extrap');

% fasi della traiettoria (giri, figure, spostamenti)
fasi = struct('t_ini', {}, 't_fin', {}, 'tipo', {}, 'gruppo', {}, 'giro', {}, 'periodo', {});
if isfield(info, 'traiettoria') && isfield(info.traiettoria, 'fasi')
    fasi = info.traiettoria.fasi;
else
    [fasi, traj_nome] = riconosci_traiettoria(t, xd, yd);
end
gruppi = unique({fasi(~cellfun(@isempty, {fasi.gruppo})).gruppo}, 'stable');

%% ===================== Errori =====================
e_ins = hypot(xr - xd, yr - yd);
e_con = errore_contorno(xr, yr, xd, yd, round(op.finestra/Ts));
v_des = [0; hypot(diff(xd), diff(yd))]/Ts;

% motori
M = struct();
for j = 1:2
    m = motori{j};
    [~, M(j).u]     = leggi_segnale(S, ['u_' m], Ts);
    [~, M(j).uff]   = leggi_segnale(S, ['uff_' m], Ts);
    [~, M(j).err]   = leggi_segnale(S, ['err_' m], Ts);
    [~, M(j).th]    = leggi_segnale(S, ['thmis_' m], Ts);
    [~, M(j).th_h]  = leggi_segnale(S, ['theta_' m '_estim'], Ts);
    [~, M(j).om_h]  = leggi_segnale(S, ['omega_' m '_estim'], Ts);
    [~, M(j).d_h]   = leggi_segnale(S, ['disturb_' m '_estim'], Ts);
    for f = {'u', 'uff', 'err', 'th', 'th_h', 'om_h', 'd_h'}
        if ~isempty(M(j).(f{1})), M(j).(f{1}) = adatta(M(j).(f{1}), n); end
    end
    M(j).klqg = [];
    if isfield(info, ['klqg' m]), M(j).klqg = info.(['klqg' m]); end
    % scomposizione della tensione: u = -K1*err_theta - K2*err_omega - d_hat - u_ff
    M(j).ok_scomp = ~isempty(M(j).err) && ~isempty(M(j).klqg) && ~isempty(M(j).d_h) && ~isempty(M(j).uff);
    if M(j).ok_scomp
        M(j).u_th = -M(j).klqg(1)*M(j).err(:,1);
        M(j).u_om = -M(j).klqg(2)*M(j).err(:,2);
        M(j).u_d  = -M(j).d_h;
        M(j).u_ff = -M(j).uff;
        somma = M(j).u_th + M(j).u_om + M(j).u_d + M(j).u_ff;
        if ~isempty(M(j).u)
            k = abs(M(j).u) < op.u_sat - 0.01;
            M(j).scarto_scomp = max(abs(somma(k) - M(j).u(k)));
        end
    end
    if ~isempty(M(j).u)
        M(j).sat = abs(M(j).u) >= op.u_sat - 0.02;
    else
        M(j).sat = false(n,1);
    end
end
ha_u = ~isempty(M(1).u) && ~isempty(M(2).u);

%% ===================== Indicatori per fase =====================
F = struct('gruppo', {}, 'giro', {}, 'periodo_s', {}, 't_ini', {}, 'v_media_mm_s', {}, ...
           'ins_RMS_mm', {}, 'ins_max_mm', {}, 'con_RMS_mm', {}, 'con_max_mm', {}, ...
           'err_dopo_mm', {}, 't_assest_ms', {}, 'u_max_V', {}, 'sat_3165_pc', {}, 'sat_3166_pc', {});
k_tutte = false(n,1);
for i = 1:numel(fasi)
    if isempty(fasi(i).gruppo), continue; end
    D = fasi(i).t_fin - fasi(i).t_ini;
    mg = min(0.05, 0.1*D);
    k = t >= fasi(i).t_ini + mg & t < fasi(i).t_fin - mg;
    if nnz(k) < 5, continue; end
    k_tutte = k_tutte | k;
    r = struct();
    r.gruppo = fasi(i).gruppo;  r.giro = fasi(i).giro;  r.periodo_s = fasi(i).periodo;
    r.t_ini  = fasi(i).t_ini;
    r.v_media_mm_s = 1e3*sum(hypot(diff(xd(k)), diff(yd(k))))/(nnz(k)*Ts);
    r.ins_RMS_mm = 1e3*rms_(e_ins(k));   r.ins_max_mm = 1e3*max(e_ins(k));
    r.con_RMS_mm = 1e3*rms_(e_con(k));   r.con_max_mm = 1e3*max(e_con(k));
    r.err_dopo_mm = NaN;  r.t_assest_ms = NaN;
    if i < numel(fasi) && strcmp(fasi(i+1).tipo, 'fermo') && isempty(fasi(i+1).gruppo)
        kp = find(t >= fasi(i+1).t_ini & t < fasi(i+1).t_fin);       % sosta dopo il giro/spostamento
        if ~isempty(kp)
            r.err_dopo_mm = 1e3*max(e_ins(kp));
            ultimo = find(e_ins(kp) > 0.5e-3, 1, 'last');
            if isempty(ultimo), r.t_assest_ms = 0; else, r.t_assest_ms = 1e3*(t(kp(ultimo)) - fasi(i).t_fin); end
        end
    end
    if ha_u
        r.u_max_V = max(abs([M(1).u(k); M(2).u(k)]));
        r.sat_3165_pc = 100*mean(M(1).sat(k));  r.sat_3166_pc = 100*mean(M(2).sat(k));
    else
        r.u_max_V = NaN;  r.sat_3165_pc = NaN;  r.sat_3166_pc = NaN;
    end
    F(end+1) = r; %#ok<AGROW>
end
if ~any(k_tutte), k_tutte = t >= 1.0; end           % nessuna fase: tutto tranne il primo secondo

% fermo (per il rumore): tratti fermi senza gruppo, lunghi almeno 0.6 s
k_fermo = false(n,1);
for i = 1:numel(fasi)
    if strcmp(fasi(i).tipo, 'fermo') && (fasi(i).t_fin - fasi(i).t_ini) >= 0.6
        k_fermo = k_fermo | (t >= fasi(i).t_ini + 0.1 & t < fasi(i).t_fin - 0.1);
    end
end

%% ===================== Indicatori globali =====================
G = struct();
G.ins_RMS_mm = 1e3*rms_(e_ins(k_tutte));   G.ins_max_mm = 1e3*max(e_ins(k_tutte));
G.con_RMS_mm = 1e3*rms_(e_con(k_tutte));   G.con_max_mm = 1e3*max(e_con(k_tutte));
for j = 1:2
    m = motori{j};
    if isempty(M(j).u), continue; end
    G.(['u_max_' m]) = max(abs(M(j).u));
    G.(['sat_pc_' m]) = 100*mean(M(j).sat);
    G.(['TV_' m]) = sum(abs(diff(M(j).u)))/(n*Ts);
    G.(['rumore_u_mV_' m]) = 1e3*rms_alta(M(j).u, true(n,1), Ts, op.f_rumore);
    if any(k_fermo), G.(['rumore_u_fermo_mV_' m]) = 1e3*rms_alta(M(j).u, k_fermo, Ts, op.f_rumore); end
    if M(j).ok_scomp
        for f = {'u_th', 'u_om', 'u_d', 'u_ff'}
            G.(['rumore_' f{1} '_mV_' m]) = 1e3*rms_alta(M(j).(f{1}), true(n,1), Ts, op.f_rumore);
        end
    end
end

%% ===================== Riassunto =====================
fprintf('\n================ %s ================\n', titolo);
if isfield(info, 'nota') && ~isempty(info.nota), fprintf('Nota: %s\n', info.nota); end
if ~isempty(traj_nome), fprintf('Traiettoria: %s (%.1f s registrati)\n', traj_nome, t(end) - t(1)); end
for j = 1:2
    m = motori{j};
    if isfield(info, ['kf' m]) && isfield(info.(['kf' m]), 'fattore_Rn')
        c = info.(['kf' m]);
        fprintf('  %s: Q_omega %.3g, Q_d %.3g, R x%g, klqg [%.2f %.3f] (theta_max %.1f gradi)\n', m, ...
                c.Qn(2,2), c.Qn(3,3), c.fattore_Rn, M(j).klqg, 6/M(j).klqg(1)*180/pi);
    elseif ~isempty(M(j).klqg)
        fprintf('  %s: klqg [%.2f %.3f] (theta_max %.1f gradi)\n', m, M(j).klqg, 6/M(j).klqg(1)*180/pi);
    end
end
fprintf('\nErrore di inseguimento: RMS %.3f mm, max %.2f mm\n', G.ins_RMS_mm, G.ins_max_mm);
fprintf('Errore di contorno:     RMS %.3f mm, max %.2f mm\n', G.con_RMS_mm, G.con_max_mm);
for j = 1:2
    m = motori{j};
    if ~isfield(G, ['u_max_' m]), continue; end
    fprintf('Motore %s: |u| max %.2f V, in saturazione %.1f%% del tempo, TV %.1f V/s, rumore u (>%g Hz) %.1f mV', ...
            m, G.(['u_max_' m]), G.(['sat_pc_' m]), G.(['TV_' m]), op.f_rumore, G.(['rumore_u_mV_' m]));
    if isfield(G, ['rumore_u_fermo_mV_' m]), fprintf(' (da fermo %.1f mV)', G.(['rumore_u_fermo_mV_' m])); end
    fprintf('\n');
    if M(j).ok_scomp
        fprintf('   rumore per termine: LQR theta %.1f, LQR omega %.1f, d_hat %.1f, feedforward %.1f mV', ...
                G.(['rumore_u_th_mV_' m]), G.(['rumore_u_om_mV_' m]), G.(['rumore_u_d_mV_' m]), G.(['rumore_u_ff_mV_' m]));
        if isfield(M(j), 'scarto_scomp') && ~isempty(M(j).scarto_scomp)
            fprintf('   [somma dei termini = u: scarto %.1e V]', M(j).scarto_scomp);
        end
        fprintf('\n');
    end
end
if ~isempty(F)
    fprintf('\nPer gruppo:\n');
    for g = 1:numel(gruppi)
        kk = strcmp({F.gruppo}, gruppi{g});
        kg = false(n,1);
        for i = 1:numel(fasi)
            if strcmp(fasi(i).gruppo, gruppi{g}), kg = kg | (t >= fasi(i).t_ini & t < fasi(i).t_fin); end
        end
        fprintf('  %-16s inseguimento RMS %.3f mm, contorno RMS %.3f mm, max %.2f mm, saturazione %.1f%%\n', ...
                gruppi{g}, 1e3*rms_(e_ins(kg)), 1e3*rms_(e_con(kg)), max([F(kk).ins_max_mm]), ...
                max([[F(kk).sat_3165_pc], [F(kk).sat_3166_pc]]));
    end
    fprintf('\nPer fase:\n');
    if exist('struct2table', 'file') || exist('struct2table', 'builtin')
        disp(struct2table(F));
    else
        fprintf('%-16s %4s %8s %9s %9s %9s %9s %8s %7s\n', 'gruppo', 'giro', 'periodo', 'v[mm/s]', ...
                'insRMS', 'insMax', 'conRMS', 'uMax', 'sat%');
        for i = 1:numel(F)
            fprintf('%-16s %4d %8.2f %9.1f %9.3f %9.2f %9.3f %8.2f %7.1f\n', F(i).gruppo, F(i).giro, ...
                    F(i).periodo_s, F(i).v_media_mm_s, F(i).ins_RMS_mm, F(i).ins_max_mm, F(i).con_RMS_mm, ...
                    F(i).u_max_V, max(F(i).sat_3165_pc, F(i).sat_3166_pc));
        end
    end
end

R = struct('titolo', titolo, 'file', file, 'traiettoria', traj_nome, 'globali', G, 'fasi', F, 'opzioni', op);
if op.salva && ~isempty(file)
    [cart, nm] = fileparts(file);
    cart_a = fullfile(cart, 'analisi');
    if ~isfolder(cart_a), mkdir(cart_a); end
    save(fullfile(cart_a, [nm '_analisi.mat']), 'R');
end
if ~op.grafici, return; end

%% ===================== Figure =====================
col = lines(max(7, numel(gruppi)));
cg  = @(g) col(mod(find(strcmp(gruppi, g)) - 1, size(col,1)) + 1, :);

% ---- 1. Piano XY ----
figure('Name', ['XY - ' titolo]);
if isempty(gruppi)
    plot(1e3*xd, 1e3*yd, 'k--', 1e3*xr, 1e3*yr, 'b');  axis equal; grid on;
    xlabel('x [mm]'); ylabel('y [mm]'); legend('desiderata', 'reale', 'Location', 'best');
    title(sprintf('contorno RMS %.3f mm, max %.2f mm', G.con_RMS_mm, G.con_max_mm));
else
    ng = numel(gruppi);  nc = min(ng, 3);  nr = ceil(ng/nc);
    for g = 1:ng
        subplot(nr, nc, g);  hold on;
        ii = find(strcmp({fasi.gruppo}, gruppi{g}));
        kg = false(n,1);
        for i = ii, kg = kg | (t >= fasi(i).t_ini & t < fasi(i).t_fin); end
        plot(1e3*xd(kg), 1e3*yd(kg), 'k.', 'MarkerSize', 2);
        nq = max(numel(ii), 2);
        cc = [linspace(0.1, 0.9, nq).', linspace(0.35, 0.1, nq).', linspace(0.9, 0.15, nq).'];   % dal blu (lento) al rosso (veloce)
        leg = {'desiderata'};
        for q = 1:numel(ii)
            i = ii(q);  k = t >= fasi(i).t_ini & t < fasi(i).t_fin;
            plot(1e3*xr(k), 1e3*yr(k), 'Color', cc(q,:));
            if fasi(i).periodo > 0
                leg{end+1} = sprintf('%d (%g s)', fasi(i).giro, fasi(i).periodo); %#ok<AGROW>
            else
                leg{end+1} = sprintf('%d', fasi(i).giro); %#ok<AGROW>
            end
        end
        axis equal; grid on; xlabel('x [mm]'); ylabel('y [mm]'); title(gruppi{g});
        if numel(leg) <= 8, legend(leg, 'Location', 'eastoutside', 'FontSize', 7); end
    end
end

% ---- 2. Inseguimento ----
figure('Name', ['Inseguimento - ' titolo]);
a1 = subplot(4,1,1);  plot(t, 1e3*xd, 'k--', t, 1e3*xr, 'b');  grid on;  ylabel('x [mm]');
legend('desiderata', 'reale', 'Location', 'best');  title(titolo, 'Interpreter', 'none');
a2 = subplot(4,1,2);  plot(t, 1e3*yd, 'k--', t, 1e3*yr, 'b');  grid on;  ylabel('y [mm]');
a3 = subplot(4,1,3);  ombreggia(fasi, gruppi, cg, [0, max(1.1e3*max(e_ins(k_tutte)), 0.5)]);
plot(t, 1e3*e_ins, 'r', t, 1e3*e_con, 'm');  grid on;  ylabel('errore [mm]');
legend('inseguimento', 'contorno', 'Location', 'northwest');
a4 = subplot(4,1,4);  plot(t, 1e3*v_des, 'k');  grid on;  ylabel('|v_{des}| [mm/s]');  xlabel('t [s]');
linkaxes([a1 a2 a3 a4], 'x');  xlim([t(1) t(end)]);

% ---- 3. Osservatore ----
if any(arrayfun(@(s) ~isempty(s.th_h), M))
    figure('Name', ['Osservatore - ' titolo]);
    ax = [];
    for j = 1:2
        m = motori{j};
        ax(end+1) = subplot(3,2,j); hold on; %#ok<AGROW>
        if ~isempty(M(j).th),   plot(t, M(j).th*180/pi, 'Color', [0.6 0.6 0.6]); end
        if ~isempty(M(j).th_h), plot(t, M(j).th_h*180/pi, 'b'); end
        grid on;  ylabel('\theta [gradi]');  title(['Motore ' m ' (coordinate del modello)']);
        legend('misurato', 'stimato', 'Location', 'best');
        ax(end+1) = subplot(3,2,2+j); hold on; %#ok<AGROW>
        if ~isempty(M(j).th)
            w_mis = derivata(M(j).th, Ts, 0.02);
            plot(t, w_mis, 'Color', [0.6 0.6 0.6]);
        end
        if ~isempty(M(j).om_h), plot(t, M(j).om_h, 'b'); end
        grid on;  ylabel('\omega [rad/s]');  legend('da \theta misurato (filtrata 20 ms)', 'stimata', 'Location', 'best');
        ax(end+1) = subplot(3,2,4+j); %#ok<AGROW>
        if ~isempty(M(j).d_h), plot(t, M(j).d_h, 'b'); end
        grid on;  ylabel('d stimato [V]');  xlabel('t [s]');
    end
    linkaxes(ax, 'x');  xlim(ax(1), [t(1) t(end)]);
end

% ---- 4. Tensioni ----
if ha_u
    figure('Name', ['Tensioni - ' titolo]);
    ax = [];
    for j = 1:2
        m = motori{j};
        ax(end+1) = subplot(2,2,j); %#ok<AGROW>
        ombreggia(fasi, gruppi, cg, 1.15*op.u_sat*[-1 1]);
        plot(t, M(j).u, 'b');
        plot([t(1) t(end)], op.u_sat*[1 1], 'k--', [t(1) t(end)], -op.u_sat*[1 1], 'k--');
        grid on;  ylim(1.15*op.u_sat*[-1 1]);  ylabel('u [V]');
        title(sprintf('Motore %s: saturazione %.1f%% del tempo', m, G.(['sat_pc_' m])));
        ax(end+1) = subplot(2,2,2+j); %#ok<AGROW>
        if M(j).ok_scomp
            plot(t, M(j).u_ff, 'k', t, M(j).u_th, 'b', t, M(j).u_om, 'r', t, M(j).u_d, 'g');
            legend('feedforward', 'LQR \theta', 'LQR \omega', '-d stimato', 'Location', 'best');
        else
            text(0.1, 0.5, 'scomposizione non disponibile (servono err, uff, disturb e klqg)', 'Units', 'normalized');
        end
        grid on;  ylabel('[V]');  xlabel('t [s]');
    end
    linkaxes(ax, 'x');  xlim(ax(1), [t(1) t(end)]);
end

% ---- 5. Rumore ----
if ha_u
    figure('Name', ['Rumore - ' titolo]);
    for j = 1:2
        m = motori{j};
        subplot(2,2,j);
        [f, P] = psd_welch(M(j).u, Ts);
        loglog(f, sqrt(P), 'k');  hold on;  leg = {'u'};
        if M(j).ok_scomp
            nomi_t = {'u_th', 'u_om', 'u_d'};  cc = 'brg';  et = {'LQR \theta', 'LQR \omega', '-d stimato'};
            for q = 1:3
                [f, P] = psd_welch(M(j).(nomi_t{q}), Ts);
                loglog(f, sqrt(P), cc(q));  leg{end+1} = et{q}; %#ok<AGROW>
            end
        end
        plot(op.f_rumore*[1 1], ylim, 'k:');
        grid on;  xlim([0.5 1/(2*Ts)]);  xlabel('f [Hz]');  ylabel('[V/\surdHz]');
        title(['Motore ' m ': spettro della tensione']);  legend(leg, 'Location', 'southwest');
        subplot(2,2,2+j);
        if M(j).ok_scomp
            v = [G.(['rumore_u_th_mV_' m]), G.(['rumore_u_om_mV_' m]), G.(['rumore_u_d_mV_' m]), ...
                 G.(['rumore_u_ff_mV_' m]), G.(['rumore_u_mV_' m])];
            bar(v);  set(gca, 'XTickLabel', {'\theta', '\omega', 'd', 'ff', 'u'});
        else
            bar(G.(['rumore_u_mV_' m]));  set(gca, 'XTickLabel', {'u'});
        end
        grid on;  ylabel(sprintf('RMS sopra %g Hz [mV]', op.f_rumore));
        title(['Motore ' m ': da dove viene il rumore']);
    end
end

% ---- 6. Prestazioni per fase ----
if ~isempty(F)
    figure('Name', ['Prestazioni - ' titolo]);
    voci = {'ins_RMS_mm', 'con_RMS_mm', 'ins_max_mm', 'sat'};
    tit  = {'Errore di inseguimento RMS [mm]', 'Errore di contorno RMS [mm]', ...
            'Errore di inseguimento max [mm]', 'Tempo in saturazione [% della fase]'};
    for s = 1:4
        subplot(2,2,s);  hold on;
        for g = 1:numel(gruppi)
            kk = strcmp({F.gruppo}, gruppi{g});
            if strcmp(voci{s}, 'sat'), y = max([F(kk).sat_3165_pc; F(kk).sat_3166_pc], [], 1);
            else, y = [F(kk).(voci{s})]; end
            plot([F(kk).v_media_mm_s], y, 'o-', 'Color', cg(gruppi{g}), 'LineWidth', 1.2);
        end
        grid on;  xlabel('velocita'' media del punto C [mm/s]');  title(tit{s});
        legend(gruppi, 'Location', 'northwest');
    end
end
end

% =========================================================================
function [S, titolo, file] = carica(sorgente)
file = '';
if isempty(sorgente)                                    % workspace
    nomi = evalin('base', 'who');
    schemi = {'^(xc|yc)_(des|real|sim)$', '^(u|uff|err|thmis|dhat|dati)_\d{4}$', '^(theta|omega|disturb)_\d{4}_estim$'};
    S = struct();
    for i = 1:numel(nomi)
        if any(~cellfun(@isempty, regexp(nomi{i}, schemi, 'once')))
            S.(nomi{i}) = evalin('base', nomi{i});
        end
    end
    if evalin('base', 'exist(''out'', ''var'')')
        out = evalin('base', 'out');
        if isa(out, 'Simulink.SimulationOutput')
            for nm = out.who'
                if any(~cellfun(@isempty, regexp(nm{1}, schemi, 'once'))), S.(nm{1}) = out.get(nm{1}); end
            end
        end
    end
    info = struct('nota', '');
    if evalin('base', 'exist(''traj'', ''var'')')
        tr = evalin('base', 'traj');
        info.traiettoria = struct('nome', tr.nome, 'durata', tr.durata, 'fasi', tr.fasi);
    end
    for m = {'3165', '3166'}
        if evalin('base', sprintf('exist(''klqg%s'', ''var'')', m{1}))
            info.(['klqg' m{1}]) = evalin('base', ['klqg' m{1}]);
        end
        if evalin('base', sprintf('exist(''kf%s'', ''var'')', m{1}))
            k = evalin('base', ['kf' m{1}]);
            info.(['kf' m{1}]) = struct('Qn', k.Qn);
            if isfield(k, 'fattore_Rn'), info.(['kf' m{1}]).fattore_Rn = k.fattore_Rn; end
        end
    end
    S.info = info;
    titolo = 'prova in workspace';
    return
end
cart = fullfile(cartella_progetto(), 'data', 'lqg', 'prove');
if strcmpi(sorgente, 'ultima')
    d = dir(fullfile(cart, '*.mat'));
    assert(~isempty(d), 'Nessuna prova in data/lqg/prove/.');
    [~, i] = max([d.datenum]);
    file = fullfile(cart, d(i).name);
elseif isfile(sorgente)
    file = sorgente;
else
    [~, nm, ext] = fileparts(sorgente);
    if isempty(ext), ext = '.mat'; end
    file = fullfile(cart, [nm ext]);
    assert(isfile(file), 'Non trovo la prova %s in data/lqg/prove/.', [nm ext]);
end
S = load(file);
[~, titolo] = fileparts(file);
if ~isfield(S, 'info'), S.info = struct('nota', ''); end
end

function [fasi, nome] = riconosci_traiettoria(t, xd, yd)
% Prova vecchia senza info: cerco la traiettoria che coincide con quella registrata
fasi = struct('t_ini', {}, 't_fin', {}, 'tipo', {}, 'gruppo', {}, 'giro', {}, 'periodo', {});
nome = '';
cand = {'prova_finale', 'saturazione_figure', 'saturazione_assi', 'raccolta_dati', 'quadrato', 'rombo', 'cerchio'};
for i = 1:numel(cand)
    tr = genera_traiettoria(cand{i}, 'verifica', false);
    if abs(tr.durata - (t(end) - t(1))) > 1.0, continue; end
    xc = interp1(tr.t, tr.x, t, 'linear', 'extrap');  yc = interp1(tr.t, tr.y, t, 'linear', 'extrap');
    if max(hypot(xc - xd, yc - yd)) < 1e-6
        fasi = tr.fasi;  nome = cand{i};
        fprintf('(prova senza info: riconosciuta la traiettoria ''%s'')\n', nome);
        return
    end
end
fprintf('(prova senza info e traiettoria non riconosciuta: niente indicatori per giro)\n');
end

function e = errore_contorno(xr, yr, xd, yd, W)
% Distanza di ogni punto reale dal percorso desiderato (spezzata tra i campioni),
% cercando il punto piu' vicino entro +-W campioni dallo stesso istante.
n = numel(xr);
best = inf(n,1);  ib = (1:n).';
for s = -W:W
    j = min(max((1:n).' + s, 1), n);
    d = (xr - xd(j)).^2 + (yr - yd(j)).^2;
    m = d < best;
    best(m) = d(m);  ib(m) = j(m);
end
e = sqrt(best);
for s = [-1 0]                                  % proiezione sui due segmenti attorno al punto piu' vicino
    a = ib + s;  b = a + 1;
    ok = a >= 1 & b <= n;
    A = [xd(a(ok)), yd(a(ok))];  B = [xd(b(ok)), yd(b(ok))];
    AB = B - A;  AQ = [xr(ok), yr(ok)] - A;
    L2 = sum(AB.^2, 2);
    u = min(max(sum(AQ.*AB, 2)./max(L2, eps), 0), 1);
    P = A + u.*AB;
    dd = hypot(xr(ok) - P(:,1), yr(ok) - P(:,2));
    e(ok) = min(e(ok), dd);
end
end

function ombreggia(fasi, gruppi, cg, yl)
hold on;
for i = 1:numel(fasi)
    if isempty(fasi(i).gruppo), continue; end
    patch([fasi(i).t_ini fasi(i).t_fin fasi(i).t_fin fasi(i).t_ini], [yl(1) yl(1) yl(2) yl(2)], ...
          0.75 + 0.25*cg(fasi(i).gruppo), 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
ylim(yl);
end

function v = adatta(v, n)
% stessa lunghezza dei segnali di posizione
if size(v,1) >= n, v = v(1:n,:); else, v(end+1:n,:) = NaN; end
end

function r = rms_(x)
x = x(~isnan(x));
r = sqrt(mean(x.^2));
end

function r = rms_alta(x, k, Ts, fc)
% RMS della parte di x sopra fc [Hz], calcolata su ogni tratto contiguo in cui k e' vero
x = x(:);  k = k(:) & ~isnan(x);
d = diff([0; k; 0]);  ini = find(d == 1);  fin = find(d == -1) - 1;
s2 = 0;  nt = 0;
for i = 1:numel(ini)
    y = x(ini(i):fin(i));
    N = numel(y);
    if N < 32, continue; end
    n_ = (0:N-1).';
    y = y - polyval(polyfit(n_, y, 1), n_);
    Y = fft(y);
    f = (0:N-1).'/(N*Ts);  f = min(f, 1/Ts - f);
    Y(f < fc) = 0;
    s2 = s2 + sum(real(ifft(Y)).^2);  nt = nt + N;
end
r = sqrt(s2/max(nt, 1));
end

function [f, P] = psd_welch(x, Ts)
% Densita' spettrale (Welch, finestra di Hann, 4096 campioni, sovrapposizione 50%)
x = x(:);  x(isnan(x)) = 0;
L = min(4096, 2^floor(log2(numel(x))));
w = 0.5 - 0.5*cos(2*pi*(0:L-1).'/(L-1));
passo = L/2;  nseg = floor((numel(x) - L)/passo) + 1;
P = zeros(L/2+1, 1);
for i = 1:nseg
    y = x((i-1)*passo + (1:L));
    y = (y - mean(y)).*w;
    Y = fft(y);
    P = P + abs(Y(1:L/2+1)).^2;
end
P = P/(nseg*sum(w.^2)/Ts);
P(2:end-1) = 2*P(2:end-1);
f = (0:L/2).'/(L*Ts);
end

function w = derivata(x, Ts, T_media)
% derivata con media mobile di T_media secondi (per confrontare omega stimata e misurata)
n = max(1, round(T_media/Ts));
xs = conv(x, ones(n,1)/n, 'same');
w = gradient(xs, Ts);
end

function P = cartella_progetto()
% Radice della repo: la prima cartella sopra questo file con data/ e scripts/ (lqg_root)
P = lqg_root();
end
