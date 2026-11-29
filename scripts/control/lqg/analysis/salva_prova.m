function file = salva_prova(nota)
%SALVA_PROVA  Salva tutti i segnali della prova appena fatta, con la configurazione usata.
%   salva_prova                     nome automatico: data_ora_traiettoria.mat
%   salva_prova('filtro d 10')      aggiunge una nota al nome e dentro il file
%   file = salva_prova(...)         restituisce il percorso del file salvato
%
%   Prende dal workspace (o da 'out', se c'e') tutte le variabili dei To Workspace del modello:
%     xc_des, yc_des, xc_real, yc_real
%     u_XXXX, uff_XXXX, err_XXXX, thmis_XXXX, theta_XXXX_estim, omega_XXXX_estim, disturb_XXXX_estim
%     dati_XXXX, simout, e ogni altra variabile che inizia con questi prefissi
%   e salva in data/lqg/prove/ un file con:
%     - i segnali con il loro nome originale
%     - info: data, nota, traiettoria (nome, durata, fasi), Kalman e LQG usati
%       (Q, R, fattore R, guadagni, theta_max dell'LQR), durata registrata
%   Il file si rianalizza quando vuoi con analizza_prova('nome_file').

if nargin < 1, nota = ''; end
PROGETTO = cartella_progetto();
cartella = fullfile(PROGETTO, 'data', 'lqg', 'prove');
if ~isfolder(cartella), mkdir(cartella); end

%% Segnali
schemi = {'^(xc|yc)_(des|real|sim)$', '^(u|uff|err|thmis|dhat|dati)_\d{4}$', ...
          '^(theta|omega|disturb)_\d{4}_estim$', '^simout$'};
nomi_ws = evalin('base', 'who');
S = struct();
for i = 1:numel(nomi_ws)
    if any(~cellfun(@isempty, regexp(nomi_ws{i}, schemi, 'once')))
        S.(nomi_ws{i}) = evalin('base', nomi_ws{i});
    end
end
if evalin('base', 'exist(''out'', ''var'')')                   % Single simulation output
    out = evalin('base', 'out');
    if isa(out, 'Simulink.SimulationOutput')
        for nm = out.who'
            if any(~cellfun(@isempty, regexp(nm{1}, schemi, 'once'))) && ~isfield(S, nm{1})
                S.(nm{1}) = out.get(nm{1});
            end
        end
    end
end
nomi = fieldnames(S);
assert(~isempty(nomi), ['Nessun segnale trovato in workspace (xc_real, u_3165, ...). ' ...
                        'La prova e'' finita e i dati sono stati caricati dal target?']);

%% Configurazione
info = struct();
info.data  = datestr(now, 'yyyy-mm-dd HH:MM:SS');
info.nota  = nota;
info.segnali = nomi;
if evalin('base', 'exist(''traj'', ''var'')')
    tr = evalin('base', 'traj');
    info.traiettoria = struct('nome', tr.nome, 'descrizione', tr.descrizione, 'durata', tr.durata, ...
                              'Ts', tr.Ts, 'fasi', tr.fasi, 'opzioni', tr.opzioni);
    nome_traj = tr.nome;
else
    warning('traj non trovata in workspace (setup non lanciato?): salvo senza la tabella delle fasi.');
    info.traiettoria = struct('nome', 'sconosciuta');
    nome_traj = 'sconosciuta';
end
for m = {'3165', '3166'}
    if evalin('base', sprintf('exist(''kf%s'', ''var'')', m{1}))
        k = evalin('base', ['kf' m{1}]);
        c = struct('Qn', k.Qn, 'L', k.L);
        for f = {'Rn', 'Rn_fisica', 'fattore_Rn', 'K', 'tau', 'Qd_ml'}
            if isfield(k, f{1}), c.(f{1}) = k.(f{1}); end
        end
        c.poli_osservatore = eig(k.obs.A);
        info.(['kf' m{1}]) = c;
    end
    if evalin('base', sprintf('exist(''klqg%s'', ''var'')', m{1}))
        K = evalin('base', ['klqg' m{1}]);
        info.(['klqg' m{1}]) = K;
        info.(['theta_max_deg_' m{1}]) = 6/K(1)*180/pi;     % Bryson: K1 = u_max/theta_max
    end
end
% durata effettivamente registrata
[t_reg, ~] = leggi_segnale(S, nomi{1});
info.durata_registrata = t_reg(end) - t_reg(1);
if isfield(info.traiettoria, 'durata') && info.durata_registrata < info.traiettoria.durata - 0.5
    warning(['Registrati %.1f s su %.1f s di traiettoria: il buffer di External mode era troppo corto ' ...
             '(setup lo imposta: hai rilanciato setup dopo aver cambiato traiettoria?).'], ...
            info.durata_registrata, info.traiettoria.durata);
end

%% Salvataggio
etichetta = regexprep(strtrim(nota), '[^A-Za-z0-9]+', '_');
nome_file = sprintf('%s_%s', datestr(now, 'yyyy-mm-dd_HH-MM'), nome_traj);
if ~isempty(etichetta), nome_file = [nome_file '_' etichetta]; end
file = fullfile(cartella, [nome_file '.mat']);
S.info = info;
save(file, '-struct', 'S');
fprintf('Prova salvata: data/lqg/prove/%s.mat\n  %d segnali, %.1f s registrati, traiettoria ''%s''\n', ...
        nome_file, numel(nomi), info.durata_registrata, nome_traj);
fprintf('  Per i grafici:  analizza_prova(''%s'')   oppure   analizza_prova(''ultima'')\n', nome_file);
end

% -------------------------------------------------------------------------
function P = cartella_progetto()
% Radice della repo: la prima cartella sopra questo file con data/ e scripts/ (lqg_root)
P = lqg_root();
end
