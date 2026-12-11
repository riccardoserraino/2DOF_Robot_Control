%% LQG TESTS ON THE ROBOT - piano prove A-E, una sezione alla volta (Ctrl+Enter)
% Stesso schema di control/pid/pid_robot_tests.m, ma le prove si susseguono da sole:
%   sezione 1  PROSSIMA PROVA: chiede conferma, carica Kalman + LQR + FF, Build, Connect
%   sezione 2  START (robot in HOME)
%   sezione 3  FINE PROVA: salva in data/lqg/prove/LAB/LAB_<ID>[_noFF|_FF|_dist].mat, figura,
%              passa alla prova successiva
%   poi di nuovo sezione 1 -> 2 -> 3 ... fino alla fine della coda.
% La coda (27 prove) viene da lqg_piano.m (righe lab) e lqg_coda.m:
%   A4 (no FF, FF, FF_2, FF_3) -> A1 A3 A6 A7 -> C1 C6 (no FF + FF) -> D1 D3 D7
%   -> E1 E3 E5 (+ gradino _dist) -> B1 B4 (solo FF)
% Nomi: prove doppie LAB_A1_noFF / LAB_A1_FF, prove solo con FF LAB_D1, gradini LAB_E1_dist.
% Un file esistente non si sovrascrive mai (ripetizione -> _bis).
% Il feedforward compensa gia' l'attrito tramite d stimato: fc_on resta 0.
%
% Robot o simulazione: si sceglie con  modo  nella sezione 0.
%   modo = 'lab'  -> CNC_LQG sul robot, file data/lqg/prove/LAB/LAB_<...>, sezioni 1 -> 2 -> 3
%   modo = 'sim'  -> Model_LQG (a casa), file data/lqg/prove/SIM/SIM_<...>, sezioni 1 -> 3 (la 3 simula e salva),
%                    oppure la sezione 9 per fare tutte le prove rimaste di fila.

%% 0. Inizio sessione (una volta)
modo = 'lab';                             % 'lab' = robot (CNC_LQG), 'sim' = simulazione (Model_LQG)
switch modo
    case 'lab', mdl = 'CNC_LQG';   pref = 'LAB';  risposta = 'c';
    case 'sim', mdl = 'Model_LQG'; pref = 'SIM';  risposta = 's';
    otherwise,  error('modo deve essere ''lab'' o ''sim''.');
end
fprintf('Modo %s: alla domanda di setup rispondi  %s\n', upper(modo), risposta);
addpath(fullfile(fileparts(matlab.desktop.editor.getActiveFilename), '..', '..'));   % scripts/ (setup.m)
setup
assert(bdIsLoaded(mdl), 'modo = ''%s'' ma %s non e'' caricato: a setup rispondi %s.', modo, mdl, risposta);
esterno = strcmp(modo, 'lab');
fc_on = 0; d_amp_3165 = 0; d_amp_3166 = 0;
traj_finale = traj;                       % traiettoria del setup (prova_finale), per tutte le prove
if ~isfolder(fullfile(lqg_root(), 'data', 'lqg', 'config')), lqg_genera_config('lab'); end
coda  = lqg_coda(pref);                   % prove gia' salvate -> 'fatta' (sessione ripresa)
k     = find(strcmp({coda.stato}, 'da fare'), 1);
firma = '';                               % configurazione dell'ultimo build
fprintf('\n%s: %d prove, %d gia'' fatte. Prima: %s -> sezione 1\n', mdl, numel(coda), ...
        sum(strcmp({coda.stato}, 'fatta')), coda(k).nome);

%% 1. PROSSIMA PROVA: conferma, carica la configurazione, Build, Connect
if isempty(k)
    fprintf('Tutte le prove della coda sono fatte (sezione 7 per il confronto).\n');
else
    p = coda(k);
    ff_txt = {'SPENTO', 'acceso'};
    fprintf('\n--- Prova %d di %d: %s ---   (configurazione %s, FF %s%s)\n', k, numel(coda), p.nome, ...
            p.id, ff_txt{p.ff + 1}, repmat(', gradino 0.5 V', 1, p.dist));
    risp = lower(strtrim(input('[Invio] carica e connetti   [s] salta   [altro] annulla : ', 's')));
    if isempty(risp)
        lqg_carica(p.id, p.ff, true);     % kf3165, kf3166, klqg3165, klqg3166, ff_on
        run_label = p.nome;
        if p.dist                         % gradino: robot fermo 10 s, 0.5 V a t = d_time (5 s)
            traj = genera_traiettoria('fermo', 'durata', 10);  d_amp_3165 = 0.5;  d_amp_3166 = 0.5;
        else
            traj = traj_finale;  d_amp_3165 = 0;  d_amp_3166 = 0;
        end
        traj_ref = traj.dati;
        set_param(mdl, 'StopTime', num2str(traj.durata));
        tw = cellstr(get_param(find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
                                           'BlockType', 'ToWorkspace'), 'VariableName'));
        clear(tw{:}, 'out')               % niente dati vecchi da salvare per sbaglio
        if esterno
            nuova = sprintf('%s|%d|%d', p.id, p.ff, p.dist);
            if strcmp(nuova, firma)
                fprintf('Stessa configurazione della prova precedente: niente build.\n');
            else
                qc_build_model(mdl);  firma = nuova;
            end
            qc_connect_model(mdl)
            fprintf('\nConnesso. Robot in HOME -> sezione 2 (START).\n');
        else
            fprintf('\nSimulazione pronta -> sezione 3 (simula e salva).\n');
        end
    elseif strcmp(risp, 's')
        coda(k).stato = 'saltata';
        k = find(strcmp({coda.stato}, 'da fare'), 1);
        if ~isempty(k), fprintf('Saltata. Prossima: %s -> sezione 1\n', coda(k).nome); end
    else
        fprintf('Annullato: nessun cambiamento.\n');
    end
end

%% 2. START (robot in HOME, mano sullo Stop)
if esterno
    qc_start_model(mdl)
else
    fprintf('Simulazione: niente start, la sezione 3 simula e salva.\n');
end

%% 3. FINE PROVA (a modello fermo): salva, mostra, passa alla successiva
[file_ultima, riassunto] = lqg_salva(mdl, coda(k));  % in simulazione: simula e salva
coda(k).stato = 'fatta';  k_ultima = k;
k = find(strcmp({coda.stato}, 'da fare'), 1);
if isempty(k)
    fprintf('\nUltima prova fatta. Sezione 7 per il confronto.\n');
else
    fprintf('\nProssima: %s -> sezione 1\n', coda(k).nome);
end

%% 4. Ripeti la prova appena fatta (il nuovo file sara' <nome>_bis)
k = k_ultima;  coda(k).stato = 'da fare';
fprintf('Ripeto %s -> sezione 1\n', coda(k).nome);

%% 5. Vai a una prova precisa (scrivi il nome senza LAB_ / SIM_: 'A4_noFF', 'C6_FF', 'D1', 'E1_dist' ...)
nome = 'A4_noFF';
k = find(strcmp({coda.nome}, [pref '_' nome]), 1);
assert(~isempty(k), 'Prova %s_%s non trovata nella coda (sezione 6 per la lista).', pref, nome);
coda(k).stato = 'da fare';
fprintf('Prossima: %s -> sezione 1 (se il file esiste gia'', la nuova prova sara'' %s_bis)\n', coda(k).nome, coda(k).nome);

%% 6. Lista delle prove
for i = 1:numel(coda)
    fprintf('%2d  %-16s %s%s\n', i, coda(i).nome, coda(i).stato, repmat('   <-- prossima', 1, isequal(i, k)));
end

%% 7. Confronto delle prove salvate (filtro sul nome: 'A', 'A4', 'D', '' = tutte)
filtro = 'A';
cart = fullfile(lqg_root(), 'data', 'lqg', 'prove', pref);   % LAB/ o SIM/
d = dir(fullfile(cart, [pref '_' filtro '*.mat']));
nomi = {d.name};  nomi = nomi(cellfun(@isempty, strfind(nomi, '_dist')));   % i gradini non hanno giri
fprintf('Confronto: %s\n', strjoin(nomi, ', '));
compare_controllers(fullfile(cart, nomi), 'save', false);

%% 8. Stop di emergenza (oppure il tasto Stop del modello)
if esterno, qc_stop_model(mdl), else, set_param(mdl, 'SimulationCommand', 'stop'); end

%% 9. SOLO SIMULAZIONE: tutte le prove rimaste di fila, senza conferme
assert(~esterno, 'La sezione 9 e'' solo per modo = ''sim''.');
while ~isempty(k)
    p = coda(k);
    fprintf('\n=== %s (%d di %d) ===\n', p.nome, k, numel(coda));
    lqg_carica(p.id, p.ff, true);  run_label = p.nome;
    if p.dist
        traj = genera_traiettoria('fermo', 'durata', 10);  d_amp_3165 = 0.5;  d_amp_3166 = 0.5;
    else
        traj = traj_finale;  d_amp_3165 = 0;  d_amp_3166 = 0;
    end
    traj_ref = traj.dati;
    set_param(mdl, 'StopTime', num2str(traj.durata));
    lqg_salva(mdl, p);
    coda(k).stato = 'fatta';  k_ultima = k;
    k = find(strcmp({coda.stato}, 'da fare'), 1);
end
traj = traj_finale;  traj_ref = traj.dati;  d_amp_3165 = 0;  d_amp_3166 = 0;
set_param(mdl, 'StopTime', num2str(traj.durata));
fprintf('\nSimulazioni finite: file in data/lqg/prove/SIM/. Sezione 7 per il confronto.\n');