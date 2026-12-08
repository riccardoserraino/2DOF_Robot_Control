function [file, riassunto] = lqg_salva(mdl, p)
%LQG_SALVA  Salva la prova appena fatta in data/lqg/prove/LAB/ (robot) o SIM/ (simulazione) e la mostra.
%   [file, riassunto] = lqg_salva('CNC_LQG', coda(k))
%   Robot (External mode): prende i dati gia' nel workspace (run_and_save senza rilanciare).
%   Simulazione (Model_LQG): lancia la simulazione e salva.
%   Il file di run_and_save (data/lab o data/sim) viene spostato in data/lqg/prove/LAB o /SIM con il nome
%   della prova; se esiste gia' diventa <nome>_bis, _bis2, ... (mai sovrascritto).
%   Nel file si aggiunge 'prova' (id, FF, gradino, configurazione del piano, ora).

esterno = strcmpi(get_param(mdl, 'SimulationMode'), 'external');
if esterno
    assert(evalin('base', 'exist(''xc_real'', ''var'')'), ...
           'Nessun dato in workspace: la prova e'' finita e i dati sono arrivati dal target?');
end
tag = run_and_save(mdl, ~esterno);

root = lqg_root();
src = '';
for sub = {'lab', 'sim'}
    f = fullfile(root, 'data', sub{1}, [tag '.mat']);
    if isfile(f), src = f; end
end
assert(~isempty(src), 'File %s non trovato in data/lab o data/sim.', tag);

sotto = {'SIM', 'LAB'};
cart = fullfile(root, 'data', 'lqg', 'prove', sotto{esterno + 1});
if ~isfolder(cart), mkdir(cart); end
nome = p.nome;  base = nome;  n = 1;
while isfile(fullfile(cart, [nome '.mat']))
    if n == 1, nome = [base '_bis']; else, nome = sprintf('%s_bis%d', base, n); end
    n = n + 1;
end
file = fullfile(cart, [nome '.mat']);
movefile(src, file);

P = lqg_piano();
A.prova = struct('nome', nome, 'id', p.id, 'ff', p.ff, 'gradino', p.dist, 'modello', mdl, ...
                 'ora', datestr(now, 'yyyy-mm-dd HH:MM:SS'), 'config', P(strcmp({P.id}, p.id))); %#ok<TNOW1,DATST>
save(file, '-struct', 'A', '-append');

durata = evalin('base', 'traj.durata');
riassunto = lqg_mostra(file, nome, durata);
fprintf('\nSalvata %s\n  %s\n', file, riassunto);

fid = fopen(fullfile(cart, sprintf('sessione_%s.txt', datestr(now, 'yyyy-mm-dd'))), 'a'); %#ok<TNOW1,DATST>
if fid > 0
    fprintf(fid, '%s  %-16s %s\n', datestr(now, 'HH:MM:SS'), nome, riassunto); %#ok<TNOW1,DATST>
    fclose(fid);
end
end