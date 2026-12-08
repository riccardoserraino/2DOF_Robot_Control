function coda = lqg_coda(pref)
%LQG_CODA  Elenco ordinato delle prove sul robot del piano (lqg_piano.m, righe lab).
%   coda = lqg_coda('LAB')   (oppure 'SIM' per la stessa coda in simulazione)
%   Una riga per prova: id (configurazione), ff (0/1), dist (gradino di disturbo 0/1),
%   nome del file (LAB_A1_noFF, LAB_A1_FF, LAB_D1, LAB_E1_dist, ...) e stato.
%   Le prove il cui file esiste gia' in data/lqg/prove/LAB/ (o SIM/) sono segnate 'fatta' (sessione ripresa).
%
%   Ordine: A4 (no FF, FF, FF x2 di ripetibilita') -> A1 A3 A6 A7 -> C1 C6 -> D1 D3 D7
%           -> E1 E3 E5 (ognuna seguita dal gradino) -> B1 B4.
%   Configurazioni 'entrambi' (serie A e C): _noFF e _FF. Le altre: solo con FF, senza suffisso.

if nargin < 1, pref = 'LAB'; end
P = lqg_piano();  P = P([P.lab]);
ordine = {'A4', 'A1', 'A3', 'A6', 'A7', 'C1', 'C6', 'D1', 'D3', 'D7', 'E1', 'E3', 'E5', 'B1', 'B4'};
ordine = [ordine, setdiff({P.id}, ordine, 'stable')];      % eventuali righe lab aggiunte al piano

coda = struct('id', {}, 'ff', {}, 'dist', {}, 'nome', {}, 'stato', {});
for k = 1:numel(ordine)
    c = P(strcmp({P.id}, ordine{k}));
    if isempty(c), continue; end
    b = [pref '_' c.id];
    if strcmp(c.ff, 'entrambi')
        coda(end+1) = voce(c.id, 0, 0, [b '_noFF']); %#ok<AGROW>
        coda(end+1) = voce(c.id, 1, 0, [b '_FF']);   %#ok<AGROW>
        if strcmp(c.id, 'A4')                                % ripetibilita'
            coda(end+1) = voce(c.id, 1, 0, [b '_FF_2']); %#ok<AGROW>
            coda(end+1) = voce(c.id, 1, 0, [b '_FF_3']); %#ok<AGROW>
        end
    else
        coda(end+1) = voce(c.id, 1, 0, b); %#ok<AGROW>
    end
    if c.serie == 'E'
        coda(end+1) = voce(c.id, 1, 1, [b '_dist']); %#ok<AGROW>
    end
end

cart = fullfile(lqg_root(), 'data', 'lqg', 'prove', pref);
for k = 1:numel(coda)
    if isfile(fullfile(cart, [coda(k).nome '.mat'])), coda(k).stato = 'fatta'; end
end
end

function v = voce(id, ff, dist, nome)
v = struct('id', id, 'ff', ff, 'dist', dist, 'nome', nome, 'stato', 'da fare');
end