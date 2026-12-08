function lqg_carica(id, ff_on, silenzioso)
%LQG_CARICA  Prepara il workspace per una prova del piano: Kalman + LQR, FF ed etichetta.
%   lqg_carica('A1', 0)   carica data/lqg/config/kf_A1.mat, ff_on = 0, run_label = 'A1_noFF'
%   lqg_carica('A1', 1)   ... ff_on = 1, run_label = 'A1_FF'
%   lqg_carica('A1')      come lqg_carica('A1', 1)
%   lqg_carica(..., true) senza il promemoria finale (usato da lqg_sessione)
%   lqg_carica('lab')     torna a data/lqg/kf_lab.mat (configurazione di setup), senza cambiare ff_on
%
%   Scrive nel base workspace: kf3165, kf3166, klqg3165, klqg3166, ff_on, run_label.
%   Non tocca la traiettoria ne' il disturbo. Dopo: Build (sul robot) oppure run_and_save (simulazione).
%   I file si creano una volta con lqg_genera_config.

if nargin < 2, ff_on = 1; end
if nargin < 3, silenzioso = false; end
cart = fullfile(lqg_root(), 'data', 'lqg');
if strcmpi(id, 'lab')
    file = fullfile(cart, 'kf_lab.mat');
else
    file = fullfile(cart, 'config', ['kf_' id '.mat']);
    assert(isfile(file), '%s non trovato: lancia prima lqg_genera_config.', file);
end
S = load(file, 'kf3165', 'kf3166', 'klqg3165', 'klqg3166');
for f = fieldnames(S).'
    assignin('base', f{1}, S.(f{1}));
end

if strcmpi(id, 'lab')
    fprintf('Caricato kf_lab.mat (ff_on e run_label invariati).\n');
else
    P = lqg_piano();  c = P(strcmp({P.id}, id));
    if ~isempty(c) && strcmp(c.ff, 'FF') && ff_on == 0
        warning('%s: nel piano si fa solo con FF.', id);
    end
    etichetta = {'noFF', 'FF'};
    run_label = sprintf('%s_%s', id, etichetta{(ff_on ~= 0) + 1});
    assignin('base', 'ff_on', double(ff_on ~= 0));
    assignin('base', 'run_label', run_label);
    fprintf('Prova %s: ff_on = %d\n', run_label, ff_on ~= 0);
end
for mot = {'3165', '3166'}
    kf = S.(['kf' mot{1}]);  K = S.(['klqg' mot{1}]);
    p = sort(abs(eig(kf.obs.A)), 'descend');
    fprintf('  %s: K = [%.2f %.3f]  osservatore [%.0f %.0f %.1f] rad/s  (R x%g, Q_d %.3g)\n', ...
            mot{1}, K, p, kf.fattore_Rn, kf.Qn(3,3));
end
if ~silenzioso, fprintf('Ora: Build (sezione 3) -> Connect -> Start -> run_and_save.\n'); end
end