function P = lqg_piano()
%LQG_PIANO  Configurazioni del piano prove LQG (Piano_prove_LQG.pdf), in un solo posto.
%   P = lqg_piano()   struct array, una riga per configurazione:
%     P(i).id          'A1', 'C6', 'E3', ...
%     P(i).serie       'A', 'B', 'C', 'D', 'E'
%     P(i).theta_max   [gradi]  peso di Bryson su theta (LQR)
%     P(i).omega_max   [rad/s]  peso di Bryson su omega (LQR)
%     P(i).fattore_Rn  [3165 3166]  detuning della R del Kalman
%     P(i).polo_d      [3165 3166]  [rad/s] polo della stima del disturbo (solo serie E);
%                      [] = Q_d di kf_lab.mat (log-verosimiglianza / banda)
%     P(i).ff          'entrambi' (no FF + FF) oppure 'FF' (solo con FF)
%     P(i).lab         true = da fare sul robot, false = solo in simulazione
%     P(i).K3165       [Ktheta Komega] atteso dal piano (controllo in lqg_genera_config)
%
%   u_max = 6 V sempre. Per cambiare il piano basta modificare la tabella qui sotto:
%   lqg_genera_config e lqg_carica leggono da qui.

%    id    serie theta omega fattore_Rn   polo_d     ff          lab    K3165 atteso
C = {
    'A1',  'A',  40,   5,   [300 300],   [],        'entrambi', true,  [8.59 0.84]
    'A2',  'A',  25,   5,   [130 110],   [],        'entrambi', false, [13.75 0.93]
    'A3',  'A',  15,   5,   [47 28],     [],        'entrambi', true,  [22.92 1.07]
    'A4',  'A',  10,   5,   [20 10],     [],        'entrambi', true,  [34.38 1.23]
    'A5',  'A',  7,    5,   [9.4 4.3],   [],        'entrambi', false, [49.11 1.42]
    'A6',  'A',  5,    5,   [4.6 2],     [],        'entrambi', true,  [68.75 1.65]
    'A7',  'A',  3.5,  5,   [2.2 1],     [],        'entrambi', true,  [98.22 1.96]
    'C1',  'C',  40,   5,   [20 10],     [],        'entrambi', true,  [8.59 0.84]
    'C6',  'C',  3.5,  5,   [20 10],     [],        'entrambi', true,  [98.22 1.96]
    'B1',  'B',  10,   1.5, [20 10],     [],        'FF',       true,  [34.38 3.58]
    'B2',  'B',  10,   2.5, [20 10],     [],        'FF',       false, [34.38 2.14]
    'B3',  'B',  10,   3.5, [20 10],     [],        'FF',       false, [34.38 1.59]
    'B4',  'B',  10,   7,   [20 10],     [],        'FF',       true,  [34.38 1.04]
    'B5',  'B',  10,   10,  [20 10],     [],        'FF',       false, [34.38 0.93]
    'B6',  'B',  10,   15,  [20 10],     [],        'FF',       false, [34.38 0.86]
    'D1',  'D',  10,   5,   [1 1],       [],        'FF',       true,  [34.38 1.23]
    'D2',  'D',  10,   5,   [3 3],       [],        'FF',       false, [34.38 1.23]
    'D3',  'D',  10,   5,   [5 5],       [],        'FF',       true,  [34.38 1.23]
    'D4',  'D',  10,   5,   [10 10],     [],        'FF',       false, [34.38 1.23]
    'D5',  'D',  10,   5,   [20 20],     [],        'FF',       false, [34.38 1.23]
    'D6',  'D',  10,   5,   [50 50],     [],        'FF',       false, [34.38 1.23]
    'D7',  'D',  10,   5,   [100 100],   [],        'FF',       true,  [34.38 1.23]
    'E1',  'E',  10,   5,   [20 10],     [3 3],     'FF',       true,  [34.38 1.23]
    'E2',  'E',  10,   5,   [20 10],     [5 5],     'FF',       false, [34.38 1.23]
    'E3',  'E',  10,   5,   [20 10],     [10 10],   'FF',       true,  [34.38 1.23]
    'E4',  'E',  10,   5,   [20 10],     [20 20],   'FF',       false, [34.38 1.23]
    'E5',  'E',  10,   5,   [20 10],     [40 40],   'FF',       true,  [34.38 1.23]
};
campi = {'id', 'serie', 'theta_max', 'omega_max', 'fattore_Rn', 'polo_d', 'ff', 'lab', 'K3165'};
P = cell2struct(C, campi, 2);
end
