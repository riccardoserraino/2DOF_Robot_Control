function [t, v] = leggi_segnale(S, nome, Ts_def)
%LEGGI_SEGNALE  Un segnale di un To Workspace come [tempo, valori], qualunque sia il formato.
%   [t, v] = leggi_segnale(S, nome)        S = struttura con i segnali (da load o da salva_prova)
%   [t, v] = leggi_segnale(S, nome, Ts)    Ts = passo da usare se il tempo non e' salvato (0.002)
%   Formati: Array, Structure, Structure With Time, Timeseries; vettori riga o colonna,
%   array 3-D (1 x k x N). v ha una riga per campione. Se il segnale non c'e': t = v = [].
%   dati_XXXX (Mux [tempo, u, theta]): il tempo e' la prima colonna.

if nargin < 3, Ts_def = 0.002; end
t = [];  v = [];
if ~isfield(S, nome) || isempty(S.(nome)), return; end
r = S.(nome);
if isa(r, 'timeseries')
    t = r.Time(:);  v = r.Data;
elseif isstruct(r) && isfield(r, 'signals')
    v = r.signals.values;
    if isfield(r, 'time') && ~isempty(r.time), t = r.time(:); end
else
    v = r;
end
v = double(squeeze(v));
if isvector(v)
    v = v(:);
elseif ~isempty(t) && size(v,2) == numel(t) && size(v,1) ~= numel(t)
    v = v.';
elseif isempty(t) && size(v,1) < size(v,2)
    v = v.';                                   % k x N -> N x k
end
if isempty(t)
    if strncmp(nome, 'dati_', 5)
        t = v(:,1);
    else
        t = (0:size(v,1)-1).'*Ts_def;
    end
end
end
