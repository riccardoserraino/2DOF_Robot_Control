function [wn, zeta, ifac, lambda, label] = pp_pattern(p, obs_factor)
% PP_PATTERN  Three controller poles -> the parameters of pp_tune / pole_place.
%
% HOW TO USE
%   [wn, zeta, ifac, lambda, label] = pp_pattern(p, req.obs_factor)
%   label = 'wn24 z1.1 i0.5 obs3': the design label of pp_tune, to copy into pole_place.m
%
% THEORY
%   pp_tune / pole_place write the 3 poles as
%       the pair     roots of s^2 + 2*zeta*wn*s + wn^2   (complex if zeta < 1, real if zeta > 1)
%       integral     -lambda,   lambda = ifac*zeta*wn
%   Every set of 3 poles (1 complex pair + 1 real, or 3 real) can be written like this:
%     - complex pair + real pole : the pair gives wn = |p|, zeta = -Re(p)/|p|, the real pole lambda
%     - three real poles         : the SLOWEST is the integral pole lambda, the two fastest
%                                  -a, -b are the pair: wn^2 = a*b (product), 2*zeta*wn = a + b (sum)
%                                  -> zeta = (a + b)/(2 sqrt(a b)) >= 1
%   The 5 closed-loop poles are the same, so pole_place.m rebuilds exactly this design.

if nargin < 2, obs_factor = NaN; end
p  = p(:);
isc = abs(imag(p)) > 1e-9;
if any(isc)
    pc = p(isc);   pr = real(p(~isc));
    wn = abs(pc(1));   zeta = -real(pc(1))/wn;   lambda = abs(pr(1));
else
    s = sort(abs(real(p)));          % slow -> fast
    lambda = s(1);   a = s(2);   b = s(3);
    wn = sqrt(a*b);   zeta = (a + b)/(2*wn);
end
ifac = lambda/(zeta*wn);

of = obs_factor(:);
if all(isnan(of)),     obs_txt = '?';
elseif of(1) == of(end), obs_txt = sprintf('%g', of(1));
else,                  obs_txt = sprintf('%g-%g', of(1), of(end));
end
label = sprintf('wn%.4g z%.3g i%.3g obs%s', wn, zeta, ifac, obs_txt);
end
