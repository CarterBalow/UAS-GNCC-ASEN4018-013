function s = StepMetrics(t, y, y0, y_peak_ref, y_final, band, rise_band)
% StepMetrics - Transient-response metrics for ONE signal, all computed
% from the simulated data (nothing hardcoded).
%
%   Normalized response:  n(t) = (y(t) - y0) / (y_peak_ref - y0)
%
%   Rise time   t_r  : time from n = rise_band(1) to n = rise_band(2)
%                      (default 10% -> 90%)
%   Time const. tau  : time for n to first reach 1 - e^-1 = 63.2%
%   Peak        t_p  : time of max n;  overshoot M_p = max(n) - 1  (>= 0)
%   Settling    t_s  : last time |y - y_final| > band*|y_peak_ref - y0|
%                      (NaN if the signal never settles inside tspan)
%   Damping     zeta : from overshoot, zeta = -ln(M_p)/sqrt(pi^2 + ln^2 M_p)
%                      (NaN with s.overdamped = true when M_p ~ 0 -> zeta >= 1;
%                       NaN when M_p >= 100%, where the formula breaks down)
%
% For a position step, y_peak_ref = y_final = target. For a velocity
% pulse (position mode), y_peak_ref = the commanded cruise velocity and
% y_final = the final commanded velocity (0), so overshoot is measured
% against the speed cap and settling against coming back to rest.
%
% Inputs:
%   t, y        - Nx1 time (s) and signal
%   y0          - starting value
%   y_peak_ref  - level the response is commanded to reach
%   y_final     - level it must settle to (defaults to y_peak_ref)
%   band        - settling band fraction (default 0.05)
%   rise_band   - [lo hi] rise-time fractions (default [0.1 0.9])

if nargin < 5 || isempty(y_final),   y_final = y_peak_ref; end
if nargin < 6 || isempty(band),      band = 0.05; end
if nargin < 7 || isempty(rise_band), rise_band = [0.1 0.9]; end
t = t(:); y = y(:);

s = struct('valid', false, 'y0', y0, 'y_ref', y_peak_ref, 'y_final', y_final, ...
           'band', band, 'rise_band', rise_band, ...
           't_lo', NaN, 't_hi', NaN, 't_r', NaN, 'tau', NaN, ...
           't_p', NaN, 'y_p', NaN, 'Mp', NaN, 't_s', NaN, 'settled', false, ...
           'zeta', NaN, 'overdamped', false, 'band_abs', NaN);

step = y_peak_ref - y0;
if ~isfinite(step) || abs(step) < 1e-9
    return;    % no step on this signal -> metrics undefined
end
s.valid = true;
n = (y - y0) / step;

s.t_lo = FirstCrossing(t, n, rise_band(1));
s.t_hi = FirstCrossing(t, n, rise_band(2));
s.t_r  = s.t_hi - s.t_lo;
s.tau  = FirstCrossing(t, n, 1 - exp(-1)) - t(1);

[n_max, ipk] = max(n);
s.t_p = t(ipk);
s.y_p = y(ipk);
s.Mp  = max(0, n_max - 1);

s.band_abs = band * abs(step);
outside = abs(y - y_final) > s.band_abs;
idx = find(outside, 1, 'last');
if isempty(idx)
    s.t_s = t(1);  s.settled = true;
elseif idx < numel(t)
    % interpolate the exit from the band between samples idx and idx+1
    d1 = abs(y(idx) - y_final) - s.band_abs;
    d2 = abs(y(idx+1) - y_final) - s.band_abs;
    s.t_s = t(idx) + (t(idx+1) - t(idx)) * d1 / (d1 - d2);
    s.settled = true;
end

if s.Mp >= 1
    % >100% overshoot: the 2nd-order formula no longer applies (it would
    % give zeta < 0); leave zeta NaN -- the overshoot itself says enough
elseif s.Mp > 1e-4
    lnM = log(s.Mp);
    s.zeta = -lnM / sqrt(pi^2 + lnM^2);
else
    s.overdamped = true;   % no measurable overshoot -> zeta >= 1
end
end

function tc = FirstCrossing(t, n, level)
% first time n(t) reaches level (linear interpolation), NaN if never
i = find(n >= level, 1, 'first');
if isempty(i)
    tc = NaN;
elseif i == 1
    tc = t(1);
else
    tc = t(i-1) + (t(i) - t(i-1)) * (level - n(i-1)) / (n(i) - n(i-1));
end
end
