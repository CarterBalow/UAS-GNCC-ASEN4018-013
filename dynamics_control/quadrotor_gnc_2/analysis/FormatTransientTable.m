function lines = FormatTransientTable(M)
% FormatTransientTable - Text table of the TransientMetrics struct M
% (one row per axis per signal). Used for the console printout and the
% table figure so they always match.
%   sim  = measured from the simulated response
%   lin  = analytic, linear unsaturated cascade from the current gains,
%          (see CascadeAnalyticPoles): zeta_lin = lowest damping of the
%          poles that show up in the step response, tau_lin = time
%          constant of the dominant pole; position rows: full cascade,
%          velocity rows: PI velocity loop
%   tau_sim = time to reach 63.2% of the step
%   zeta_sim '>=1' means no measurable overshoot (overdamped)
%   max err = largest |error| after that signal's settling time

bp = round(100*M.band);
rb = round(100*M.rise_band);
lines = {};
lines{end+1} = sprintf('%s   (settling band %d%%, rise %d-%d%%)', M.design, bp, rb(1), rb(2));
hdr = sprintf('%-4s %-4s %8s %8s %8s %8s %8s %8s %8s %8s %11s', 'axis', 'sig', ...
              't_r(s)', 't_p(s)', 'Mp(%)', sprintf('t_s%d(s)', bp), ...
              'zeta_sim', 'zeta_lin', 'tau_sim', 'tau_lin', 'max err');
lines{end+1} = hdr;
lines{end+1} = repmat('-', 1, length(hdr));
for k = 1:numel(M.axis)
    A = M.axis(k);
    lines{end+1} = Row(A.name, 'pos', A.pos, A.an.pos, A.pos_err_max, 'm');
    lines{end+1} = Row(A.name, 'vel', A.vel, A.an.vel, A.vel_err_max, 'm/s');
end
end

function L = Row(ax, sig, s, an, emax, unit)
if ~s.valid
    L = sprintf('%-4s %-4s   (no step on this signal -- e.g. axis in velocity mode)', ax, sig);
    return;
end
if s.overdamped, zs = '>=1';
elseif isnan(s.zeta), zs = 'OS>100%';
else, zs = sprintf('%.3f', s.zeta); end
if s.settled, ts = sprintf('%.3f', s.t_s); else, ts = 'unsettled'; end
L = sprintf('%-4s %-4s %8s %8.3f %8.2f %8s %8s %8.3f %8s %8.3f %11s', ax, sig, ...
            Num(s.t_r), s.t_p, 100*s.Mp, ts, zs, an.zeta_min, Num(s.tau), an.tau, ...
            [Num(emax, '%.4f') ' ' unit]);
end

function str = Num(v, fmt)
if nargin < 2, fmt = '%.3f'; end
if isnan(v), str = 'n/a'; else, str = sprintf(fmt, v); end
end
