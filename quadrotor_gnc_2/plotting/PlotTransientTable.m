function PlotTransientTable(M_list, case_title)
% PlotTransientTable - Figure showing the transient-metric table(s)
% (time constants, damping ratios, max errors, ...) as monospace text.
% M_list: one TransientMetrics struct, or a cell array of them.

if nargin < 2, case_title = 'Transient Metrics'; end
if ~iscell(M_list), M_list = {M_list}; end

lines = {};
for i = 1:numel(M_list)
    lines = [lines, FormatTransientTable(M_list{i}), {''}];
end
lines = [lines, {'sim = measured from the nonlinear sim;  lin = analytic, linear unsaturated cascade from current gains', ...
                 'lin (linear, unsaturated): zeta = lowest damping of poles visible in the step response, tau = dominant pole; pos rows: full cascade, vel rows: PI vel loop', ...
                 'zeta_sim from overshoot (2nd-order equivalent); >=1 -> no overshoot;  tau_sim = time to 63.2% of the step', ...
                 'max err = largest |error| after that signal''s settling time (pos: r - r_ref, vel: v - v_cmd)'}];

figure('Name', case_title, 'NumberTitle', 'off', 'Position', [100 100 1100 140 + 16*numel(lines)]);
axes('Position', [0 0 1 1]); axis off;
text(0.01, 0.98, lines, 'Units', 'normalized', 'VerticalAlignment', 'top', ...
     'FontName', 'Courier', 'FontSize', 9, 'Interpreter', 'none');
title(case_title);
end
