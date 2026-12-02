function PlotTransientResponse(t, rE, VE, vcmd, ref, M, case_title)
% PlotTransientResponse - Position (left) and velocity (right) response
% for x, y, z with the transient metrics from TransientMetrics labeled
% on each panel:
%   o  rise-time points (default 10% and 90%)
%   ^  peak, labeled with max overshoot M_p (only if it overshoots)
%   :  settling band (default +/-5%),  |  settling time t_s
% and the numbers (t_r, M_p, t_p, t_s) in each panel's title.
% All values come from M, so they update with any change to the sim.
%
% Inputs:
%   t          - Nx1 time (s)
%   rE         - Nx3 inertial position [xE yE zE] (m, NED)
%   VE         - Nx3 inertial velocity (m/s)
%   vcmd       - Nx3 velocity commands (m/s)
%   ref        - reference struct (targets/modes)
%   M          - output of TransientMetrics
%   case_title - figure title (optional)

if nargin < 7, case_title = 'Transient Response'; end
names = 'xyz';
labels = {'Forward', 'Lateral', 'Vertical (NED, + down)'};
bp = round(100*M.band);

figure('Name', case_title, 'NumberTitle', 'off', 'Position', [50 50 1300 900]);
for k = 1:3
    A = M.axis(k);

    % ---------------- position ----------------
    subplot(3, 2, 2*k - 1);
    mtxt = '';
    if A.pos.valid
        [h, mtxt] = Panel(t, rE(:,k), A.pos, ref.(names(k))*ones(size(t)), 'm', bp);
        legend(h, {sprintf('%s_E', names(k)), sprintf('%s_{ref}', names(k)), ...
               sprintf('\\pm%d%% band', bp)}, 'Location', 'best', 'FontSize', 7);
    else
        text(0.5, 0.5, sprintf('%s in velocity mode\n(no position step)', names(k)), ...
             'Units', 'normalized', 'HorizontalAlignment', 'center');
        set(gca, 'XTick', [], 'YTick', []);
    end
    ylabel(sprintf('%s_E (m)', names(k)));
    title({sprintf('%s Position', labels{k}), mtxt}, 'FontSize', 9); grid on;
    if k == 3, xlabel('Time (s)'); end

    % ---------------- velocity ----------------
    subplot(3, 2, 2*k);
    mtxt = '';
    if A.vel.valid
        [h, mtxt] = Panel(t, VE(:,k), A.vel, vcmd(:,k), 'm/s', bp);
        legend(h, {sprintf('%s-dot_E', names(k)), sprintf('v_{%s,cmd}', names(k)), ...
               sprintf('\\pm%d%% band', bp)}, 'Location', 'best', 'FontSize', 7);
    else
        plot(t, VE(:,k), 'b', 'LineWidth', 1.5); hold on;
        plot(t, vcmd(:,k), 'k--', 'LineWidth', 1.1);
        text(0.5, 0.85, 'no velocity step', 'Units', 'normalized', ...
             'HorizontalAlignment', 'center');
    end
    ylabel(sprintf('%s-dot_E (m/s)', names(k)));
    title({sprintf('%s Velocity', labels{k}), mtxt}, 'FontSize', 9); grid on;
    if k == 3, xlabel('Time (s)'); end
end

try
    sgtitle(case_title);
catch
end
end

function [h, mtxt] = Panel(t, y, s, yref, unit, bp)
% one response panel: markers on the curve, metric summary string for the title
h(1) = plot(t, y, 'b', 'LineWidth', 1.5); hold on;
h(2) = plot(t, yref, 'k--', 'LineWidth', 1.1);

% settling band around the final value
h(3) = plot(t([1 end]), (s.y_final + s.band_abs)*[1 1], 'Color', [0.5 0.5 0.5], 'LineStyle', ':');
plot(t([1 end]), (s.y_final - s.band_abs)*[1 1], 'Color', [0.5 0.5 0.5], 'LineStyle', ':');

step = s.y_ref - s.y0;
txt = {};

% rise-time points
if ~isnan(s.t_lo)
    plot(s.t_lo, s.y0 + s.rise_band(1)*step, 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 6);
end
if ~isnan(s.t_hi)
    plot(s.t_hi, s.y0 + s.rise_band(2)*step, 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 6);
end
rb = round(100*s.rise_band);
if isnan(s.t_r)
    txt{end+1} = sprintf('t_r (%d-%d%%): not reached', rb(1), rb(2));
else
    txt{end+1} = sprintf('t_r (%d-%d%%) = %.2f s', rb(1), rb(2), s.t_r);
end

% peak / max overshoot
if s.overdamped
    txt{end+1} = 'M_p = 0% (no overshoot)';
else
    plot(s.t_p, s.y_p, 'r^', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
    text(s.t_p, s.y_p, sprintf('  M_p = %.1f%%', 100*s.Mp), 'Color', 'r', ...
         'FontSize', 8, 'VerticalAlignment', 'bottom');
    txt{end+1} = sprintf('M_p = %.2f%% (%.3g %s) @ t_p = %.2f s', 100*s.Mp, ...
                         s.Mp*abs(step), unit, s.t_p);
end

% settling time
yl = ylim;
if s.settled
    plot(s.t_s*[1 1], yl, 'm-', 'LineWidth', 1);
    text(s.t_s, yl(1) + 0.08*diff(yl), sprintf(' t_s = %.2f s', s.t_s), 'Color', 'm', 'FontSize', 8);
    txt{end+1} = sprintf('t_s (%d%%) = %.2f s', bp, s.t_s);
else
    txt{end+1} = sprintf('t_s (%d%%): not settled in sim', bp);
end
ylim(yl);

mtxt = strjoin(txt, '  |  ');
end
