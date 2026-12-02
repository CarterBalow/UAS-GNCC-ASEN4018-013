function PlotTrackingError(t, pos_err, vel_err, modes, case_title)
% PlotTrackingError - x/y/z tracking errors over time (3x2 grid).
%   Left column : position error   r_E - r_ref           (m)
%   Right column: velocity error   r_E_dot - v_cmd       (m/s)
% For an axis flown in 'velocity' mode there is no position target, so
% its position-error panel is labeled as such instead of plotted.
%
% Inputs:
%   t          - Nx1 time (s)
%   pos_err    - Nx3 [ex ey ez] position error (m), inertial/NED
%   vel_err    - Nx3 [evx evy evz] velocity error vs. commanded (m/s)
%   modes      - 1x3 cell of mode strings {x_mode, y_mode, z_mode}
%   case_title - figure title (optional)

if nargin < 5, case_title = 'Tracking Error'; end
axis_names = {'x', 'y', 'z'};
colors = {[0 0.4470 0.7410], [0.8500 0.3250 0.0980], [0.4660 0.6740 0.1880]};

figure('Name', case_title, 'NumberTitle', 'off');
for k = 1:3
    % --- position error ---
    subplot(3, 2, 2*k - 1);
    if strcmpi(modes{k}, 'position')
        plot(t, pos_err(:,k), 'Color', colors{k}, 'LineWidth', 1.5);
        ylabel(sprintf('%s_E - %s_{ref} (m)', axis_names{k}, axis_names{k}));
    else
        text(0.5, 0.5, sprintf('%s in velocity mode\n(no position target)', axis_names{k}), ...
             'Units', 'normalized', 'HorizontalAlignment', 'center');
        set(gca, 'XTick', [], 'YTick', []);
    end
    title(sprintf('%s Position Error', upper(axis_names{k}))); grid on;
    if k == 3, xlabel('Time (s)'); end

    % --- velocity error ---
    subplot(3, 2, 2*k);
    plot(t, vel_err(:,k), 'Color', colors{k}, 'LineWidth', 1.5);
    ylabel(sprintf('%s-dot_E - v_{%s,cmd} (m/s)', axis_names{k}, axis_names{k}));
    title(sprintf('%s Velocity Error', upper(axis_names{k}))); grid on;
    if k == 3, xlabel('Time (s)'); end
end

try
    sgtitle(case_title);
catch
end

end
