function PlotPathError(PE, r_start, r_target, case_title)
% PlotPathError - Path-following error in wind (output of PathError.m).
%   (1) Ground track: wind run vs. still-air path vs. straight line
%   (2) Path error components e = r - r_ref  (x, y, z)
%   (3) Horizontal / vertical / cross-track error magnitudes
%   (4) Wind seen by the vehicle (mean + gusts), NED
%
% Inputs:
%   PE         - struct from PathError
%   r_start    - 1x3 start position (m)
%   r_target   - 1x3 target position (m)
%   case_title - figure title (optional)

if nargin < 4, case_title = 'Path Error in Wind'; end
c = {[0 0.4470 0.7410], [0.8500 0.3250 0.0980], [0.4660 0.6740 0.1880]};
t = PE.t;

figure('Name', case_title, 'NumberTitle', 'off', 'Position', [100 100 1050 780]);

% (1) Ground track (North up, East right)
subplot(2, 2, 1);
plot(PE.r_ref(:,2), PE.r_ref(:,1), '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5); hold on;
plot(PE.r(:,2), PE.r(:,1), 'Color', c{1}, 'LineWidth', 1.5);
plot([r_start(2) r_target(2)], [r_start(1) r_target(1)], ':k', 'LineWidth', 1);
plot(r_start(2), r_start(1), 'ko', 'MarkerFaceColor', 'k');
plot(r_target(2), r_target(1), 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'y');
hold off; axis equal; grid on;
xlabel('y_E  East (m)'); ylabel('x_E  North (m)');
legend('still air', 'wind', 'straight line', 'Location', 'best');
title('Ground Track');

% (2) Error components
subplot(2, 2, 2);
plot(t, PE.e(:,1), 'Color', c{1}, 'LineWidth', 1.5); hold on;
plot(t, PE.e(:,2), 'Color', c{2}, 'LineWidth', 1.5);
plot(t, PE.e(:,3), 'Color', c{3}, 'LineWidth', 1.5); hold off; grid on;
xlabel('Time (s)'); ylabel('r - r_{ref} (m)');
legend('e_x', 'e_y', 'e_z', 'Location', 'best');
title('Path Error vs. Still-Air Path');

% (3) Magnitudes
subplot(2, 2, 3);
plot(t, PE.e_h, 'Color', c{1}, 'LineWidth', 1.5); hold on;
plot(t, abs(PE.e(:,3)), 'Color', c{3}, 'LineWidth', 1.5);
leg = {'|e_{xy}|', '|e_z|'};
if ~all(isnan(PE.xtrack))
    plot(t, PE.xtrack, 'Color', c{2}, 'LineWidth', 1.5);
    plot(t, PE.xtrack_ideal, '--', 'Color', c{2}, 'LineWidth', 1);
    leg = [leg, {'cross-track (wind)', 'cross-track (still air)'}];
end
hold off; grid on;
xlabel('Time (s)'); ylabel('Error (m)');
legend(leg{:}, 'Location', 'best');
title(sprintf('Error Magnitudes (max xy %.2f m, z %.2f m)', PE.herr_max, PE.zerr_max));

% (4) Wind
subplot(2, 2, 4);
plot(t, PE.wind(:,1), 'Color', c{1}, 'LineWidth', 1.2); hold on;
plot(t, PE.wind(:,2), 'Color', c{2}, 'LineWidth', 1.2);
plot(t, PE.wind(:,3), 'Color', c{3}, 'LineWidth', 1.2); hold off; grid on;
xlabel('Time (s)'); ylabel('Wind (m/s)');
legend('W_N', 'W_E', 'W_D', 'Location', 'best');
title('Wind (mean + gusts)');

try
    sgtitle(case_title);
catch
end
end
