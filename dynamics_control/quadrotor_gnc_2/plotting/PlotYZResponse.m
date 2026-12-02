function PlotYZResponse(t, yE, zE, yE_dot, zE_dot, vy_cmd, vz_cmd, ref, case_title)
% PlotYZResponse - Lateral (y) and vertical (z) response vs. their targets.
%   Row 1: y position vs ref.y (position mode) | y velocity vs v_cmd
%   Row 2: z position vs ref.z (position mode) | z velocity vs v_cmd
% z is NED (positive DOWN); the z-axes are flipped so a climb plots
% upward.
%
% Inputs:
%   t              - Nx1 time (s)
%   yE, zE         - Nx1 inertial position (m)
%   yE_dot, zE_dot - Nx1 inertial velocity (m/s)
%   vy_cmd, vz_cmd - Nx1 velocity commands from the outer loop (m/s)
%   ref            - reference struct (uses y/z, vy/vz, y_mode/z_mode)
%   case_title     - figure title (optional)

if nargin < 9, case_title = 'Y and Z Response'; end
if ~isfield(ref, 'y_mode'), ref.y_mode = 'position'; end
if ~isfield(ref, 'z_mode'), ref.z_mode = 'position'; end

figure('Name', case_title, 'NumberTitle', 'off');

% ---------------- y ----------------
subplot(2,2,1);
plot(t, yE, 'b', 'LineWidth', 1.5); hold on;
if strcmpi(ref.y_mode, 'position')
    plot(t, ref.y*ones(size(t)), 'k--', 'LineWidth', 1.2);
    legend('y_E', 'y_{ref}', 'Location', 'best');
else
    legend('y_E', 'Location', 'best');
end
xlabel('Time (s)'); ylabel('y_E (m)');
title(sprintf('Lateral Position (%s mode)', ref.y_mode)); grid on;

subplot(2,2,2);
plot(t, yE_dot, 'b', 'LineWidth', 1.5); hold on;
plot(t, vy_cmd, 'k--', 'LineWidth', 1.2);
legend('y-dot_E', 'v_{y,cmd}', 'Location', 'best');
xlabel('Time (s)'); ylabel('y-dot_E (m/s)');
title('Lateral Velocity'); grid on;

% ---------------- z ----------------
subplot(2,2,3);
plot(t, zE, 'r', 'LineWidth', 1.5); hold on;
if strcmpi(ref.z_mode, 'position')
    plot(t, ref.z*ones(size(t)), 'k--', 'LineWidth', 1.2);
    legend('z_E', 'z_{ref}', 'Location', 'best');
else
    legend('z_E', 'Location', 'best');
end
set(gca, 'YDir', 'reverse');
xlabel('Time (s)'); ylabel('z_E (m, NED: up on plot = climb)');
title(sprintf('Vertical Position (%s mode)', ref.z_mode)); grid on;

subplot(2,2,4);
plot(t, zE_dot, 'r', 'LineWidth', 1.5); hold on;
plot(t, vz_cmd, 'k--', 'LineWidth', 1.2);
set(gca, 'YDir', 'reverse');
legend('z-dot_E', 'v_{z,cmd}', 'Location', 'best');
xlabel('Time (s)'); ylabel('z-dot_E (m/s, NED)');
title('Vertical Velocity'); grid on;

try
    sgtitle(case_title);
catch
end

end
