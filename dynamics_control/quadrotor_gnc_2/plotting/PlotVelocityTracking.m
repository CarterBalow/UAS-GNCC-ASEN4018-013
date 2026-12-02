function PlotVelocityTracking(t, VE, vcmd, case_title)
% PlotVelocityTracking - Inertial velocity vs. the outer loop's commanded
% velocity v_cmd, for x, y, z (3x1). The gap between the two lines is
% what the PI velocity loop is regulating to zero.
%
% Inputs:
%   t          - Nx1 time (s)
%   VE         - Nx3 inertial velocity [xE_dot yE_dot zE_dot] (m/s, NED)
%   vcmd       - Nx3 velocity commands [vx_cmd vy_cmd vz_cmd] (m/s)
%   case_title - figure title (optional)

if nargin < 4, case_title = 'Velocity vs. Commanded Velocity'; end
names = {'x', 'y', 'z'};
labels = {'Forward', 'Lateral', 'Vertical (NED, + down)'};

figure('Name', case_title, 'NumberTitle', 'off');
for k = 1:3
    subplot(3,1,k);
    plot(t, VE(:,k), 'b', 'LineWidth', 1.5); hold on;
    plot(t, vcmd(:,k), 'k--', 'LineWidth', 1.2);
    legend(sprintf('%s-dot_E', names{k}), sprintf('v_{%s,cmd}', names{k}), 'Location', 'best');
    ylabel(sprintf('%s-dot (m/s)', names{k}));
    title(sprintf('%s Velocity', labels{k})); grid on;
    if k == 3, xlabel('Time (s)'); end
end

try
    sgtitle(case_title);
catch
end
end
