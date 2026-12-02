function PlotVelocityErrorAndPitch(t, u_err, theta_deg, case_title)
% PlotVelocityErrorAndPitch - Plots forward-velocity tracking error and
% body pitch angle over time for one design run. Used by both
% main_quadrotor_sim.m (body tilt) and main_quadrotor_sim_thrustvec.m
% (thrust vectoring) so the two can be run separately and compared.
%
% Inputs:
%   t          - time vector (Nx1)
%   u_err      - Nx1 forward-velocity tracking error, uB - u_cmd (m/s)
%   theta_deg  - Nx1 body pitch angle (deg)
%   case_title - string label for the figure title (optional)

if nargin < 4
    case_title = 'Velocity Error and Pitch Angle';
end

figure('Name', case_title, 'NumberTitle', 'off');

subplot(2,1,1);
plot(t, u_err, 'b', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('u_B - u_{cmd} (m/s)');
title('Forward Velocity Tracking Error'); grid on;

subplot(2,1,2);
plot(t, theta_deg, 'r', 'LineWidth', 1.5);
xlabel('Time (s)'); ylabel('\theta (deg)');
title('Body Pitch Angle'); grid on;

try
    sgtitle(case_title);
catch
    % sgtitle unavailable (e.g. Octave) -- subplot titles are enough
end

end
