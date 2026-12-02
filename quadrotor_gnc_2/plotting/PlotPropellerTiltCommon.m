function PlotPropellerTiltCommon(t, gam, eta, gam_ref, eta_ref, phi, theta, T, params, case_title)
% PlotPropellerTiltCommon - THRUST VEC (COMMON TILT) actuator + attitude summary (2x2):
%   (1) gamma (tilt about body-y, forward) vs. its command, +/- limit
%   (2) eta   (tilt about body-x, lateral) vs. its command, +/- limit
%   (3) body roll/pitch -- should stay ~0 (the point of this design)
%   (4) total thrust T vs. hover weight m*g
%
% Inputs:
%   t                 - Nx1 time (s)
%   gam, eta          - Nx1 actual common prop tilt (rad)
%   gam_ref, eta_ref  - Nx1 commanded prop tilt (rad, already saturated)
%   phi, theta        - Nx1 body roll/pitch (rad)
%   T                 - Nx1 total thrust (N)
%   params            - uses m, g, and tilt_max if present (default 30 deg)
%   case_title        - figure title (optional)

if nargin < 10, case_title = 'Propeller Tilt - Thrust Vec (Common)'; end
if isfield(params, 'tilt_max'), lim = rad2deg(params.tilt_max); else, lim = 30; end

figure('Name', case_title, 'NumberTitle', 'off');

subplot(2,2,1);
plot(t, rad2deg(gam), 'b', 'LineWidth', 1.5); hold on;
plot(t, rad2deg(gam_ref), 'k--', 'LineWidth', 1.2);
plot(t,  lim*ones(size(t)), 'r:', t, -lim*ones(size(t)), 'r:');
legend('\gamma', '\gamma_{ref}', 'limit', 'Location', 'best');
xlabel('Time (s)'); ylabel('\gamma (deg)');
title('Prop Tilt about Body-y (forward)'); grid on;

subplot(2,2,2);
plot(t, rad2deg(eta), 'b', 'LineWidth', 1.5); hold on;
plot(t, rad2deg(eta_ref), 'k--', 'LineWidth', 1.2);
plot(t,  lim*ones(size(t)), 'r:', t, -lim*ones(size(t)), 'r:');
legend('\eta', '\eta_{ref}', 'limit', 'Location', 'best');
xlabel('Time (s)'); ylabel('\eta (deg)');
title('Prop Tilt about Body-x (lateral)'); grid on;

subplot(2,2,3);
plot(t, rad2deg(phi), 'LineWidth', 1.5); hold on;
plot(t, rad2deg(theta), 'LineWidth', 1.5);
legend('\phi', '\theta', 'Location', 'best');
xlabel('Time (s)'); ylabel('angle (deg)');
title('Body Attitude (held level)'); grid on;

subplot(2,2,4);
plot(t, T, 'b', 'LineWidth', 1.5); hold on;
plot(t, params.m*params.g*ones(size(t)), 'k--', 'LineWidth', 1.2);
legend('T', 'mg', 'Location', 'best');
xlabel('Time (s)'); ylabel('T (N)');
title('Total Thrust'); grid on;

try
    sgtitle(case_title);
catch
end
end
