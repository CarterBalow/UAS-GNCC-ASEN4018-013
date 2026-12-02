function PlotPropellerTiltSeparate(t, gam, eta, phi, theta, T, params, case_title)
% PlotPropellerTiltSeparate - THRUST VEC (SEPARATE TILT) actuator +
% attitude summary (2x2):
%   (1) gamma_1..4 (each rotor's tilt about body-y, forward), +/- limit
%   (2) eta_1..4   (each rotor's tilt about body-x, lateral),  +/- limit
%   (3) body roll/pitch -- should stay ~0 (body held level)
%   (4) total thrust magnitude |sum f_i n_i| vs. hover weight m*g
% When the four lines in (1)/(2) sit on top of each other the rotors are
% behaving like common tilt; they split apart when the allocator uses
% tilt to help produce a moment (mostly yaw).
%
% Inputs:
%   t          - Nx1 time (s)
%   gam, eta   - Nx4 actual tilt of rotors 1..4 (rad)
%   phi, theta - Nx1 body roll/pitch (rad)
%   T          - Nx1 total thrust magnitude (N)
%   params     - uses m, g, and tilt_max if present (default 30 deg)
%   case_title - figure title (optional)

if nargin < 8, case_title = 'Propeller Tilt - Thrust Vec (Separate)'; end
if isfield(params, 'tilt_max'), lim = rad2deg(params.tilt_max); else, lim = 30; end
styles = {'-', '--', '-.', ':'};

figure('Name', case_title, 'NumberTitle', 'off');

subplot(2,2,1); hold on;
for i = 1:4
    plot(t, rad2deg(gam(:,i)), styles{i}, 'LineWidth', 1.5);
end
plot(t,  lim*ones(size(t)), 'r:', t, -lim*ones(size(t)), 'r:');
legend('\gamma_1', '\gamma_2', '\gamma_3', '\gamma_4', 'limit', 'Location', 'best');
xlabel('Time (s)'); ylabel('\gamma_i (deg)');
title('Per-Rotor Tilt about Body-y (forward)'); grid on;

subplot(2,2,2); hold on;
for i = 1:4
    plot(t, rad2deg(eta(:,i)), styles{i}, 'LineWidth', 1.5);
end
plot(t,  lim*ones(size(t)), 'r:', t, -lim*ones(size(t)), 'r:');
legend('\eta_1', '\eta_2', '\eta_3', '\eta_4', 'limit', 'Location', 'best');
xlabel('Time (s)'); ylabel('\eta_i (deg)');
title('Per-Rotor Tilt about Body-x (lateral)'); grid on;

subplot(2,2,3);
plot(t, rad2deg(phi), 'LineWidth', 1.5); hold on;
plot(t, rad2deg(theta), 'LineWidth', 1.5);
legend('\phi', '\theta', 'Location', 'best');
xlabel('Time (s)'); ylabel('angle (deg)');
title('Body Attitude (held level)'); grid on;

subplot(2,2,4);
plot(t, T, 'b', 'LineWidth', 1.5); hold on;
plot(t, params.m*params.g*ones(size(t)), 'k--', 'LineWidth', 1.2);
legend('|F_c|', 'mg', 'Location', 'best');
xlabel('Time (s)'); ylabel('thrust (N)');
title('Total Thrust Magnitude'); grid on;

try
    sgtitle(case_title);
catch
end
end
