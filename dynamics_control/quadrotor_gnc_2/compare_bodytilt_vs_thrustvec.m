clc; clear; close all;
this_dir = fileparts(mfilename('fullpath'));
% Project folders on the path, EXCEPT _claude_tmp (old backups must never
% shadow the real files); also drop it if an earlier run added it, and
% refresh MATLAB's file cache so edited files are picked up.
p_ = strsplit(genpath(this_dir), pathsep);
p_ = p_(~cellfun(@isempty, p_) & cellfun(@isempty, strfind(p_, '_claude_tmp')));
addpath(strjoin(p_, pathsep));
q_ = strsplit(path, pathsep);
q_ = q_(~cellfun(@isempty, strfind(q_, '_claude_tmp')));
if ~isempty(q_), rmpath(q_{:}); end
rehash;
clear p_ q_
%% Trade study: body tilt ("thrust input control") vs. THRUST VEC COMMON
%% (all four props share one gamma/eta) vs. THRUST VEC SEPARATE (each prop
%% has its own gamma_i/eta_i). Same vehicle/environment params and same
%% reference command; compares forward-velocity tracking error and pitch.
S0_ = LoadRunAllSettings(this_dir);   % vehicle params from run_all_designs.m
params = S0_.P;
clear S0_

ref.x = 1000;
ref.y = 0;
ref.z = 0;
% Both designs now share the same x/y/z velocity-command cascades
ref.psi = 0;
% Tuned gains + speed caps from run_all_designs.m: GB.* for body tilt, GT.* for thrust vec
ref_tv = MergeFields(ref, LoadTunedGains(this_dir, 'thrustvec'));
ref    = MergeFields(ref, LoadTunedGains(this_dir, 'bodytilt'));

tspan = [0, 500];

%% --- Body tilt ("thrust input control": whole airframe tilts) ---
var0_bt = zeros(23,1);   % body tilt now has 5 integral states (19:23)
[t_bt, state_bt] = ode45(@(t, var) ClosedLoopQuadrotorEOM(t, var, params, ref), ...
                          tspan, var0_bt);

%% --- Thrust vec COMMON (all props share one gamma/eta, body level) ---
var0_tv = zeros(29,1);
[t_tv, state_tv] = ode45(@(t, var) closedloopEOMthrustvec_common(t, var, params, ref_tv), ...
                          tspan, var0_tv);

%% --- Thrust vec SEPARATE (each prop its own gamma_i/eta_i, body level) ---
var0_ts = zeros(47,1);
[t_ts, state_ts] = ode45(@(t, var) closedloopEOMthrustvec_separate(t, var, params, ref_tv), ...
                          tspan, var0_ts);

%% --- Forward velocity error each design's PI loop actually regulates:
%% inertial x-velocity minus that design's own v_cmd (from the controller)
u_err_bt = zeros(length(t_bt),1);
for i = 1:length(t_bt)
    [~, ~, ~, d] = ClosedLoopController(state_bt(i,:), params, ref);
    u_err_bt(i) = d.xE_dot - d.vx_cmd;
end
u_err_tv = zeros(length(t_tv),1);
for i = 1:length(t_tv)
    [~, ~, ~, ~, d] = closedloopthrustvec_common(state_tv(i,:), params, ref_tv);
    u_err_tv(i) = d.xE_dot - d.vx_cmd;
end
u_err_ts = zeros(length(t_ts),1);
for i = 1:length(t_ts)
    [~, ~, ~, ~, d] = closedloopthrustvec_separate(state_ts(i,:), params, ref_tv);
    u_err_ts(i) = d.xE_dot - d.vx_cmd;
end

theta_bt_deg = rad2deg(state_bt(:,5));
theta_tv_deg = rad2deg(state_tv(:,5));
theta_ts_deg = rad2deg(state_ts(:,5));

%% --- Plot: velocity error and pitch angle, all three designs overlaid ---
figure('Name', 'Body Tilt vs Thrust Vec (Common) vs Thrust Vec (Separate)', 'NumberTitle', 'off', ...
       'Units', 'normalized', 'OuterPosition', [0 0 1 1]);

subplot(2,1,1);
plot(t_bt, u_err_bt, 'b', 'LineWidth', 1.5); hold on;
plot(t_tv, u_err_tv, 'r', 'LineWidth', 1.5);
plot(t_ts, u_err_ts, 'g--', 'LineWidth', 1.5); hold off;
xlabel('Time (s)'); ylabel('x-dot_E - v_{x,cmd} (m/s)');
title('Forward Velocity Tracking Error');
legend('Body Tilt (thrust input control)', 'Thrust Vec (Common)', 'Thrust Vec (Separate)', 'Location', 'best');
grid on;

subplot(2,1,2);
plot(t_bt, theta_bt_deg, 'b', 'LineWidth', 1.5); hold on;
plot(t_tv, theta_tv_deg, 'r', 'LineWidth', 1.5);
plot(t_ts, theta_ts_deg, 'g--', 'LineWidth', 1.5); hold off;
xlabel('Time (s)'); ylabel('\theta (deg)');
title('Body Pitch Angle');
legend('Body Tilt (thrust input control)', 'Thrust Vec (Common)', 'Thrust Vec (Separate)', 'Location', 'best');
grid on;

try
    sgtitle('Trade Study: Body Tilt vs Thrust Vec (Common) vs Thrust Vec (Separate)');
catch
    % sgtitle unavailable (e.g. Octave) -- subplot titles are enough
end

fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'comparison');   % repo figures/
SaveCurrentFigure(fig_dir, 'compare_velocity_error_pitch.png');

fprintf('Body tilt:            final x=%.3f  max|u_err|=%.4f  max|theta|=%.2f deg\n', ...
        state_bt(end,1), max(abs(u_err_bt)), max(abs(theta_bt_deg)));
fprintf('Thrust vec common:    final x=%.3f  max|u_err|=%.4f  max|theta|=%.2f deg\n', ...
        state_tv(end,1), max(abs(u_err_tv)), max(abs(theta_tv_deg)));
fprintf('Thrust vec separate:  final x=%.3f  max|u_err|=%.4f  max|theta|=%.2f deg\n', ...
        state_ts(end,1), max(abs(u_err_ts)), max(abs(theta_ts_deg)));
