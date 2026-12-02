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

%% Body-tilt (thrust input) y/z control-law check
% 3D waypoint move from hover at the origin to (10, 10, -5) m -- i.e.
% 10 m forward, 10 m right, climb 5 m (NED, z down) -- starting with a
% 20 deg yaw offset that the yaw hold must remove while the x/y loops
% are already flying. Exercises every new piece at once: y cascade,
% z cascade, heading-frame rotation, cos(phi)cos(theta) thrust
% projection, and yaw angle hold.

S0_ = LoadRunAllSettings(this_dir);   % vehicle params from run_all_designs.m
params = S0_.P;
clear S0_

ref.x = 10;  ref.y = 10;  ref.z = -5;  ref.psi = 0;
ref = MergeFields(ref, LoadTunedGains(this_dir, 'bodytilt'));   % tuned GB.* gains + speed caps

var0 = zeros(23,1);
var0(6) = deg2rad(20);    % initial yaw offset
tspan = [0, 30];

[t, state] = ode45(@(t, var) ClosedLoopQuadrotorEOM(t, var, params, ref), ...
                    tspan, var0);

Fc_hist = zeros(length(t), 3);
Gc_hist = zeros(length(t), 3);
motor_forces_hist = zeros(length(t), 4);
for i = 1:length(t)
    [Fc_i, Gc_i] = ClosedLoopController(state(i,:), params, ref);
    Fc_hist(i,:) = Fc_i';
    Gc_hist(i,:) = Gc_i';
    motor_forces_hist(i,:) = ComputeMotorForces(Fc_i, Gc_i, params.d, params.km)';
end
state(:,13:15) = Fc_hist;
state(:,16:18) = Gc_hist;

fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'body_tilt');   % repo figures/
PlotAllStates(t, state, 'Body Tilt - 3D Waypoint (10, 10, -5) with 20 deg Yaw Offset');
SaveCurrentFigure(fig_dir, 'bodytilt_yz_all_states.png');
PlotMotorForces(t, motor_forces_hist, 'Motor Thrust Forces - 3D Waypoint');
SaveCurrentFigure(fig_dir, 'bodytilt_yz_motor_forces.png');

fprintf('Final position: x=%.4f  y=%.4f  z=%.4f  (target %.1f, %.1f, %.1f)\n', ...
        state(end,1), state(end,2), state(end,3), ref.x, ref.y, ref.z);
fprintf('Final yaw: %.4f deg   max|phi|=%.2f deg   max|theta|=%.2f deg\n', ...
        rad2deg(state(end,6)), max(abs(rad2deg(state(:,4)))), max(abs(rad2deg(state(:,5)))));
fprintf('Motor force range: %.4f to %.4f N (hover = %.4f N)\n', ...
        min(motor_forces_hist(:)), max(motor_forces_hist(:)), params.m*params.g/4);
