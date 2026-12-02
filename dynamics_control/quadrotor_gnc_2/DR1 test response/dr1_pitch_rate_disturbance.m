clc; clear; close all;
this_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(this_dir);   % quadrotor_gnc root -- holds dynamics/, control/, plotting/, mixing/
p_ = strsplit(genpath(root_dir), pathsep);   % project folders, EXCEPT _claude_tmp
p_ = p_(~cellfun(@isempty, p_) & cellfun(@isempty, strfind(p_, '_claude_tmp')));
addpath(strjoin(p_, pathsep));
q_ = strsplit(path, pathsep);
q_ = q_(~cellfun(@isempty, strfind(q_, '_claude_tmp')));
if ~isempty(q_), rmpath(q_{:}); end
rehash;  clear p_ q_

%% DR1: Inner-loop PID disturbance-rejection test
%
% Vehicle starts at trim (hover, all states zero) EXCEPT a +0.1 rad/s
% pitch-rate (q) disturbance injected on the initial condition. The
% outer-loop reference is held at the origin (no position/velocity
% command), so what's plotted is purely the inner-loop attitude PID's
% response to a rate disturbance -- for all three closed-loop designs:
%   1) Body tilt           (thrust input control: whole airframe tilts)
%   2) Thrust vec COMMON   (all four props share one gamma / eta)
%   3) Thrust vec SEPARATE (each prop has its own gamma_i / eta_i)
%
% Outputs (all saved as PNGs into the repo's figures/3_requirement_tests/DR1/):
%   dr1_bodytilt_all_states.png / _motor_forces.png
%   dr1_thrustvec_common_all_states.png / _motor_forces.png / _propeller_tilt.png
%   dr1_thrustvec_separate_all_states.png / _motor_forces.png / _propeller_tilt.png
%   dr1_pitch_rate_error.png - pitch-rate error, all three designs overlaid

%% Vehicle + environment parameters (same as the trade-study sims)
S0_ = LoadRunAllSettings(root_dir);   % vehicle params from run_all_designs.m
params = S0_.P;
clear S0_

%% Reference: hold trim at the origin (no position command). Keeping the
%% outer loop quiescent isolates the inner-loop PID's own response to the
%% rate disturbance from any outer-loop cruise behavior.
ref.x = 0;
ref.y = 0;
ref.z = 0;
% y/z velocity-command cascades (shared by both designs)
ref.psi = 0;
% Tuned gains + speed caps from run_all_designs.m: GB.* for body tilt, GT.* for thrust vec
ref_tv = MergeFields(ref, LoadTunedGains(root_dir, 'thrustvec'));
ref    = MergeFields(ref, LoadTunedGains(root_dir, 'bodytilt'));

tspan = [0, 5];   % inner-loop dynamics are fast; the disturbance should
                   % settle out well within this window

fig_dir = fullfile(fileparts(fileparts(root_dir)), 'figures', '3_requirement_tests', 'DR1');   % repo figures/

%% ------------------- Body tilt (thrust input control) -------------------
% 23-element state: 1:12 real states [x y z phi theta psi u v w p q r],
% 13:18 unused Fc/Gc slots (overwritten below), 19:23 integral states.
var0_bt = zeros(23,1);
var0_bt(11) = 0.1;   % q (pitch rate) disturbance, state index 11

[t_bt, state_bt] = ode45(@(t, var) ClosedLoopQuadrotorEOM(t, var, params, ref), ...
                          tspan, var0_bt);

Fc_hist_bt = zeros(length(t_bt), 3);
Gc_hist_bt = zeros(length(t_bt), 3);
motor_forces_bt = zeros(length(t_bt), 4);
for i = 1:length(t_bt)
    [Fc_i, Gc_i] = ClosedLoopController(state_bt(i,:), params, ref);
    Fc_hist_bt(i,:) = Fc_i';
    Gc_hist_bt(i,:) = Gc_i';
    motor_forces_bt(i,:) = ComputeMotorForces(Fc_i, Gc_i, params.d, params.km)';
end
state_bt(:,13:15) = Fc_hist_bt;
state_bt(:,16:18) = Gc_hist_bt;

PlotAllStates(t_bt, state_bt, 'DR1: +0.1 rad/s Pitch Rate Disturbance - Body Tilt');
SaveCurrentFigure(fig_dir, 'dr1_bodytilt_all_states.png');

PlotMotorForces(t_bt, motor_forces_bt, 'DR1: Motor Forces - Body Tilt');
SaveCurrentFigure(fig_dir, 'dr1_bodytilt_motor_forces.png');

fprintf('Body tilt:           max|q|=%.4f rad/s, q(end)=%.5f rad/s, max|theta|=%.2f deg\n', ...
        max(abs(state_bt(:,11))), state_bt(end,11), max(abs(rad2deg(state_bt(:,5)))));

%% ------------------- Thrust vec (COMMON tilt) -------------------
% 29-element state: 1:12 real states (same convention), 13:18 Fc/Gc,
% 19:23 integrals [xi_phi; xi_theta; xi_u; xi_v; xi_z],
% 24:29 prop-tilt servos [gam; gam_dot; gam_i; eta; eta_dot; eta_i].
% (params.tilt_max comes from run_all_designs.m)
var0_tv = zeros(29,1);
var0_tv(11) = 0.1;   % same pitch-rate disturbance, same state index

[t_tv, state_tv] = ode45(@(t, var) closedloopEOMthrustvec_common(t, var, params, ref_tv), ...
                          tspan, var0_tv);

Fc_hist_tv = zeros(length(t_tv), 3);
Gc_hist_tv = zeros(length(t_tv), 3);
motor_forces_tv = zeros(length(t_tv), 4);
tiltref_tv = zeros(length(t_tv), 2);
T_tv = zeros(length(t_tv), 1);
for i = 1:length(t_tv)
    [T_i, Gc_i, ~, ~, dbg] = closedloopthrustvec_common(state_tv(i,:), params, ref_tv);
    gam_i = max(min(state_tv(i,24), params.tilt_max), -params.tilt_max);
    eta_i = max(min(state_tv(i,27), params.tilt_max), -params.tilt_max);
    Fc_hist_tv(i,:) = (T_i * ThrustDirection(gam_i, eta_i))';
    Gc_hist_tv(i,:) = Gc_i';
    motor_forces_tv(i,:) = ComputeMotorForcesThrustVecCommon(T_i, Gc_i, gam_i, eta_i, ...
                                                       params.d, params.km)';
    tiltref_tv(i,:) = [dbg.gam_ref, dbg.eta_ref];
    T_tv(i) = T_i;
end
state_tv(:,13:15) = Fc_hist_tv;
state_tv(:,16:18) = Gc_hist_tv;

PlotAllStates(t_tv, state_tv, 'DR1: +0.1 rad/s Pitch Rate Disturbance - Thrust Vec (Common)');
SaveCurrentFigure(fig_dir, 'dr1_thrustvec_common_all_states.png');

PlotMotorForces(t_tv, motor_forces_tv, 'DR1: Motor Forces - Thrust Vec (Common)');
SaveCurrentFigure(fig_dir, 'dr1_thrustvec_common_motor_forces.png');

PlotPropellerTiltCommon(t_tv, state_tv(:,24), state_tv(:,27), tiltref_tv(:,1), tiltref_tv(:,2), ...
                  state_tv(:,4), state_tv(:,5), T_tv, params, ...
                  'DR1: Prop Tilt, Attitude & Thrust - Thrust Vec (Common)');
SaveCurrentFigure(fig_dir, 'dr1_thrustvec_common_propeller_tilt.png');

fprintf('Thrust vec common:   max|q|=%.4f rad/s, q(end)=%.5f rad/s, max|theta|=%.2f deg, theta(end)=%.4f deg\n', ...
        max(abs(state_tv(:,11))), state_tv(end,11), max(abs(rad2deg(state_tv(:,5)))), rad2deg(state_tv(end,5)));
fprintf('Thrust vec common:   max|gamma|=%.2f deg, gamma(end)=%.4f deg, max|eta|=%.2f deg\n', ...
        max(abs(rad2deg(state_tv(:,24)))), rad2deg(state_tv(end,24)), max(abs(rad2deg(state_tv(:,27)))));

%% ------------------- Thrust vec (SEPARATE tilt) -------------------
% 47-element state: 1:23 as above, 24:47 = 6 servo states per rotor
% [gam_i; gam_i_dot; gam_i_int; eta_i; eta_i_dot; eta_i_int].
var0_ts = zeros(47,1);
var0_ts(11) = 0.1;   % same pitch-rate disturbance, same state index

[t_ts, state_ts] = ode45(@(t, var) closedloopEOMthrustvec_separate(t, var, params, ref_tv), ...
                          tspan, var0_ts);

[gam_ts, eta_ts] = SeparateTiltAngles(state_ts, params);
Fc_hist_ts = zeros(length(t_ts), 3);
Gc_hist_ts = zeros(length(t_ts), 3);
motor_forces_ts = zeros(length(t_ts), 4);
T_ts = zeros(length(t_ts), 1);
for i = 1:length(t_ts)
    [Fz_i, Gc_i] = closedloopthrustvec_separate(state_ts(i,:), params, ref_tv);
    f_i = ComputeMotorForcesThrustVecSeparate(Fz_i, Gc_i, gam_ts(i,:)', eta_ts(i,:)', ...
                                              params.d, params.km);
    Fc_i = zeros(3,1);
    for k = 1:4
        Fc_i = Fc_i + f_i(k)*ThrustDirection(gam_ts(i,k), eta_ts(i,k));
    end
    Fc_hist_ts(i,:) = Fc_i';
    Gc_hist_ts(i,:) = Gc_i';
    motor_forces_ts(i,:) = f_i';
    T_ts(i) = norm(Fc_i);
end
state_ts(:,13:15) = Fc_hist_ts;
state_ts(:,16:18) = Gc_hist_ts;

PlotAllStates(t_ts, state_ts, 'DR1: +0.1 rad/s Pitch Rate Disturbance - Thrust Vec (Separate)');
SaveCurrentFigure(fig_dir, 'dr1_thrustvec_separate_all_states.png');

PlotMotorForces(t_ts, motor_forces_ts, 'DR1: Motor Forces - Thrust Vec (Separate)');
SaveCurrentFigure(fig_dir, 'dr1_thrustvec_separate_motor_forces.png');

PlotPropellerTiltSeparate(t_ts, gam_ts, eta_ts, state_ts(:,4), state_ts(:,5), T_ts, params, ...
                          'DR1: Per-Rotor Prop Tilt, Attitude & Thrust - Thrust Vec (Separate)');
SaveCurrentFigure(fig_dir, 'dr1_thrustvec_separate_propeller_tilt.png');

fprintf('Thrust vec separate: max|q|=%.4f rad/s, q(end)=%.5f rad/s, max|theta|=%.2f deg, theta(end)=%.4f deg\n', ...
        max(abs(state_ts(:,11))), state_ts(end,11), max(abs(rad2deg(state_ts(:,5)))), rad2deg(state_ts(end,5)));
fprintf('Thrust vec separate: max|gamma_i|=%.2f deg, max|eta_i|=%.2f deg\n', ...
        max(abs(rad2deg(gam_ts(:)))), max(abs(rad2deg(eta_ts(:)))));

%% ------------------- Pitch rate tracking error, all three designs -------------------
% This test holds trim (no pitch-rate command), so q_cmd = 0 throughout
% and the "error" is just q itself -- computed explicitly here so this
% stays correct if a nonzero q_cmd is ever added upstream of the inner loop.
q_err_bt = state_bt(:,11) - zeros(size(t_bt));
q_err_tv = state_tv(:,11) - zeros(size(t_tv));
q_err_ts = state_ts(:,11) - zeros(size(t_ts));

figure('Name', 'DR1: Pitch Rate Tracking Error', 'NumberTitle', 'off');
plot(t_bt, q_err_bt, 'b',   'LineWidth', 1.5); hold on;
plot(t_tv, q_err_tv, 'r',   'LineWidth', 1.5);
plot(t_ts, q_err_ts, 'g--', 'LineWidth', 1.5); hold off;
xlabel('Time (s)'); ylabel('q - q_{cmd} (rad/s)');
title('DR1: Pitch Rate Tracking Error - All Designs');
legend('Body Tilt', 'Thrust Vec (Common)', 'Thrust Vec (Separate)', 'Location', 'best');
grid on;
SaveCurrentFigure(fig_dir, 'dr1_pitch_rate_error.png');
