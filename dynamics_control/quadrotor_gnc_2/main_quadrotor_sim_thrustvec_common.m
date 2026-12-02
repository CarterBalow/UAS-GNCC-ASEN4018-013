% When run from run_all_designs.m, keep the other designs' figures open
% and only clear this script's own variables (keeping the shared settings
% in RUN_ALL); run on its own, start clean.
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS
    clearvars -except RUN_ALL_DESIGNS RUN_ALL
else
    clc; clear; close all;
end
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
%% THRUST VEC (COMMON TILT): all four propellers tilt TOGETHER on two
%% body axes -- one gamma about body-y (forward) and one eta about body-x
%% (lateral), shared by every rotor, each limited to +/-30 deg -- while
%% the airframe is held level. (See main_quadrotor_sim_thrustvec_separate.m
%% for the version where each propeller tilts on its own.)
%% Same outer loop (v_cmd cascade) and same targets setup as the
%% body-tilt sim (main_quadrotor_sim.m), so the two can be compared
%% directly.

%% Vehicle + environment parameters (same as the body-tilt sim)
S0_ = LoadRunAllSettings(this_dir);   % vehicle params from run_all_designs.m
params = S0_.P;
clear S0_

%% ======================= TARGETS (edit here) ===========================
% (Used when this script is run ON ITS OWN. run_all_designs.m overrides
%  all targets, gains, params, tspan and initial state with its own.)
% Each axis can target a POSITION or a constant VELOCITY:
%   ref.<axis>_mode = 'position' -> flies to ref.x / ref.y / ref.z (m)
%   ref.<axis>_mode = 'velocity' -> holds ref.vx / ref.vy / ref.vz (m/s,
%                                   inertial), position is left free
% Velocity targets are capped at u_max / v_max / w_max below.
% NED frame: z is DOWN, so climbing to 3 m altitude is ref.z = -3 and
% climbing at 0.5 m/s is ref.vz = -0.5.

% x (forward)
ref.x_mode = 'position';
ref.x      = 7;       % target x position (m)
ref.vx     = 0;        % target x velocity (m/s) -- used in 'velocity' mode

% y (lateral)
ref.y_mode = 'position';
ref.y      = 12;       % target y position (m)
ref.vy     = 0;        % target y velocity (m/s) -- used in 'velocity' mode

% z (vertical, NED)
ref.z_mode = 'position';
ref.z      = -3;       % target z position (m)  (-3 = 3 m up)
ref.vz     = 0;        % target z velocity (m/s) -- used in 'velocity' mode

ref.psi    = 0;        % heading hold (rad)

tspan = [0, 20];       % simulation time (s)
%% =======================================================================

%% Controller gains (identical to the body-tilt sim)
% x (forward)
% y (lateral)
% z (vertical)
% Design rule: to stop inside the braking zone, k_pos < 2*a_max/v_max,
% Gains + speed caps: the tuned set from run_all_designs.m (GT.*)
ref = MergeFields(ref, LoadTunedGains(this_dir, 'thrustvec'));
% with a_max = g*tan(30 deg) ~ 5.7 m/s^2 (horizontal). Above that, the
% vehicle hits the tilt limit while braking and overshoots.

%% Initial condition: hover at origin, level, props untilted
% 29-element augmented state:
%   1:12  - real states [xE yE zE phi theta psi uB vB wB p q r]
%   13:18 - unused Fc/Gc slots (overwritten below for plotting)
%   19:23 - integrals [xi_phi; xi_theta; xi_u; xi_v; xi_z]
%   24:29 - prop-tilt servos [gam; gam_dot; gam_i; eta; eta_dot; eta_i]
var0 = zeros(29,1);

%% Shared settings from run_all_designs.m -- when run from there, its
%% targets, gains, sim time, vehicle params and starting state replace
%% everything set above, so all three designs fly the exact same case.
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS
    params = RUN_ALL.params;
    if isfield(RUN_ALL, 'ref_thrustvec')
        ref = RUN_ALL.ref_thrustvec;   % shared targets + this design's gains
    else
        ref = RUN_ALL.ref;
    end
    tspan  = RUN_ALL.tspan;
    var0(1:12) = RUN_ALL.x0(:);   % real states only; integrals/servos start at 0
end

%% Closed-loop nonlinear simulation (THRUST VEC COMMON)
[t, state] = ode45(@(t, var) closedloopEOMthrustvec_common(t, var, params, ref), ...
                    tspan, var0);

%% Same design in STILL AIR -- the reference path for the path-error
%% analysis (the 'Ideal' case, as in motorf_robust). Only re-run when
%% run_all_designs.m turned the wind on.
if isfield(params, 'wind') && ~isempty(params.wind)
    params_still = rmfield(params, 'wind');
    [t_still, state_still] = ode45(@(t, var) closedloopEOMthrustvec_common(t, var, params_still, ref), ...
                                   tspan, var0);
else
    t_still = t;  state_still = state;
end

%% Post-process: recompute controller outputs along the trajectory
N = length(t);
Fc_hist = zeros(N, 3);
Gc_hist = zeros(N, 3);
motor_forces_hist = zeros(N, 4);
VE_hist   = zeros(N, 3);   % inertial velocity [xE_dot yE_dot zE_dot]
vcmd_hist = zeros(N, 3);   % velocity commands [vx_cmd vy_cmd vz_cmd]
tiltref_hist = zeros(N, 2);   % [gam_ref eta_ref]
T_hist = zeros(N, 1);
for i = 1:N
    [T_i, Gc_i, ~, ~, dbg] = closedloopthrustvec_common(state(i,:), params, ref);
    gam_i = max(min(state(i,24), params.tilt_max), -params.tilt_max);
    eta_i = max(min(state(i,27), params.tilt_max), -params.tilt_max);
    Fc_hist(i,:) = (T_i * ThrustDirection(gam_i, eta_i))';
    Gc_hist(i,:) = Gc_i';
    motor_forces_hist(i,:) = ComputeMotorForcesThrustVecCommon(T_i, Gc_i, gam_i, eta_i, ...
                                                         params.d, params.km)';
    VE_hist(i,:)   = [dbg.xE_dot, dbg.yE_dot, dbg.zE_dot];
    vcmd_hist(i,:) = [dbg.vx_cmd, dbg.vy_cmd, dbg.vz_cmd];
    tiltref_hist(i,:) = [dbg.gam_ref, dbg.eta_ref];
    T_hist(i) = T_i;
end
state(:,13:15) = Fc_hist;   % body-frame control force [Xc Yc Zc]
state(:,16:18) = Gc_hist;

% Tracking errors
pos_err = state(:,1:3) - [ref.x, ref.y, ref.z];
vel_err = VE_hist - vcmd_hist;
modes   = {ref.x_mode, ref.y_mode, ref.z_mode};

%% Plot selection: switches in the PLOT block of run_all_designs.m;
%% run on its own, every plot is drawn
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS && isfield(RUN_ALL, 'plot')
    show = PlotSelection(RUN_ALL.plot, 'thrustvec_common');
else
    show = PlotSelection(struct(), 'thrustvec_common');
end

%% Plots (each saved as a PNG into figures/)
fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'thrustvec_common');   % repo figures/

if show.all_states
    PlotAllStates(t, state, 'Nonlinear Closed-Loop Quadrotor - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_all_states.png');
end

if show.motor_forces
    PlotMotorForces(t, motor_forces_hist, 'Motor Thrust Forces - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_motor_forces.png');
end

if show.tracking_error
    PlotTrackingError(t, pos_err, vel_err, modes, 'X / Y / Z Tracking Error - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_tracking_error_xyz.png');
end

if show.velocity_tracking
    PlotVelocityTracking(t, VE_hist, vcmd_hist, 'Velocity vs. Commanded Velocity - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_velocity_tracking.png');
end

if show.yz_response
    PlotYZResponse(t, state(:,2), state(:,3), VE_hist(:,2), VE_hist(:,3), ...
                   vcmd_hist(:,2), vcmd_hist(:,3), ref, 'Y and Z Response - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_yz_response.png');
end

if show.propeller_tilt
    PlotPropellerTiltCommon(t, state(:,24), state(:,27), tiltref_hist(:,1), tiltref_hist(:,2), ...
                      state(:,4), state(:,5), T_hist, params, 'Prop Tilt, Attitude & Thrust - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_propeller_tilt.png');
end

% Forward velocity error + pitch (for the trade-study comparison against
% the body-tilt design's own run of this same plot)
if show.velocity_error_pitch
    PlotVelocityErrorAndPitch(t, vel_err(:,1), rad2deg(state(:,5)), ...
                              'Velocity Error & Pitch - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_velocity_error_pitch.png');
end

if show.trajectory_3d
    PlotTrajectory3D(t, state, params, ref, '3D Trajectory - Thrust Vec (Common)', ...
                     TrajOpts3D(show, params, state, state_still));
    figure(findobj('Type', 'figure', 'Name', '3D Trajectory - Thrust Vec (Common)'));   % save the static view
    SaveCurrentFigure(fig_dir, 'thrustvec_common_trajectory_3d.png');
end

%% Transient response: rise time, max overshoot, 5% settling time,
%% damping ratio, time constant, max error -- all computed from this run
%% and the current gains (settle band / rise band from ref.settle_band /
%% ref.rise_band if set, else 5% and 10-90%)
TM = TransientMetrics(t, state(:,1:3), VE_hist, vcmd_hist, ref, 'Thrust Vec (Common)');
if show.transient_response
    PlotTransientResponse(t, state(:,1:3), VE_hist, vcmd_hist, ref, TM, ...
                          'Transient Response - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_transient_response.png');
end
%% Attitude transient: phi/theta/psi vs. commanded attitude and p/q/r,
%% with peak |error|, settling time and RMS error labeled (level hold: reference = [0 0 psi_ref])
if show.attitude_transient
    if isfield(ref, 'att_band'), att_band = ref.att_band; else, att_band = 0.05; end
    PlotAttitudeTransient(t, state(:,4:6), state(:,10:12), [0, 0, ref.psi], ...
                          'Attitude Transient Response - Thrust Vec (Common)', att_band);
    SaveCurrentFigure(fig_dir, 'thrustvec_common_attitude_transient.png');
end
if show.transient_table
    PlotTransientTable(TM, 'Transient Metrics - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_transient_table.png');
end
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS
    if ~isfield(RUN_ALL, 'metrics'), RUN_ALL.metrics = {}; end
    RUN_ALL.metrics{end+1} = TM;   % collected for the 3-way table
end

%% Path error in wind: e(t) = r(t) - r_still(t), plus cross-track from the
%% straight start -> target line (see analysis/PathError.m)
PE = PathError(t, state(:,1:3), t_still, state_still(:,1:3), var0(1:3).', ...
               [ref.x, ref.y, ref.z], modes, params, 'Thrust Vec (Common)');
if show.path_error
    PlotPathError(PE, var0(1:3).', [ref.x, ref.y, ref.z], 'Path Error in Wind - Thrust Vec (Common)');
    SaveCurrentFigure(fig_dir, 'thrustvec_common_path_error.png');
end
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS
    if ~isfield(RUN_ALL, 'path'), RUN_ALL.path = {}; end
    RUN_ALL.path{end+1} = PE;   % collected for the 3-way path-error table
end

%% Summary
fprintf('=== THRUST VEC (COMMON TILT) ===\n');
fprintf('Final position: x=%.3f  y=%.3f  z=%.3f m\n', state(end,1), state(end,2), state(end,3));
fprintf('Final velocity: x=%.3f  y=%.3f  z=%.3f m/s (inertial)\n', VE_hist(end,:));
axis_names = 'xyz';
for k = 1:3
    if strcmpi(modes{k}, 'position')
        fprintf('  %s: position target %.2f m, final error %.4f m\n', ...
                axis_names(k), ref.(axis_names(k)), pos_err(end,k));
    else
        fprintf('  %s: velocity target %.2f m/s, final error %.4f m/s\n', ...
                axis_names(k), ref.(['v' axis_names(k)]), vel_err(end,k));
    end
end
fprintf('Max |gamma| = %.2f deg   Max |eta| = %.2f deg   (limit %.0f deg)\n', ...
        max(abs(rad2deg(state(:,24)))), max(abs(rad2deg(state(:,27)))), rad2deg(params.tilt_max));
fprintf('Max |phi| = %.3f deg   Max |theta| = %.3f deg   (body held level)\n', ...
        max(abs(rad2deg(state(:,4)))), max(abs(rad2deg(state(:,5)))));
fprintf('Motor force range: %.4f to %.4f N (hover = %.4f N)\n', ...
        min(motor_forces_hist(:)), max(motor_forces_hist(:)), params.m*params.g/4);
fprintf('\n');
PrintTransientTable(TM);
fprintf('\n');
PrintPathErrorTable(PE);
