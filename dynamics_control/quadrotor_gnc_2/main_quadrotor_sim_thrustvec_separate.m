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
%% THRUST VEC (SEPARATE TILT): each propeller tilts ON ITS OWN on two
%% body axes -- gamma_i about body-y (forward) and eta_i about body-x
%% (lateral), i = 1..4, each limited to +/-30 deg -- while the airframe is
%% held level. Per-rotor angles come from a least-norm allocation of the
%% full force + moment demand (AllocateThrustVecSeparate). (See
%% main_quadrotor_sim_thrustvec_common.m for the version where all four
%% propellers share one gamma and one eta.)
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

%% Controller gains (identical to the body-tilt and common-tilt sims)
% x (forward)
% y (lateral)
% z (vertical)
% Design rule: to stop inside the braking zone, k_pos < 2*a_max/v_max,
% Gains + speed caps: the tuned set from run_all_designs.m (GT.*)
ref = MergeFields(ref, LoadTunedGains(this_dir, 'thrustvec'));
% with a_max = g*tan(30 deg) ~ 5.7 m/s^2 (horizontal). Above that, the
% vehicle hits the tilt limit while braking and overshoots.

%% Initial condition: hover at origin, level, props untilted
% 47-element augmented state:
%   1:12  - real states [xE yE zE phi theta psi uB vB wB p q r]
%   13:18 - unused Fc/Gc slots (overwritten below for plotting)
%   19:23 - integrals [xi_phi; xi_theta; xi_u; xi_v; xi_z]
%   24:47 - prop-tilt servos, 6 per rotor, rotor i starting at 24+6(i-1):
%           [gam_i; gam_i_dot; gam_i_int; eta_i; eta_i_dot; eta_i_int]
var0 = zeros(47,1);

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

%% Closed-loop nonlinear simulation (THRUST VEC SEPARATE)
[t, state] = ode45(@(t, var) closedloopEOMthrustvec_separate(t, var, params, ref), ...
                    tspan, var0);

%% Same design in STILL AIR -- the reference path for the path-error
%% analysis (the 'Ideal' case, as in motorf_robust). Only re-run when
%% run_all_designs.m turned the wind on.
if isfield(params, 'wind') && ~isempty(params.wind)
    params_still = rmfield(params, 'wind');
    [t_still, state_still] = ode45(@(t, var) closedloopEOMthrustvec_separate(t, var, params_still, ref), ...
                                   tspan, var0);
else
    t_still = t;  state_still = state;
end

%% Post-process: recompute controller outputs along the trajectory
N = length(t);
[gam_hist, eta_hist] = SeparateTiltAngles(state, params);   % N x 4 each (actual)
Fc_hist = zeros(N, 3);
Gc_hist = zeros(N, 3);
motor_forces_hist = zeros(N, 4);
VE_hist   = zeros(N, 3);   % inertial velocity [xE_dot yE_dot zE_dot]
vcmd_hist = zeros(N, 3);   % velocity commands [vx_cmd vy_cmd vz_cmd]
T_hist = zeros(N, 1);      % total thrust magnitude |sum f_i n_i|
[rpos, ~] = RotorGeometry(params.d);
for i = 1:N
    [Fz_i, Gc_i, ~, ~, dbg] = closedloopthrustvec_separate(state(i,:), params, ref);
    g_i = gam_hist(i,:)';  e_i = eta_hist(i,:)';
    f_i = ComputeMotorForcesThrustVecSeparate(Fz_i, Gc_i, g_i, e_i, params.d, params.km);
    Fc_i = zeros(3,1);
    for k = 1:4
        Fc_i = Fc_i + f_i(k)*ThrustDirection(g_i(k), e_i(k));
    end
    Fc_hist(i,:) = Fc_i';
    Gc_hist(i,:) = Gc_i';
    motor_forces_hist(i,:) = f_i';
    VE_hist(i,:)   = [dbg.xE_dot, dbg.yE_dot, dbg.zE_dot];
    vcmd_hist(i,:) = [dbg.vx_cmd, dbg.vy_cmd, dbg.vz_cmd];
    T_hist(i) = norm(Fc_i);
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
    show = PlotSelection(RUN_ALL.plot, 'thrustvec_separate');
else
    show = PlotSelection(struct(), 'thrustvec_separate');
end

%% Plots (each saved as a PNG into figures/)
fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'thrustvec_separate');   % repo figures/

if show.all_states
    PlotAllStates(t, state, 'Nonlinear Closed-Loop Quadrotor - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_all_states.png');
end

if show.motor_forces
    PlotMotorForces(t, motor_forces_hist, 'Motor Thrust Forces - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_motor_forces.png');
end

if show.tracking_error
    PlotTrackingError(t, pos_err, vel_err, modes, 'X / Y / Z Tracking Error - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_tracking_error_xyz.png');
end

if show.velocity_tracking
    PlotVelocityTracking(t, VE_hist, vcmd_hist, 'Velocity vs. Commanded Velocity - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_velocity_tracking.png');
end

if show.yz_response
    PlotYZResponse(t, state(:,2), state(:,3), VE_hist(:,2), VE_hist(:,3), ...
                   vcmd_hist(:,2), vcmd_hist(:,3), ref, 'Y and Z Response - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_yz_response.png');
end

if show.propeller_tilt
    PlotPropellerTiltSeparate(t, gam_hist, eta_hist, state(:,4), state(:,5), T_hist, params, ...
                              'Per-Rotor Prop Tilt, Attitude & Thrust - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_propeller_tilt.png');
end

% Forward velocity error + pitch (for the trade-study comparison against
% the body-tilt design's own run of this same plot)
if show.velocity_error_pitch
    PlotVelocityErrorAndPitch(t, vel_err(:,1), rad2deg(state(:,5)), ...
                              'Velocity Error & Pitch - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_velocity_error_pitch.png');
end

if show.trajectory_3d
    PlotTrajectory3D(t, state, params, ref, '3D Trajectory - Thrust Vec (Separate)', ...
                     TrajOpts3D(show, params, state, state_still));
    figure(findobj('Type', 'figure', 'Name', '3D Trajectory - Thrust Vec (Separate)'));   % save the static view
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_trajectory_3d.png');
end

%% Transient response: rise time, max overshoot, 5% settling time,
%% damping ratio, time constant, max error -- all computed from this run
%% and the current gains (settle band / rise band from ref.settle_band /
%% ref.rise_band if set, else 5% and 10-90%)
TM = TransientMetrics(t, state(:,1:3), VE_hist, vcmd_hist, ref, 'Thrust Vec (Separate)');
if show.transient_response
    PlotTransientResponse(t, state(:,1:3), VE_hist, vcmd_hist, ref, TM, ...
                          'Transient Response - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_transient_response.png');
end
%% Attitude transient: phi/theta/psi vs. commanded attitude and p/q/r,
%% with peak |error|, settling time and RMS error labeled (level hold: reference = [0 0 psi_ref])
if show.attitude_transient
    if isfield(ref, 'att_band'), att_band = ref.att_band; else, att_band = 0.05; end
    PlotAttitudeTransient(t, state(:,4:6), state(:,10:12), [0, 0, ref.psi], ...
                          'Attitude Transient Response - Thrust Vec (Separate)', att_band);
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_attitude_transient.png');
end
if show.transient_table
    PlotTransientTable(TM, 'Transient Metrics - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_transient_table.png');
end
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS
    if ~isfield(RUN_ALL, 'metrics'), RUN_ALL.metrics = {}; end
    RUN_ALL.metrics{end+1} = TM;   % collected for the 3-way table
end

%% Path error in wind: e(t) = r(t) - r_still(t), plus cross-track from the
%% straight start -> target line (see analysis/PathError.m)
PE = PathError(t, state(:,1:3), t_still, state_still(:,1:3), var0(1:3).', ...
               [ref.x, ref.y, ref.z], modes, params, 'Thrust Vec (Separate)');
if show.path_error
    PlotPathError(PE, var0(1:3).', [ref.x, ref.y, ref.z], 'Path Error in Wind - Thrust Vec (Separate)');
    SaveCurrentFigure(fig_dir, 'thrustvec_separate_path_error.png');
end
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS
    if ~isfield(RUN_ALL, 'path'), RUN_ALL.path = {}; end
    RUN_ALL.path{end+1} = PE;   % collected for the 3-way path-error table
end

%% Summary
fprintf('=== THRUST VEC (SEPARATE TILT) ===\n');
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
fprintf('Max |gamma_i| = %.2f deg   Max |eta_i| = %.2f deg   (limit %.0f deg)\n', ...
        max(abs(rad2deg(gam_hist(:)))), max(abs(rad2deg(eta_hist(:)))), rad2deg(params.tilt_max));
fprintf('Max spread between rotors: gamma %.3f deg, eta %.3f deg   (0 = same as common tilt)\n', ...
        max(max(rad2deg(gam_hist),[],2) - min(rad2deg(gam_hist),[],2)), ...
        max(max(rad2deg(eta_hist),[],2) - min(rad2deg(eta_hist),[],2)));
fprintf('Max |phi| = %.3f deg   Max |theta| = %.3f deg   (body held level)\n', ...
        max(abs(rad2deg(state(:,4)))), max(abs(rad2deg(state(:,5)))));
fprintf('Motor force range: %.4f to %.4f N (hover = %.4f N)\n', ...
        min(motor_forces_hist(:)), max(motor_forces_hist(:)), params.m*params.g/4);
fprintf('\n');
PrintTransientTable(TM);
fprintf('\n');
PrintPathErrorTable(PE);
