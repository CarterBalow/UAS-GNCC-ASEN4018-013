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
%% Vehicle + environment parameters (from run_all_designs.m)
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
ref.x      = 7;     % target x position (m)
ref.vx     = 0;        % target x velocity (m/s) -- used in 'velocity' mode

% y (lateral)
ref.y_mode = 'position';
ref.y      = 12;        % target y position (m)
ref.vy     = 0;        % target y velocity (m/s) -- used in 'velocity' mode

% z (vertical, NED)
ref.z_mode = 'position';
ref.z      = -3;       % target z position (m)  (-3 = 3 m up)
ref.vz     = 0;        % target z velocity (m/s) -- used in 'velocity' mode

ref.psi    = 0;        % heading hold (rad)

tspan = [0, 20];       % simulation time (s)
%% =======================================================================

%% Controller gains
% All three axes use the same cascade: position error -> saturated
% velocity command -> PI velocity loop (in 'velocity' mode the first
% stage is skipped and the target velocity is the command).
% Gains + speed caps: the tuned set from run_all_designs.m (GB.*)
ref = MergeFields(ref, LoadTunedGains(this_dir, 'bodytilt'));
%% Initial condition: hover at origin, zero rates/attitude
% 23-element augmented state:
%   1:12  - real states
%   13:18 - unused Fc/Gc slots (kept only so PlotAllStates' 18-column
%           format works; overwritten below with the real Fc/Gc history,
%           same convention as main_lab4.m)
%   19:23 - integral states [xi_phi; xi_theta; xi_u; xi_v; xi_z],
%           correctly integrated by ode45 (unlike 13:18, these ARE real
%           dynamics)
var0 = zeros(23,1);

%% Shared settings from run_all_designs.m -- when run from there, its
%% targets, gains, sim time, vehicle params and starting state replace
%% everything set above, so all three designs fly the exact same case.
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS
    params = RUN_ALL.params;
    if isfield(RUN_ALL, 'ref_bodytilt')
        ref = RUN_ALL.ref_bodytilt;   % shared targets + this design's gains
    else
        ref = RUN_ALL.ref;
    end
    tspan  = RUN_ALL.tspan;
    var0(1:12) = RUN_ALL.x0(:);   % real states only; integrals/servos start at 0
end

%% Closed-loop nonlinear simulation
[t, state] = ode45(@(t, var) ClosedLoopQuadrotorEOM(t, var, params, ref), ...
                    tspan, var0);

%% Same design in STILL AIR -- the reference path for the path-error
%% analysis (the 'Ideal' case, as in motorf_robust). Only re-run when
%% run_all_designs.m turned the wind on.
if isfield(params, 'wind') && ~isempty(params.wind)
    params_still = rmfield(params, 'wind');
    [t_still, state_still] = ode45(@(t, var) ClosedLoopQuadrotorEOM(t, var, params_still, ref), ...
                                   tspan, var0);
else
    t_still = t;  state_still = state;
end

%% Post-process: recompute controller outputs along the trajectory
%% (Fc/Gc, motor forces, inertial velocity, velocity commands) -- these
%% are not part of the integrated state
N = length(t);
Fc_hist = zeros(N, 3);
Gc_hist = zeros(N, 3);
motor_forces_hist = zeros(N, 4);
VE_hist   = zeros(N, 3);   % inertial velocity [xE_dot yE_dot zE_dot]
vcmd_hist = zeros(N, 3);   % velocity commands [vx_cmd vy_cmd vz_cmd]
att_ref_hist = zeros(N, 3);   % commanded attitude [phi_ref theta_ref psi_ref] (rad)
for i = 1:N
    [Fc_i, Gc_i, ~, dbg] = ClosedLoopController(state(i,:), params, ref);
    Fc_hist(i,:) = Fc_i';
    Gc_hist(i,:) = Gc_i';
    motor_forces_hist(i,:) = ComputeMotorForces(Fc_i, Gc_i, params.d, params.km)';
    VE_hist(i,:)   = [dbg.xE_dot, dbg.yE_dot, dbg.zE_dot];
    vcmd_hist(i,:) = [dbg.vx_cmd, dbg.vy_cmd, dbg.vz_cmd];
    att_ref_hist(i,:) = [dbg.phi_ref, dbg.theta_ref, ref.psi];
end
state(:,13:15) = Fc_hist;
state(:,16:18) = Gc_hist;

% Tracking errors
pos_err = state(:,1:3) - [ref.x, ref.y, ref.z];   % NaN-free; ignored by
                                                  % the plot for any axis
                                                  % in 'velocity' mode
vel_err = VE_hist - vcmd_hist;
modes   = {ref.x_mode, ref.y_mode, ref.z_mode};

%% Plot selection: switches in the PLOT block of run_all_designs.m;
%% run on its own, every plot is drawn
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS && isfield(RUN_ALL, 'plot')
    show = PlotSelection(RUN_ALL.plot, 'bodytilt');
else
    show = PlotSelection(struct(), 'bodytilt');
end

%% Plots (each saved as a PNG into figures/)
fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'body_tilt');   % repo figures/

if show.all_states
    PlotAllStates(t, state, 'Nonlinear Closed-Loop Quadrotor - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_all_states.png');
end

if show.motor_forces
    PlotMotorForces(t, motor_forces_hist, 'Motor Thrust Forces - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_motor_forces.png');
end

if show.tracking_error
    PlotTrackingError(t, pos_err, vel_err, modes, 'X / Y / Z Tracking Error - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_tracking_error_xyz.png');
end

if show.velocity_tracking
    PlotVelocityTracking(t, VE_hist, vcmd_hist, 'Velocity vs. Commanded Velocity - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_velocity_tracking.png');
end

if show.yz_response
    PlotYZResponse(t, state(:,2), state(:,3), VE_hist(:,2), VE_hist(:,3), ...
                   vcmd_hist(:,2), vcmd_hist(:,3), ref, 'Y and Z Response - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_yz_response.png');
end

% Forward velocity error + pitch (kept for the trade-study comparison
% against the thrust-vectoring design's own run of this same plot)
if show.velocity_error_pitch
    PlotVelocityErrorAndPitch(t, vel_err(:,1), rad2deg(state(:,5)), ...
                              'Velocity Error & Pitch - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_velocity_error_pitch.png');
end

if show.trajectory_3d
    PlotTrajectory3D(t, state, params, ref, '3D Trajectory - Body Tilt', ...
                     TrajOpts3D(show, params, state, state_still));
    figure(findobj('Type', 'figure', 'Name', '3D Trajectory - Body Tilt'));   % save the static view
    SaveCurrentFigure(fig_dir, 'bodytilt_trajectory_3d.png');
end

%% Root locus: attitude, x/y and z loops about hover, current gains marked,
%% with and without the motor lag (see plotting/PlotRootLocus.m)
if show.root_locus
    PlotRootLocus(params, ref, show.root_locus_tau, 'Root Locus - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_root_locus.png');
end

%% Transient response: rise time, max overshoot, 5% settling time,
%% damping ratio, time constant, max error -- all computed from this run
%% and the current gains (settle band / rise band from ref.settle_band /
%% ref.rise_band if set, else 5% and 10-90%)
TM = TransientMetrics(t, state(:,1:3), VE_hist, vcmd_hist, ref, 'Body Tilt');
if show.transient_response
    PlotTransientResponse(t, state(:,1:3), VE_hist, vcmd_hist, ref, TM, ...
                          'Transient Response - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_transient_response.png');
end
%% Attitude transient: phi/theta/psi vs. commanded attitude and p/q/r,
%% with peak |error|, settling time and RMS error labeled (reference = outer-loop tilt command)
if show.attitude_transient
    if isfield(ref, 'att_band'), att_band = ref.att_band; else, att_band = 0.05; end
    PlotAttitudeTransient(t, state(:,4:6), state(:,10:12), att_ref_hist, ...
                          'Attitude Transient Response - Body Tilt', att_band);
    SaveCurrentFigure(fig_dir, 'bodytilt_attitude_transient.png');
end
if show.transient_table
    PlotTransientTable(TM, 'Transient Metrics - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_transient_table.png');
end
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS
    if ~isfield(RUN_ALL, 'metrics'), RUN_ALL.metrics = {}; end
    RUN_ALL.metrics{end+1} = TM;   % collected for the 3-way table
end

%% Path error in wind: e(t) = r(t) - r_still(t), plus cross-track from the
%% straight start -> target line (see analysis/PathError.m)
PE = PathError(t, state(:,1:3), t_still, state_still(:,1:3), var0(1:3).', ...
               [ref.x, ref.y, ref.z], modes, params, 'Body Tilt');
if show.path_error
    PlotPathError(PE, var0(1:3).', [ref.x, ref.y, ref.z], 'Path Error in Wind - Body Tilt');
    SaveCurrentFigure(fig_dir, 'bodytilt_path_error.png');
end
if exist('RUN_ALL_DESIGNS', 'var') && RUN_ALL_DESIGNS
    if ~isfield(RUN_ALL, 'path'), RUN_ALL.path = {}; end
    RUN_ALL.path{end+1} = PE;   % collected for the 3-way path-error table
end

%% Summary
fprintf('=== BODY TILT (THRUST INPUT) ===\n');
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
fprintf('Final pitch: %.2f deg   Final roll: %.2f deg\n', ...
        rad2deg(state(end,5)), rad2deg(state(end,4)));
fprintf('\n');
PrintTransientTable(TM);
fprintf('\n');
PrintPathErrorTable(PE);
