%% run_all_designs - Run all three designs on the SAME case, back to back,
%% and keep every figure open:
%%   1) Body tilt (thrust input)       -> main_quadrotor_sim.m
%%   2) Thrust vec, COMMON tilt        -> main_quadrotor_sim_thrustvec_common.m
%%   3) Thrust vec, SEPARATE tilt      -> main_quadrotor_sim_thrustvec_separate.m
%%
%% Everything you'd tune lives in the SETTINGS block below and is applied
%% to all three designs (gains are set per design: GB body tilt, GT thrust vec) -- the targets/gains inside the individual main
%% files are ignored when run from here (they're only used when you run a
%% main on its own). Every figure title says which design it belongs to;
%% PNGs are saved to figures/ with bodytilt_ / thrustvec_common_ /
%% thrustvec_separate_ prefixes.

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

%% ============================ SETTINGS =================================

%% --- Vehicle + environment ---
% Shared vehicle definition: common/vehicle_params.m (edit it there, not here).
% (this_dir is this folder both here and inside LoadRunAllSettings.)
addpath(fullfile(fileparts(fileparts(this_dir)), 'common'));
V_ = vehicle_params();
P.g  = V_.g;
P.m  = V_.m;
P.Ix = V_.Ix;
P.Iy = V_.Iy;
P.Iz = V_.Iz;
P.I  = diag([P.Ix; P.Iy; P.Iz]);
P.d  = V_.d;                % arm length (m)
P.km = V_.km;               % motor torque constant
P.nu = V_.nu;               % 1/2*rho*Cd*A
P.mu = V_.mu;               % rotational drag
P.f_max = V_.f_max;         % N, per-motor thrust limit
clear V_
P.tilt_max = deg2rad(30);   % prop tilt limit, both axes (thrust vec only)

%% --- Targets ---
% Each axis: 'position' -> fly to R.x / R.y / R.z (m)
%            'velocity' -> hold R.vx / R.vy / R.vz (m/s, inertial),
%                          capped at u_max / v_max / w_max
% NED: z is DOWN, so 3 m up is R.z = -3, climbing at 0.5 m/s is R.vz = -0.5.
mode = 'position';
R.x_mode = mode;   R.x = 1.5;    R.vx = 0;
R.y_mode = mode;   R.y = 1.5;   R.vy = 0;
R.z_mode = mode;   R.z = -1.5;  R.vz = 0;   % NED: -2 = 2 m UP (RFP max 2 m AGL)
R.psi    = 0;            % heading hold (rad)

%% --- Outer-loop gains (position -> v_cmd -> PI velocity loop) ---
% Last gain update: 2026-11-05 14:11, tune_gains_robust.m (wind+gusts+noise+motor lag)
% Gains below: pole placement from design_gains.m (2026-10-15) -- re-run it
% if the inner-loop poles or specs change.
% Set separately for each design. Thrust-vec gains are used by BOTH the
% common-tilt and separate-tilt designs.
% Rule of thumb: k_pos < 2*g*tan(30 deg)/v_max ~ 11.3/v_max, or the
% vehicle hits its tilt limit while braking and overshoots.

% ---- BODY TILT (thrust input) ----
GB.u_max   = .5;        % x speed cap (m/s) -- RFP test limit 0.5 m/s
GB.kpx_pos = 0.9793;        % x position -> velocity command gain (1/s)
GB.kpu = 2.306;  GB.kiu = 0.3097; % x velocity-loop PI gains
GB.v_max   = .5;        % y
GB.kpy_pos = 0.9793;
GB.kpv = 2.306;  GB.kiv = 0.3097;
GB.w_max   = .5;        % z
GB.kpz_pos = 0.8304;
GB.kpw = 1.275;  GB.kiw = 0.007822;
% roll/pitch attitude PID (inner loop, body tilt only; same for roll and pitch)
GB.kp_att = 1.479;
GB.kd_att = 0.2043;
GB.ki_att = 1.411;

% ---- THRUST VEC (common + separate tilt) ----
GT.u_max   = 0.5;        % x speed cap (m/s) -- RFP test limit 0.5 m/s
GT.kpx_pos = 0.612;        % x position -> velocity command gain (1/s)
GT.kpu = 1.343;  GT.kiu = 0.04702; % x velocity-loop PI gains
GT.v_max   = 0.5;        % y
GT.kpy_pos = 0.612;
GT.kpv = 1.343;  GT.kiv = 0.04702;
GT.w_max   = .5;        % z
GT.kpz_pos = 21.13;
GT.kpw = 50;  GT.kiw = 50;

%% --- Wind (all three designs) ---
% Same model as motorf_robust/: drag acts on the AIR-RELATIVE velocity
%   V_rel^B = V^B - Q_{B/E} W^E,   F_aero = -nu V_rel .* |V_rel|
% at a center of pressure r_cp (moment r_cp x F_aero), with
% W^E = mean wind + Dryden gusts (motorf_robust/DrydenGusts.m).
% Each design is also flown in still air; the path error is the wind run
% minus that still-air run (analysis/PathError.m).
WIND.on     = true;     % false = still air (runs exactly as before)
WIND.speed  = 3;        % m/s, mean wind speed
WIND.to_deg = 90;       % deg, heading the wind blows TOWARD (0 = +x North, 90 = +y East)
WIND.gusts  = true;     % add Dryden turbulence on top of the mean wind
WIND.W20    = 5;        % m/s, Dryden intensity (wind at 20 ft):
                        %   ~7.7 light, ~15 moderate, ~23 severe (MIL-F-8785C)
WIND.h      = 2;        % m, altitude AGL for the gust length scales
WIND.seed   = 1;        % random seed (same gusts every run / every design)
WIND.dt     = 0.01;     % s, gust sample time (interpolated inside ode45)
WIND.r_cp   = [0; 0; -0.02];   % m, CP rel. to CG, body FRD (ASSUMED, as in motorf_robust)

%% --- Transient-metric definitions (used by TransientMetrics) ---
R.settle_band = 0.05;        % settling band: +/-5% of the step
R.rise_band   = [0.1 0.9];   % rise time measured 10% -> 90%
R.att_band    = 0.05;        % attitude/rate settling band: +/-5% of peak |error|

%% --- Which plots to show ---
% Design switches: false hides ALL of that design's plots. The design
% still runs and still goes into the comparison table.
PLOT.bodytilt           = true;
PLOT.thrustvec_common   = false;
PLOT.thrustvec_separate = false;
% Plot-type switches, applied to every design switched on above
PLOT.all_states           = true;
PLOT.motor_forces         = true;
PLOT.tracking_error       = true;
PLOT.velocity_tracking    = true;
PLOT.yz_response          = true;
PLOT.propeller_tilt       = true;   % thrust vec designs only
PLOT.velocity_error_pitch = true;
PLOT.transient_response   = true;
PLOT.attitude_transient   = true;   % phi/theta/psi + p/q/r transient response
PLOT.transient_table      = true;
PLOT.trajectory_3d        = true;   % 3D flight path with the vehicle drawn
PLOT.path_error           = true;   % path error in wind vs. still-air path
PLOT.animate_3d           = false;  % also play a 3D animation (takes real time)
PLOT.animation_speed      = 2;      % animation speed, x real time
PLOT.comparison_table     = true;   % 3-way transient table at the end
PLOT.root_locus           = true;   % root loci of attitude / x-y / z loops (body tilt)
PLOT.root_locus_tau       = 0.04;   % s, motor lag for the overlay (0 = no-lag only)
% PNGs are only saved for plots that are drawn; the CSV is always written.

%% --- Simulation time ---
tspan = [0, 20];         % (s)

%% --- Starting state (same for all three designs) ---
% [xE yE zE  phi theta psi  uB vB wB  p q r]  -- m, rad, m/s, rad/s
% All zeros = hover at the origin. Example perturbation:
%   x0(4) = deg2rad(5);  x0(11) = 0.1;   % 5 deg roll, 0.1 rad/s pitch rate
x0 = zeros(12,1);

%% =======================================================================

%% Wind time series (mean + gusts), shared by all three designs
if WIND.on
    tw = (tspan(1):WIND.dt:tspan(2) + WIND.dt).';
    chi = deg2rad(WIND.to_deg);
    Ww = repmat(WIND.speed*[cos(chi), sin(chi), 0], numel(tw), 1);
    if WIND.gusts
        Wg = WIND;  Wg.V = WIND.speed;   % airspeed through the turbulence
        [gust, ginfo] = DrydenGusts(tw, Wg);
        Ww = Ww + gust;
        fprintf('Wind: %.1f m/s toward %g deg + Dryden gusts (sigma_u = %.2f, sigma_w = %.2f m/s)\n\n', ...
                WIND.speed, WIND.to_deg, ginfo.sigma_u, ginfo.sigma_w);
    else
        fprintf('Wind: %.1f m/s toward %g deg, no gusts\n\n', WIND.speed, WIND.to_deg);
    end
    P.wind = struct('t', tw, 'W', Ww);
    P.r_cp = WIND.r_cp;
    clear tw chi Ww Wg gust ginfo
else
    fprintf('Wind: off (still air)\n\n');
end

% Hand the settings to the three mains
RUN_ALL.params = P;
RUN_ALL.ref    = R;
RUN_ALL.ref_bodytilt  = MergeFields(R, GB);   % targets + body-tilt gains
RUN_ALL.ref_thrustvec = MergeFields(R, GT);   % targets + thrust-vec gains
RUN_ALL.tspan  = tspan;
RUN_ALL.x0     = x0;
RUN_ALL.plot   = PLOT;
RUN_ALL_DESIGNS = true;

main_quadrotor_sim;
fprintf('\n');
main_quadrotor_sim_thrustvec_common;
fprintf('\n');
main_quadrotor_sim_thrustvec_separate;

%% 3-way transient comparison (time constants, damping ratios, max errors)
this_dir = fileparts(mfilename('fullpath'));
fig_dir  = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'comparison');   % repo figures/
fprintf('\n================ TRANSIENT COMPARISON (all designs) ================\n');
PrintTransientTable(RUN_ALL.metrics);
if RUN_ALL.plot.comparison_table   % (PLOT itself is cleared by the mains)
    PlotTransientTable(RUN_ALL.metrics, 'Transient Metrics - All Designs');
    SaveCurrentFigure(fig_dir, 'all_designs_transient_table.png');
end
WriteTransientCSV(RUN_ALL.metrics, fullfile(fig_dir, 'transient_metrics.csv'));

%% 3-way path-error comparison (wind run vs. each design's still-air path)
fprintf('\n================ PATH ERROR IN WIND (all designs) ================\n');
PrintPathErrorTable(RUN_ALL.path, fullfile(fig_dir, 'path_error.csv'));

clear RUN_ALL_DESIGNS RUN_ALL

