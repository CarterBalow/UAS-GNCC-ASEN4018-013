function cfg = mission_params()
%MISSION_PARAMS  All mission inputs (local NED, SI units).
%   Flat cfg.* fields feed the planner and the Simulink model; grouped structs
%   (cfg.drone, cfg.wind, ...) feed the power simulation.

%% Run options (run_mission)
cfg.run.random_aoi      = true;      % random polygon AOI (false: aoiCorner/aoiSize rectangle)
cfg.run.random_aoi_size = [7; 7];    % m, [N; E] nominal random-AOI size (+/-10%)
cfg.run.min_lanes       = 3;         % redraw the random AOI until it plans this many lanes
cfg.run.area_m          = 30;        % m, test-area side for the random AOI
cfg.run.start_dist_m    = [10 20];   % m, [min max] home distance from the random AOI
cfg.run.simulink        = false;     % also fly the Simulink model
cfg.run.power           = false;      % also run the power simulation
cfg.run.marker          = true;      % also fly the marker scenario on the same AOI
cfg.run.noise_figs      = false;     % also plot sensor noise vs. filtered estimate
cfg.run.save_figs       = true;      % save PNGs
cfg.run.z_exag          = 4;         % 3D plot vertical exaggeration

%% Location and AOI
cfg.home       = [0; 0; 0];          % m, takeoff point
cfg.aoiCorner  = [6; 2];             % m, [N; E] rectangle corner
cfg.aoiSize    = [5; 5];             % m, [N; E] rectangle size
% cfg.aoiPoly  = [N1 N2 ...; E1 E2 ...];   % m, any simple polygon (overrides the rectangle)
cfg.aoiBuffer  = 0.5;                % m, grow the AOI across the lanes (rectangles skip it)
cfg.laneExtend = true;               % run lanes one turn radius past the boundary
% cfg.laneHeading = deg2rad(0);      % rad, fixed lane heading (default: auto)

%% Marker scenario (cfg.run.marker)
cfg.marker.hover_s = 10;             % s, hover above the marker
% cfg.marker.ne    = [8; 4];         % m, [N; E] fixed marker (default: random in the AOI)

%% Vehicle: shared definition in common/vehicle_params.m (edit it there, not here)
addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'common'));
V = vehicle_params();
cfg.mass = V.m;                      % kg, AUW (power sim interpolates Weight and Power.xlsx Sheet3, 1.5-3.4+ kg)
cfg.g    = V.g;                      % m/s^2
cfg.drone.Ix = V.Ix;                 % kg m^2
cfg.drone.Iy = V.Iy;                 % kg m^2
cfg.drone.Iz = V.Iz;                 % kg m^2
cfg.drone.d  = V.d;                  % m, arm length
cfg.drone.km = V.km;                 % m, yaw torque per unit thrust
cfg.drone.mu = V.mu;                 % N m/(rad/s)^2, rotational drag
cfg.motor.f_max = V.f_max;           % N, max thrust per motor
cfg.motor.f_min = V.f_min;           % N, min thrust per motor
cfg.motor.tau_m = V.tau_m;           % s, motor spin-up time constant
cfg.motor.kT    = V.kT;              % N/(rad/s)^2, thrust coefficient

%% Aerodynamics (from common/vehicle_params.m)
cfg.aero.rho  = V.rho;               % kg/m^3, air density (Boulder)
cfg.aero.Cd   = V.Cd;                % body drag coefficient
cfg.aero.area = V.area;              % m^2, frontal area
cfg.aero.r_cp = V.r_cp;              % m, center of pressure rel. to CG (body FRD)

%% Flight profile
cfg.altitude  = 1.5;                 % m AGL, search altitude
cfg.hMax      = 2;                   % m AGL, ceiling
cfg.vNom      = 0.45;                % m/s, planned speed
cfg.vMax      = 0.45;                % m/s, speed limit
cfg.landSpeed = 0.15;                % m/s
cfg.aNom      = 0.3;                 % m/s^2, planned acceleration
cfg.aMax      = 0.6;                 % m/s^2, acceleration limit
cfg.tiltMax   = deg2rad(10);         % rad, Simulink tilt limit

%% Camera (wide image axis across the lanes)
cfg.cameraCrossTrackFOV = 102;       % deg, across the lanes
cfg.cameraAlongTrackFOV = 67;        % deg, along the lanes
cfg.cameraLaneOverlap   = 0.20;      % fraction of the footprint shared by adjacent lanes

%% Guidance (Simulink)
cfg.kPos             = 0.8;          % position gain
cfg.kVel             = 2.5;          % velocity gain
cfg.wpTol            = 0.08;         % m, waypoint reached
cfg.homeTol          = 0.05;         % m, home reached
cfg.arrivalSpeed     = 0.04;         % m/s, counts as stopped
cfg.lookahead        = 0.5;          % m
cfg.transitionRadius = 0.08;         % m

%% Timing
cfg.ctrlTs   = 0.02;                 % s, controller step
cfg.navTs    = 0.02;                 % s, navigation step
cfg.animTs   = 0.1;                  % s, animation step
cfg.stopTime = 600;                  % s, Simulink stop time

%% Controller (closed-loop mission sim: G&N power sim and D&C motorf_robust)
% Both fly D&C's body-tilt controller (dynamics_control/quadrotor_gnc_2/control/
% ClosedLoopController.m) with D&C's tuned gains, read from the GB block of
% dynamics_control/quadrotor_gnc_2/run_all_designs.m. Retune there.
cfg.ctrl.v_cap   = 0.5;              % m/s, limit on the commanded speed (whole velocity vector)
cfg.ctrl.progress = true;            % reference waits for the vehicle when it falls behind (no catch-up
                                     % above the planned speed, so vNom can be set up to v_cap); false =
                                     % reference runs on the clock (the original D&C behavior)
cfg.ctrl.acc_ff  = true;             % feed the mission acceleration forward

%% Power and battery
cfg.power.xlsx = fullfile(fileparts(mfilename('fullpath')), 'power', 'Weight and Power.xlsx');
cfg.power.avionics_W = 27.5;          % W, avionics draw (UAS-VSYS-9.2 supply; replaces the sheet's 20 W)
cfg.battery.capacity_mAh = 15000;    % mAh, rated capacity
cfg.battery.cells        = 6;        % series cells (6S)
cfg.battery.V_cell       = 3.7;      % V, nominal per cell (constant-voltage model)
cfg.battery.usable       = 0.8;      % fraction usable before the reserve

%% Test conditions for the closed-loop mission sim (G&N power sim and D&C motorf_robust)
% Defined only here; D&C's main_motorf_robust.m reads them from this file.

% Wind (cases with wind = true): mean wind + MIL-F-8785C Dryden gusts
cfg.wind.speed  = 3;                 % m/s, mean wind
cfg.wind.to_deg = 90;                % deg, direction blown toward (90 = east)
cfg.wind.W20    = 5;                 % m/s, Dryden intensity (7.7 light, 15 moderate)
cfg.wind.h      = cfg.altitude;      % m AGL, altitude for the Dryden scales
cfg.wind.seed   = 1;

% Sensor / estimate noise (cases with noise = true): first-order colored noise on
% the state the controller sees; 1-sigma value and correlation time per channel
cfg.noise.pos  = 0.05;          cfg.noise.tau_pos  = 0.5;    % m,     s
cfg.noise.att  = deg2rad(0.3);  cfg.noise.tau_att  = 0.1;    % rad,   s
cfg.noise.vel  = 0.05;          cfg.noise.tau_vel  = 0.2;    % m/s,   s
cfg.noise.rate = deg2rad(0.5);  cfg.noise.tau_rate = 0.01;   % rad/s, s
cfg.noise.seed = 2;

%% ESKF in the loop (cases with eskf = 'pvt' or 'rtk'); sensor specs in eskf16_specs.m
cfg.eskf.board       = 'pixhawk6c';
cfg.eskf.t_prearm    = 2.0;                          % s, still time before takeoff
cfg.eskf.gps_dt      = 0.2;                          % s, GPS period (5 Hz)
cfg.eskf.baro_dt     = 0.02;                         % s, baro period (50 Hz)
cfg.eskf.use_baro    = true;                         % false: GPS-only height
cfg.eskf.gyro_lpf_hz = 30;                           % Hz, gyro low-pass to the controller
cfg.eskf.yaw0_err    = deg2rad(5);                   % rad, initial heading error
cfg.eskf.bg0         = deg2rad([0.15; -0.10; 0.20]); % rad/s, true gyro bias
cfg.eskf.ba0         = [0.05; -0.03; 0.08];          % m/s^2, true accel bias
cfg.eskf.seed        = 3;

%% Cases (all fly the same mission, gusts and noise)
%   eskf '': controller sees the true state (+ colored noise if noise = true)
%   eskf 'pvt' / 'rtk': controller sees the ESKF estimate, GPS standalone / RTK
cfg.cases = struct( ...
  'name',  {'Ideal', 'Wind + gusts', 'Wind + gusts + noise', 'Wind + gusts + ESKF (GPS)', 'Wind + gusts + ESKF (RTK)'}, ...
  'wind',  {false,   true,           true,                   true,                        true}, ...
  'noise', {false,   false,          true,                   false,                       false}, ...
  'eskf',  {'',      '',             '',                     'pvt',                       'rtk'});

cfg.psim.dt        = 0.004;          % s, RK4 step (250 Hz)
cfg.psim.t_end     = Inf;            % s, Inf: whole mission
cfg.psim.plot_case = 5;              % case shown in the detailed figures (RTK)

%% Derived
cfg.cameraFootprintWidth  = 2*cfg.altitude*tand(cfg.cameraCrossTrackFOV/2);   % m, across the lanes
cfg.cameraFootprintLength = 2*cfg.altitude*tand(cfg.cameraAlongTrackFOV/2);   % m, along the lanes
cfg.laneSpacing = cfg.cameraFootprintWidth*(1 - cfg.cameraLaneOverlap);      % m
cfg.laneExt = cfg.laneExtend*cfg.vNom^2/cfg.aNom;                            % m, turn radius

assert(cfg.altitude > 0 && cfg.altitude <= cfg.hMax);
assert(cfg.vNom > 0 && cfg.vNom <= cfg.vMax);
assert(cfg.landSpeed > 0 && cfg.landSpeed <= cfg.vMax);
assert(all(cfg.aoiSize > 0) && cfg.laneSpacing > 0);
assert(abs(cfg.navTs/cfg.ctrlTs - round(cfg.navTs/cfg.ctrlTs)) < 1e-9);
end
