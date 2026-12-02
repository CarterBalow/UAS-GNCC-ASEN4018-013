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
cfg.mass = V.m;                      % kg, AUW (must be a row of Weight and Power.xlsx Sheet3)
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

%% Outer loop (power sim): position -> velocity PI, per axis
% Interim gains from pole placement. Vertical gains chosen to stay stable with the motor lag.
cfg.ctrl.kpx_pos = 0.9525;
cfg.ctrl.kpu = 1.7295;
cfg.ctrl.kiu = 0.23876;
cfg.ctrl.kpy_pos = 0.9525;
cfg.ctrl.kpv = 1.7295;
cfg.ctrl.kiv = 0.23876;
cfg.ctrl.kpz_pos = 4.441;
cfg.ctrl.kpw = 9.992;
cfg.ctrl.kiw = 2.064;
cfg.ctrl.v_cap   = 1.0;              % m/s, velocity command limit
cfg.ctrl.acc_ff  = true;             % feed the mission acceleration forward

%% Inner loop (power sim): roll/pitch PID by pole placement with the motor lag
% tau*I*s^4 + I*s^3 + kd*s^2 + kp*s + ki = 0, so the poles must sum to -1/tau_m.
cfg.att.poles = [-7+7i, -7-7i, -7, -4];   % rad/s
assert(abs(real(sum(cfg.att.poles)) + 1/cfg.motor.tau_m) < 1e-6, ...
       'cfg.att.poles must sum to -1/tau_m = %.1f', -1/cfg.motor.tau_m);
c_att = real(poly(cfg.att.poles));
g_r = cfg.motor.tau_m*cfg.drone.Ix*c_att(3:5);
g_p = cfg.motor.tau_m*cfg.drone.Iy*c_att(3:5);
cfg.att.kd_roll  = g_r(1);
cfg.att.kp_roll  = g_r(2);
cfg.att.ki_roll  = g_r(3);
cfg.att.kd_pitch = g_p(1);
cfg.att.kp_pitch = g_p(2);
cfg.att.ki_pitch = g_p(3);
cfg.att.Tpsi     = [0.5 0.2];        % s, yaw-hold time constants
cfg.att.tilt_lim = deg2rad(30);      % rad, tilt command limit

%% Power and battery
cfg.power.xlsx = fullfile(fileparts(mfilename('fullpath')), 'power', 'Weight and Power.xlsx');
cfg.battery.capacity_mAh = 15000;    % mAh, rated capacity
cfg.battery.cells        = 6;        % series cells (6S)
cfg.battery.V_cell       = 3.7;      % V, nominal per cell (constant-voltage model)
cfg.battery.usable       = 0.8;      % fraction usable before the reserve

%% Wind (cases with wind = true)
cfg.wind.speed  = 1;                 % m/s, mean wind
cfg.wind.to_deg = 90;                % deg, direction blown toward (90 = east)
cfg.wind.W20    = 5;                 % m/s, Dryden intensity (7.7 light, 15 moderate)
cfg.wind.seed   = 1;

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

%% Power sim cases (eskf '': controller sees the true state)
cfg.cases = struct( ...
  'name', {'Ideal', 'Wind + gusts', 'Wind + gusts + ESKF (GPS)', 'Wind + gusts + ESKF (RTK)'}, ...
  'wind', {false,   true,           true,                        true}, ...
  'eskf', {'',      '',             'pvt',                       'rtk'});

cfg.psim.dt        = 0.004;          % s, RK4 step (250 Hz)
cfg.psim.t_end     = Inf;            % s, Inf: whole mission
cfg.psim.plot_case = 4;              % case shown in the detailed figures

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
