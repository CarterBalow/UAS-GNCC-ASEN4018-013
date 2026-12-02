%% main_motorf_robust - Per-motor thrust over the mission, from a closed-loop
%% model with disturbances (instead of the open-loop inverse dynamics in
%% MissionMotorForces.m).
%%
%% Model:
%%   mission p,v(t) -> velocity command -> ClosedLoopController (body tilt,
%%   your existing cascade + gains from run_all_designs.m) -> mixer ->
%%   motor saturation + first-order lag -> nonlinear EOM with
%%   wind/gust drag and center-of-pressure moment -> noisy sensors -> back
%%   to the controller.
%%
%% Several cases are run back to back on the SAME mission so you can see
%% what each effect adds to the motor forces (e.g. ideal vs. wind+gusts vs.
%% wind+gusts+sensor noise). Wind, noise, ESKF and the cases are set in
%% guidance_navigation/mission_params.m; the rest in the SETTINGS block.
%%
%% Vehicle mass/inertia/arm length and the body-tilt gains (GB.*) are read
%% from the SETTINGS block of ../run_all_designs.m, so this stays in sync
%% with the rest of the project.
%%
%% Files in this folder:
%%   main_motorf_robust.m   - this script (settings, tables, plots)
%%   SimulateMission.m      - the mission simulation (shared with the G&N power sim)
%%   RobustClosedLoopEOM.m  - mission tracking + controller + mixer + motors + plant
%%   RobustQuadrotorEOM.m   - 12-state EOM with air-relative drag and CP moment
%%   DrydenGusts.m          - MIL-F-8785C Dryden turbulence, low altitude
%%   MissionReference.m     - mission position/velocity at time t
%%   PlotMotorfRobust.m     - figures
%%   ExportMissionTruth.m   - writes the ideal run as ../state estimation/mission_acceleration_attitude.csv
%%   PlotEskfInLoop.m       - estimation-error figures for the ESKF cases
%%   PlotMotorf3D.m         - 3-D flight path per ESKF case (SIM.plot_3d)
%%
%% ESKF cases (CASES.eskf = 'pvt' or 'rtk'): instead of the AR(1) noise, the
%% cascaded PID (ClosedLoopController) is fed the 16-state ESKF estimate
%% ('common/eskf16/' at the repo root, same math as Extended_Kalman_filter_quadrotor.m):
%%   true state -> synthetic ICM-42688-P IMU + MS5611 baro + F9P GPS
%%              -> ESKF (predict 250 Hz, baro 50 Hz, GPS 5 Hz) -> controller
%% Body rates to the controller are bias-corrected gyro through a first-order
%% low-pass (EK.gyro_lpf_hz), like the flight stack's gyro filter.
%% The filter is initialized from a 2 s pre-arm still window, then runs at the
%% sim rate. Its estimate is held over each RK4 step (as meas_noise =
%% x_hat - x_true), the same way the AR(1) noise cases are.
%% Outputs go to the repo's figures/4_mission_simulation/.

clc; clear; close all;
this_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(this_dir);                 % quadrotor_gnc 2
% Project folders on the path, EXCEPT _claude_tmp (same as the other mains)
p_ = strsplit(genpath(root_dir), pathsep);
p_ = p_(~cellfun(@isempty, p_) & cellfun(@isempty, strfind(p_, '_claude_tmp')));
addpath(strjoin(p_, pathsep));
addpath(fullfile(fileparts(fileparts(root_dir)), 'common', 'eskf16'));   % shared ESKF (repo common/)
q_ = strsplit(path, pathsep);
q_ = q_(~cellfun(@isempty, strfind(q_, '_claude_tmp')));
if ~isempty(q_), rmpath(q_{:}); end
rehash;
clear p_ q_

%% ============================ SETTINGS =================================

%% --- Vehicle + gains: from run_all_designs.m ---
S0 = LoadRunAllSettings(root_dir);
P  = S0.P;
GB = S0.GB;
if ~isfield(P, 'km')
    P.km = 0.0045;   % run_all_designs.m sets "km = ..." instead of "P.km = ..."
    warning('P.km not set in run_all_designs.m; using %.4g', P.km);
end

%% --- Motor + aerodynamics: shared common/vehicle_params.m (edit it there) ---
addpath(fullfile(fileparts(fileparts(root_dir)), 'common'));
V_ = vehicle_params();
P.f_max = V_.f_max;  % N, full-throttle thrust (EMAX ECO III 2807, AVIA 7035, 6S)
P.f_min = V_.f_min;  % N, motors can't push down
P.kT    = V_.kT;     % N/(rad/s)^2, fit of f = kT*Omega^2 to the thrust table
P.tau_m = V_.tau_m;  % s, motor+prop spin-up time constant (assumed)

AERO.use_run_all_drag = false;  % true: keep nu, mu from run_all_designs.m
AERO.rho  = V_.rho;  % kg/m^3, air density at ~1650 m (Boulder)
AERO.Cd   = V_.Cd;   % body drag coefficient (assumed, bluff frame)
AERO.area = V_.area; % m^2, frontal area (assumed -- measure from CAD)
P.r_cp    = V_.r_cp; % m, center of pressure rel. to CG, body FRD (drag x r_cp = moment)
clear V_
if ~AERO.use_run_all_drag
    P.nu = 0.5*AERO.rho*AERO.Cd*AERO.area;   % N/(m/s)^2
end

%% --- Test conditions: wind, sensor noise, ESKF, cases ---
% Defined once in guidance_navigation/mission_params.m (shared with the G&N
% power sim); edit them there. (root_dir is this script's parent folder, both
% here and inside LoadMotorfSettings.)
addpath(fullfile(fileparts(fileparts(root_dir)), 'guidance_navigation'), ...
        fullfile(fileparts(fileparts(root_dir)), 'guidance_navigation', 'gn'));
cfg   = mission_params();
W     = cfg.wind;    % mean wind + Dryden gusts (cases with wind = true)
NS    = cfg.noise;   % colored estimate noise   (cases with noise = true)
EK    = cfg.eskf;    % ESKF in the loop         (cases with eskf = 'pvt' / 'rtk')
CASES = cfg.cases;

%% --- Simulation ---
SIM.mission = 'gn';       % mission profile: straight from the G&N planner (guidance_navigation/
                          % mission_params + gn_build_mission), the same mission the G&N power
                          % sim flies (exact p, v, a; no file)
SIM.stop_after_landing = true;  % end 2 s after the planner's touchdown
SIM.dt    = cfg.psim.dt;      % s, fixed-step RK4 (250 Hz, like a flight controller)
SIM.t_end = cfg.psim.t_end;   % s, Inf = whole mission; shorten for quick tests
SIM.v_cap = cfg.ctrl.v_cap;   % m/s, velocity-command cap (mission_params)
SIM.acc_ff = cfg.ctrl.acc_ff; % mission acceleration fed forward (mission_params)
SIM.progress = cfg.ctrl.progress;   % reference waits for the vehicle (mission_params)
SIM.plot_case = numel(CASES);   % which case gets the detailed figures
                                % (ESKF cases also get PlotEskfInLoop figures)
SIM.save_png  = true;
SIM.plot_3d   = true;   % 3-D flight path, one figure per ESKF case: standalone + RTK (PlotMotorf3D.m)

%% =======================================================================

%% Mission profile -> reference position / velocity / acceleration (NED)
% One implementation, shared with tune_gains_robust.m: LoadMission.m
[M, t_mis_end] = LoadMission(SIM, this_dir, cfg);
fprintf('Mission: %s (%.1f s, ends at %.2f s)\n', SIM.mission, M.t(end), t_mis_end);

%% Controller reference struct: your GB gains in 'velocity' mode
ref0 = GB;
ref0.x_mode = 'velocity';  ref0.y_mode = 'velocity';  ref0.z_mode = 'velocity';
ref0.vx = 0;  ref0.vy = 0;  ref0.vz = 0;
ref0.x  = 0;  ref0.y  = 0;  ref0.z  = 0;
ref0.psi = 0;
ref0.u_max = SIM.v_cap;  ref0.v_max = SIM.v_cap;  ref0.w_max = SIM.v_cap;
ref0.acc_ff = SIM.acc_ff;
ref0.progress = SIM.progress;  ref0.speed_cap = SIM.v_cap;

%% Fly every case: SimulateMission.m (the same simulation the G&N power sim uses)
results = SimulateMission(P, ref0, M, t_mis_end, W, NS, EK, CASES, SIM);   % each case has its own results(c).t

% Truth file for the standalone ESKF analysis (state estimation/): the ideal case
% (no wind, noise or estimator) of this same mission, so every analysis uses one mission.
i_truth = find(~[CASES.wind] & ~[CASES.noise] & cellfun(@isempty, {CASES.eskf}), 1);
if isempty(i_truth), i_truth = 1; end
ExportMissionTruth(results(i_truth), fullfile(root_dir, 'state estimation', 'mission_acceleration_attitude.csv'));
hover_f = P.m*P.g/4;

%% Summary table
fprintf('\nHover thrust per motor mg/4 = %.3f N  (%.1f%% of f_max)\n\n', hover_f, 100*hover_f/P.f_max);
fprintf('%-24s %8s %8s %8s %8s %9s %9s %8s %9s %8s %9s %9s %7s\n', 'Case', 'f_peak', 'f_min', '%f_max', ...
        'sat %', 'max|df|', 'rms df', 'tilt', 'max xy e', 'max z e', 'max along', 'max xtrk', 'lag');
fprintf('%-24s %8s %8s %8s %8s %9s %9s %8s %9s %8s %9s %9s %7s\n', '', '[N]', '[N]', '', '[time]', '[N]', '[N]', ...
        '[deg]', '[m]', '[m]', '[m]', '[m]', '[s]');
for c = 1:numel(results)
    R = results(c);
    fprintf('%-24s %8.3f %8.3f %8.1f %8.2f %9.4f %9.4f %8.2f %9.3f %8.3f %9.3f %9.3f %7.3f\n', R.name, R.f_peak, ...
            R.f_min, R.pct_max, R.sat_pct, R.dF_max, R.dF_rms, R.tilt_max, R.herr_max, R.zerr_max, ...
            R.along_max, R.xtrack_max, R.lag_s);
end
fprintf('Acceleration feedforward: %s\n', mat2str(SIM.acc_ff));
fprintf('Progress-based reference: %s | speed limit %.2f m/s (whole vector)\n', mat2str(SIM.progress), SIM.v_cap);
fprintf('\nFlown envelope (requirements: speed <= 0.5 m/s per axis, altitude <= 2 m):\n');
for c = 1:numel(results)
    R = results(c);
    fprintf('  %-32s max speed %.3f m/s | max |vN|,|vE|,|vD| %.3f %.3f %.3f m/s | max altitude %.3f m | schedule slip %.1f s\n', ...
            R.name, R.speed_max, R.vaxis_max, R.alt_max, R.slip_s);
end

%% ESKF summary (cases with an estimator in the loop; t >= 5 s)
for c = 1:numel(results)
    E = results(c).eskf;
    if isempty(E), continue; end
    fprintf('\nESKF [%s] %s:\n', upper(E.mode), results(c).name);
    fprintf('  RMS pos err N/E/D  [m]  : %6.3f %6.3f %6.3f\n', E.rms_p);
    fprintf('  RMS vel err N/E/D  [m/s]: %6.3f %6.3f %6.3f\n', E.rms_v);
    fprintf('  RMS att err r/p/y  [deg]: %6.2f %6.2f %6.2f\n', E.rms_att);
    fprintf('  mean NEES = %.1f (ideal 16), mean NIS GPS pos/vel = %.2f / %.2f (ideal 3), baro = %.2f (ideal 1)\n', ...
            E.nees_mean, mean(E.nis_p, 'omitnan'), mean(E.nis_v, 'omitnan'), mean(E.nis_b, 'omitnan'));
    Es = E.err(results(c).t >= 5, :);
    fprintf('  max |altitude error| = %.3f m\n', max(abs(Es(:, 3))));
    fprintf('  max |error| (t >= 5 s): pos N/E/D %.3f %.3f %.3f m | vel N/E/D %.3f %.3f %.3f m/s | att %.2f %.2f %.2f deg\n', ...
            max(abs(Es(:, 1:3))), max(abs(Es(:, 4:6))), rad2deg(max(abs(Es(:, 7:9)))));
end
fprintf('\n(df = f_i minus the mean of the four motors at that instant;\n');
fprintf(' along = error along the mission direction, xtrk = across it, lag = mean time behind)\n');

%% Figures + CSV
fig_dir = fullfile(fileparts(fileparts(root_dir)), 'figures', '4_mission_simulation');   % repo figures/
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
PlotMotorfRobust(results, SIM.plot_case, P, M, fig_dir, SIM.save_png);
if SIM.plot_3d
    PlotMotorf3D(results, fullfile(fig_dir, 'flight_paths'), SIM.save_png);
end
for c = 1:numel(results)
    if ~isempty(results(c).eskf)
        PlotEskfInLoop(results(c), fullfile(fig_dir, 'eskf_in_loop'), SIM.save_png);
    end
end

Rp = results(SIM.plot_case);
csv_name = fullfile(fig_dir, 'motor_forces_robust.csv');
fid = fopen(csv_name, 'w');
fprintf(fid, 't_s,f1_N,f2_N,f3_N,f4_N,f1_cmd_N,f2_cmd_N,f3_cmd_N,f4_cmd_N,wind_N_mps,wind_E_mps,wind_D_mps\n');
fprintf(fid, '%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f\n', ...
        [Rp.t, Rp.Fa, Rp.Fcmd, Rp.wind].');
fclose(fid);
fprintf('Wrote %s\n', csv_name);
