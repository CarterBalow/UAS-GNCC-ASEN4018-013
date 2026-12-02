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
%% wind+gusts+sensor noise). Edit everything in the SETTINGS block.
%%
%% Vehicle mass/inertia/arm length and the body-tilt gains (GB.*) are read
%% from the SETTINGS block of ../run_all_designs.m, so this stays in sync
%% with the rest of the project.
%%
%% Files in this folder:
%%   main_motorf_robust.m   - this script (settings, sim loop, metrics, plots)
%%   RobustClosedLoopEOM.m  - mission tracking + controller + mixer + motors + plant
%%   RobustQuadrotorEOM.m   - 12-state EOM with air-relative drag and CP moment
%%   DrydenGusts.m          - MIL-F-8785C Dryden turbulence, low altitude
%%   MissionReference.m     - mission position/velocity at time t
%%   PlotMotorfRobust.m     - figures
%%   mission_vel_acc.xlsx   - older mission profile (SIM.mission = 'vel_acc'); the current
%%                            one is ../state estimation/mission_acceleration_attitude.csv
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
%% Outputs go to motorf_robust/figures/.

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

%% --- Motor: EMAX ECO III (E3) 2807 1300KV, AVIA 7035 3-blade, 6S ---
P.f_max = 22.4;      % N, full-throttle thrust (2290 g)
P.f_min = 0;         % N, motors can't push down
P.kT    = 3.27e-6;   % N/(rad/s)^2, fit of f = kT*Omega^2 to the thrust table
P.tau_m = 0.04;      % s, motor+prop spin-up time constant (ASSUMED, 7" prop)

%% --- Aerodynamics ---
AERO.use_run_all_drag = false;  % true: keep nu, mu from run_all_designs.m
AERO.rho  = 1.03;    % kg/m^3, air density at ~1650 m (Boulder)
AERO.Cd   = 1.0;     % body drag coefficient (ASSUMED, bluff frame)
AERO.area = 0.04;    % m^2, frontal area (ASSUMED -- measure from CAD)
P.r_cp    = [0; 0; -0.02];   % m, center of pressure rel. to CG, body FRD
                             % (ASSUMED: 2 cm above CG; drag x r_cp = moment)
if ~AERO.use_run_all_drag
    P.nu = 0.5*AERO.rho*AERO.Cd*AERO.area;   % N/(m/s)^2
end

%% --- Wind (applies to cases with wind = true) ---
W.speed  = 3;        % m/s, mean wind speed
W.to_deg = 90;       % deg, heading the wind blows TOWARD (90 = blowing east)
W.W20    = 5;        % m/s, Dryden intensity parameter (wind at 20 ft):
                     %   ~7.7 light, ~15 moderate, ~23 severe (MIL-F-8785C)
W.h      = 1;        % m, flight altitude AGL (mission height)
W.seed   = 1;        % random seed (repeatable gusts)

%% --- Sensor / estimate noise (applies to cases with noise = true) ---
% Each channel is first-order colored noise: 1-sigma value, plus a
% correlation time ~ 1/bandwidth of that signal coming out of the
% estimator/filters (white 250 Hz noise on position would be unrealistic
% and would be amplified straight into thrust by the z gains).
NS.pos  = 0.05;          NS.tau_pos  = 0.5;    % m,     s  (position estimate)
NS.att  = deg2rad(0.3);  NS.tau_att  = 0.1;    % rad,   s  (attitude estimate)
NS.vel  = 0.05;          NS.tau_vel  = 0.2;    % m/s,   s  (velocity estimate)
NS.rate = deg2rad(0.5);  NS.tau_rate = 0.01;   % rad/s, s  (gyro after ~16 Hz LPF)
NS.seed = 2;

%% --- ESKF in the loop (applies to cases with eskf = 'pvt' or 'rtk') ---
EK.board    = 'pixhawk6c';      % sensor specs: eskf16_specs(board, gps_mode)
EK.t_prearm = 2.0;               % s, still window on the ground before t = 0
EK.gps_dt   = 0.2;               % s, GPS at 5 Hz (F9P helical: <= 7 Hz multi-GNSS)
EK.baro_dt  = 0.02;              % s, baro at 50 Hz (MS5611, OSR 4096)
EK.use_baro = true;              % false = GPS-only height (old 15-state behaviour)
EK.gyro_lpf_hz = 30;             % Hz, low-pass on the rates sent to the controller
EK.yaw0_err = deg2rad(5);        % rad, initial heading error (no magnetometer)
EK.bg0 = deg2rad([0.15; -0.10; 0.20]);   % rad/s, true gyro bias at t = 0
EK.ba0 = [0.05; -0.03; 0.08];            % m/s^2, true accel bias at t = 0
EK.seed = 3;

%% --- Cases to run (same mission, same gusts, same noise) ---
%   eskf: '' = controller sees truth (+ AR noise if noise = true)
%         'pvt' / 'rtk' = controller sees the ESKF estimate, GPS in that mode
CASES = struct( ...
  'name',  {'Ideal',  'Wind + gusts', 'Wind + gusts + noise', 'Wind + gusts + ESKF (GPS only)', 'Wind + gusts + ESKF (RTK)'}, ...
  'wind',  {false,    true,           true,                   true,                             true}, ...
  'noise', {false,    false,          true,                   false,                            false}, ...
  'eskf',  {'',       '',             '',                     'pvt',                            'rtk'});

%% --- Simulation ---
SIM.mission = 'acc_att';  % mission profile:
                          %  'acc_att' = ../state estimation/mission_acceleration_attitude.csv
                          %              (current; same file the ESKF script uses)
                          %  'vel_acc' = mission_vel_acc.xlsx (older 139 s profile)
SIM.stop_after_landing = true;  % acc_att: end 2 s after touchdown (the file
                                % keeps going ~77 s on the ground)
SIM.dt    = 0.004;   % s, fixed-step RK4 (250 Hz, like a flight controller)
SIM.t_end = Inf;     % s, Inf = whole mission; shorten for quick tests
SIM.v_cap = .5;     % m/s, velocity-command cap (mission is 0.5 m/s; the
                     % extra room lets the position loop correct drift)
SIM.acc_ff = true;   % feed the mission acceleration forward into the tilt /
                     % thrust commands (false = pure feedback, lags the path)
SIM.plot_case = numel(CASES);   % which case gets the detailed figures
                                % (ESKF cases also get PlotEskfInLoop figures)
SIM.save_png  = true;
SIM.plot_3d   = true;   % 3-D flight path, one figure per ESKF case: standalone + RTK (PlotMotorf3D.m)

%% =======================================================================

%% Mission profile -> reference position / velocity / acceleration (NED)
M.stage_names = {'takeoff', 'transit', 'search', 'return', 'landing'};
switch SIM.mission
    case 'acc_att'
        % t, a_N, a_E, a_D (m/s^2), roll, pitch, yaw (deg) at 100 Hz. Velocity and
        % position by zero-order-hold integration of a^N -- identical to the
        % truth in Extended_Kalman_filter_quadrotor.m. The file leaves ~0.026
        % m/s of descent at touchdown, so the vehicle is stopped at ground
        % contact. (The attitude columns aren't needed: the controller makes
        % its own attitude commands.)
        mis_file = fullfile(root_dir, 'state estimation', 'mission_acceleration_attitude.csv');
        D_ = dlmread(mis_file, ',', 1, 0);
        M.t = D_(:,1);  A_ = D_(:,2:4);  n_ = numel(M.t);  dtm = M.t(2) - M.t(1);
        V_ = zeros(n_,3);  P_ = zeros(n_,3);
        airborne = false;  landed = false;  M.t_touch = NaN;
        for k = 1:n_-1
            if landed, A_(k,:) = 0; end
            V_(k+1,:) = V_(k,:) + A_(k,:)*dtm;
            P_(k+1,:) = P_(k,:) + V_(k,:)*dtm + 0.5*A_(k,:)*dtm^2;
            if P_(k+1,3) < -0.05, airborne = true; end
            if airborne && ~landed && P_(k+1,3) >= 0          % touchdown
                A_(k,:)   = -V_(k,:)/dtm;
                V_(k+1,:) = 0;
                P_(k+1,:) = P_(k,:) + 0.5*V_(k,:)*dtm;
                landed = true;  M.t_touch = M.t(k+1);
            end
        end
        if landed, A_(end,:) = 0; end
        M.vel = V_;  M.acc = A_;  M.pos = P_;  M.stage = zeros(n_,1);
        t_mis_end = M.t(end);
        if landed && SIM.stop_after_landing, t_mis_end = M.t_touch; end
        fprintf('Mission: %s (%.1f s, touchdown at %.2f s)\n', mis_file, M.t(end), M.t_touch);
        clear D_ A_ V_ P_ n_
    case 'vel_acc'
        mis_xlsx = fullfile(this_dir, 'mission_vel_acc.xlsx');
        mis_csv  = fullfile(this_dir, 'mission_vel_acc.csv');
        if exist(mis_xlsx, 'file') && ~exist('OCTAVE_VERSION', 'builtin')
            T = readtable(mis_xlsx, 'Sheet', 'data');
            mis = [T.t_s, T.vx_N_mps, T.vy_E_mps, T.vz_D_mps, T.ax_N_mps2, T.ay_E_mps2, T.az_D_mps2];
            [~, stage_id] = ismember(T.stage, M.stage_names);
            mis = [mis, stage_id];
        else
            mis = dlmread(mis_csv, ',', 1, 0);   % t, vx, vy, vz, ax, ay, az, stage_id
        end
        M.t     = mis(:,1);
        M.vel   = mis(:,2:4);
        M.acc   = mis(:,5:7);
        M.stage = mis(:,8);
        M.pos   = [zeros(1,3); cumsum(0.5*(M.vel(1:end-1,:) + M.vel(2:end,:)).*diff(M.t))];
        t_mis_end = M.t(end);
        fprintf('Mission: %s (%.1f s)\n', mis_xlsx, M.t(end));
    otherwise
        error('SIM.mission must be ''acc_att'' or ''vel_acc''');
end

t_end = min(SIM.t_end, t_mis_end + 2);           % +2 s to settle after landing
t  = (0:SIM.dt:t_end).';
Nt = numel(t);

%% Controller reference struct: your GB gains in 'velocity' mode
ref0 = GB;
ref0.x_mode = 'velocity';  ref0.y_mode = 'velocity';  ref0.z_mode = 'velocity';
ref0.vx = 0;  ref0.vy = 0;  ref0.vz = 0;
ref0.x  = 0;  ref0.y  = 0;  ref0.z  = 0;
ref0.psi = 0;
ref0.u_max = SIM.v_cap;  ref0.v_max = SIM.v_cap;  ref0.w_max = SIM.v_cap;
ref0.acc_ff = SIM.acc_ff;

%% Disturbance time series (shared by all cases that use them)
W.V = W.speed;
[gust, ginfo] = DrydenGusts(t, W);
chi = deg2rad(W.to_deg);
wind_mean = W.speed*[cos(chi), sin(chi), 0];
wind_all  = wind_mean + gust;

randn('seed', NS.seed);  try, rng(NS.seed); catch, end
sig12 = [NS.pos*[1 1 1], NS.att*[1 1 1], NS.vel*[1 1 1], NS.rate*[1 1 1]];
tau12 = [NS.tau_pos*[1 1 1], NS.tau_att*[1 1 1], NS.tau_vel*[1 1 1], NS.tau_rate*[1 1 1]];
a12   = exp(-SIM.dt./tau12);                    % AR(1): n_k = a n_{k-1} + sqrt(1-a^2) sigma e_k
e     = randn(Nt, 12);
noise_all = zeros(Nt, 12);
noise_all(1,:) = sig12.*e(1,:);
for k = 2:Nt
    noise_all(k,:) = a12.*noise_all(k-1,:) + sqrt(1 - a12.^2).*sig12.*e(k,:);
end

fprintf('Dryden gusts: sigma_u = %.2f, sigma_w = %.2f m/s, L_u = %.1f m, L_w = %.1f m\n', ...
        ginfo.sigma_u, ginfo.sigma_w, ginfo.L_u, ginfo.L_w);
fprintf('Drag nu = %.4g N/(m/s)^2, motor tau = %.3f s, f_max = %.1f N\n\n', ...
        P.nu, P.tau_m, P.f_max);

%% Run every case
hover_f = P.m*P.g/4;
results = struct([]);
for c = 1:numel(CASES)
    C = CASES(c);
    fprintf('Running case %d/%d: %s ... ', c, numel(CASES), C.name);  tic;

    wind  = zeros(Nt, 3);  if C.wind,  wind  = wind_all;  end
    noise = zeros(Nt, 12); if C.noise, noise = noise_all; end

    % Start in hover at the first mission point, motors at hover thrust
    x = zeros(27, 1);
    x(1:3)   = M.pos(1,:).';
    x(24:27) = hover_f;

    X  = zeros(Nt, 27);
    Fa = zeros(Nt, 4);  Fcmd = zeros(Nt, 4);
    Pref = zeros(Nt, 3);  Vref = zeros(Nt, 3);  Gc_h = zeros(Nt, 3);

    use_eskf = ~isempty(C.eskf);
    if use_eskf
        % ---- Sensor noise + biases for this run (own seed: repeatable) ----
        Sx = eskf16_specs(EK.board, C.eskf);
        gN = [0; 0; P.g];                       % same g as the plant
        randn('seed', EK.seed);  try, rng(EK.seed); catch, end
        sg = Sx.sigma_g/sqrt(SIM.dt);  sa = Sx.sigma_a/sqrt(SIM.dt);
        bg_t = cumsum([EK.bg0, Sx.sigma_bg*sqrt(SIM.dt)*randn(3, Nt-1)], 2);
        ba_t = cumsum([EK.ba0, Sx.sigma_ba*sqrt(SIM.dt)*randn(3, Nt-1)], 2);
        bb_t = cumsum([0,      Sx.sigma_bb*sqrt(SIM.dt)*randn(1, Nt-1)], 2);   % baro zeroed at arm
        n_g  = randn(3, Nt);  n_a = randn(3, Nt);
        n_gp = Sx.sigma_gps_p.*randn(3, Nt);  n_gv = Sx.sigma_gps_v.*randn(3, Nt);
        n_b  = Sx.sigma_baro*randn(1, Nt);
        gps_every  = round(EK.gps_dt/SIM.dt);
        baro_every = round(EK.baro_dt/SIM.dt);
        a_lpf = SIM.dt/(SIM.dt + 1/(2*pi*EK.gyro_lpf_hz));   % first-order LPF gain

        % ---- Pre-arm still window: level, at rest at the start point ----
        Ns = round(EK.t_prearm/SIM.dt);
        w_st  = EK.bg0 + sg*randn(3, Ns);
        a_st  = [0; 0; -gN(3)] + EK.ba0 + sa*randn(3, Ns);
        ng    = numel(1:gps_every:Ns);
        zp_st = x(1:3) + Sx.sigma_gps_p.*randn(3, ng);
        zb_st = -x(3) + Sx.sigma_baro*randn(1, numel(1:baro_every:Ns));
        p0 = [mean(zp_st(1:2,:), 2); mean(zp_st(3,:))];
        if EK.use_baro, p0(3) = -mean(zb_st); end
        xf = eskf16_init(Sx, mean(a_st, 2), mean(w_st, 2), p0, x(6) + EK.yaw0_err, EK.use_baro);
        w_f = zeros(3,1);                       % low-passed body rate for the controller

        Xhat = zeros(Nt, 12);  Eerr = zeros(Nt, 16);  Pd = zeros(Nt, 16);
        nees = zeros(Nt, 1);   nis_p = nan(Nt, 1);    nis_v = nan(Nt, 1);  nis_b = nan(Nt, 1);
        wm_prev = [];  am_prev = [];
    end

    for k = 1:Nt
        wk = wind(k,:).';  nk = noise(k,:).';
        if use_eskf
            % IMU sample k-1 held over [t(k-1), t(k)] -> predict to t(k)
            if k > 1
                xf = eskf16_predict(xf, wm_prev, am_prev, SIM.dt, Sx, gN);
            end
            Q_NB = eskf16_euler2dcm(x(4:6));
            vN   = Q_NB*x(7:9);
            if k > 1 && mod(k-1, gps_every) == 0
                [xf, gi_] = eskf16_update_gps(xf, x(1:3) + n_gp(:,k), vN + n_gv(:,k), Sx);
                nis_p(k) = gi_.nis_p;  nis_v(k) = gi_.nis_v;
            end
            if EK.use_baro && k > 1 && mod(k-1, baro_every) == 0
                [xf, nis_b(k)] = eskf16_update_baro(xf, -x(3) + bb_t(k) + n_b(k), Sx);
            end
            wm_k = x(10:12) + bg_t(:,k) + sg*n_g(:,k);
            w_f  = w_f + a_lpf*((wm_k - xf.bg) - w_f);           % gyro low-pass
            xhat = eskf16_to_controller(xf, w_f);
            nk   = xhat - x(1:12);
            nk(4:6) = atan2(sin(nk(4:6)), cos(nk(4:6)));        % wrap Euler errors

            % estimation error in error-state coordinates (body-frame dtheta)
            dth = eskf16_qlog(eskf16_qmult(eskf16_qconj(xf.q), eskf16_dcm2quat(Q_NB)));
            ek  = [x(1:3) - xf.p; vN - xf.v; dth; bg_t(:,k) - xf.bg; ba_t(:,k) - xf.ba; bb_t(k) - xf.bb];
            Xhat(k,:) = xhat.';  Eerr(k,:) = ek.';  Pd(k,:) = diag(xf.P).';
            nees(k) = ek.'*(xf.P\ek);
        end
        [k1, info] = RobustClosedLoopEOM(t(k), x, P, ref0, M, wk, nk);
        if use_eskf
            % accelerometer = specific force from the EOM: f = vdot + w x v - g_B
            gB = P.g*[-sin(x(5)); cos(x(5))*sin(x(4)); cos(x(5))*cos(x(4))];
            fB = k1(7:9) + cross(x(10:12), x(7:9)) - gB;
            wm_prev = wm_k;
            am_prev = fB + ba_t(:,k) + sa*n_a(:,k);
        end
        X(k,:) = x.';
        Fa(k,:) = info.f_act.';  Fcmd(k,:) = info.f_cmd.';
        Pref(k,:) = info.p_ref.';  Vref(k,:) = info.v_ref.';  Gc_h(k,:) = info.Gc.';
        if k == Nt, break; end
        h  = SIM.dt;
        k2 = RobustClosedLoopEOM(t(k) + h/2, x + h/2*k1, P, ref0, M, wk, nk);
        k3 = RobustClosedLoopEOM(t(k) + h/2, x + h/2*k2, P, ref0, M, wk, nk);
        k4 = RobustClosedLoopEOM(t(k) + h,   x + h*k3,   P, ref0, M, wk, nk);
        x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
        if any(~isfinite(x))
            error('Case "%s" diverged at t = %.2f s', C.name, t(k));
        end
    end
    fprintf('%.1f s\n', toc);

    % --- Metrics ---
    dF   = Fa - mean(Fa, 2);
    perr = X(:,1:3) - Pref;
    R = struct();
    R.name   = C.name;
    R.t = t;  R.X = X;  R.Fa = Fa;  R.Fcmd = Fcmd;  R.Pref = Pref;  R.Gc = Gc_h;
    R.wind = wind;
    R.eskf = [];
    if use_eskf
        R.eskf = struct('mode', C.eskf, 'Xhat', Xhat, 'err', Eerr, 'Pd', Pd, ...
                        'nees', nees, 'nis_p', nis_p, 'nis_v', nis_v, 'nis_b', nis_b);
        sel = t >= 5;   % skip the first few seconds of convergence
        R.eskf.rms_p   = sqrt(mean(Eerr(sel,1:3).^2, 1));
        R.eskf.rms_v   = sqrt(mean(Eerr(sel,4:6).^2, 1));
        R.eskf.rms_att = rad2deg(sqrt(mean(Eerr(sel,7:9).^2, 1)));
        R.eskf.nees_mean = mean(nees(sel));
    end
    R.f_peak     = max(Fa(:));
    R.f_min      = min(Fa(:));
    R.pct_max    = 100*R.f_peak/P.f_max;
    R.sat_pct    = 100*mean(any(Fcmd > P.f_max | Fcmd < P.f_min, 2));
    R.dF_max     = max(abs(dF(:)));
    R.dF_rms     = sqrt(mean(dF(:).^2));
    R.tilt_max   = rad2deg(max(acos(cos(X(:,4)).*cos(X(:,5)))));
    R.herr_max   = max(sqrt(sum(perr(:,1:2).^2, 2)));
    R.herr_rms   = sqrt(mean(sum(perr(:,1:2).^2, 2)));
    R.zerr_max   = max(abs(perr(:,3)));
    R.rpm_peak   = sqrt(R.f_peak/P.kT)*60/(2*pi);
    % Along-track error (behind/ahead of the mission point, + = ahead) and
    % the equivalent time lag, over the parts of the mission that move
    spd  = sqrt(sum(Vref.^2, 2));  mv = spd > 0.2;
    alng = sum(perr.*Vref, 2)./max(spd, 1e-9);
    R.along_max = max(abs(alng(mv)));
    R.lag_s     = -mean(alng(mv)./spd(mv));     % s, + = behind the mission
    xtrk = sqrt(max(sum(perr.^2, 2) - alng.^2, 0));
    R.xtrack_max = max(xtrk(mv));
    if isempty(results), results = R; else, results(c) = R; end
end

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
    fprintf('  max |altitude error| = %.3f m\n', max(abs(E.err(t >= 5, 3))));
end
fprintf('\n(df = f_i minus the mean of the four motors at that instant;\n');
fprintf(' along = error along the mission direction, xtrk = across it, lag = mean time behind)\n');

%% Figures + CSV
fig_dir = fullfile(this_dir, 'figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
PlotMotorfRobust(results, SIM.plot_case, P, M, fig_dir, SIM.save_png);
if SIM.plot_3d
    PlotMotorf3D(results, fig_dir, SIM.save_png);
end
for c = 1:numel(results)
    if ~isempty(results(c).eskf)
        PlotEskfInLoop(results(c), fig_dir, SIM.save_png);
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
