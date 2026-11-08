function results = main_motorf_robust(cfg)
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
%% wind+gusts+sensor noise). Edit settings in ../mission_params.m.
%%
%% Mission comes from the DROIDS_GN planner (gn_init cfg -> gn_build_mission),
%% and the motor forces are turned into electrical power with the 3.2 kg row
%% of Weight and Power.xlsx (Sheet3).
%%
%% Files in this folder:
%%   main_motorf_robust.m   - this script (settings, sim loop, metrics, plots)
%%   RobustClosedLoopEOM.m  - mission tracking + controller + mixer + motors + plant
%%   RobustQuadrotorEOM.m   - 12-state EOM with air-relative drag and CP moment
%%   DrydenGusts.m          - MIL-F-8785C Dryden turbulence, low altitude
%%   MissionReference.m     - mission position/velocity/acceleration at time t
%%   eskf16/                - 16-state ESKF (cases with eskf = 'pvt' / 'rtk'):
%%                            IMU + baro + GPS -> estimate -> controller
%%   PlotMotorfRobust.m     - figures
%%   PlotMissionPower.m     - power / energy figure
%%   PlotMissionTW.m        - thrust-to-weight figure
%%   PlotNoiseFilter.m      - sensor noise vs. filtered estimate (ESKF cases)
%%   motor_power.m          - per-motor power from thrust (fit to the sheet)
%%   Weight and Power.xlsx  - weight / power budget
%% Outputs go to power/figures/.
%%
%% All inputs are in ../mission_params.m. Call with no input to use it
%% directly, or pass cfg (e.g. from run_mission) to fly that mission.

this_dir = fileparts(mfilename('fullpath'));
addpath(fullfile(fileparts(this_dir), 'gn'), fileparts(this_dir));   % planner + mission_params
addpath(this_dir, fullfile(this_dir, 'eskf16')); % this folder first on the path
if nargin < 1
    cfg = mission_params();
end

%% Parameters (all set in ../mission_params.m)
P = cfg.drone;
P.m  = cfg.mass;
P.g  = cfg.g;
P.I  = diag([P.Ix; P.Iy; P.Iz]);
P.f_max = cfg.motor.f_max;
P.f_min = cfg.motor.f_min;
P.kT    = cfg.motor.kT;
P.tau_m = cfg.motor.tau_m;
P.nu    = 0.5*cfg.aero.rho*cfg.aero.Cd*cfg.aero.area;   % N/(m/s)^2
P.r_cp  = cfg.aero.r_cp;
P.att   = cfg.att;

GB = cfg.ctrl;
PW.xlsx = cfg.power.xlsx;
PW.AUW  = cfg.mass;  % kg, row of the sheet to use
W  = cfg.wind;
W.h = cfg.altitude;  % m, flight altitude AGL
NS = cfg.noise;
EK = cfg.eskf;
CASES = cfg.cases;
if ~isfield(CASES, 'eskf'), [CASES.eskf] = deal(''); end
SIM = cfg.psim;
SIM.v_cap = cfg.ctrl.v_cap;
SIM.save_png = cfg.run.save_figs;

%% Mission profile from the planner, sampled at the controller rate
M.stage_names = {'takeoff', 'transit', 'search', 'return', 'landing'};
[~, ~, ~, ~, mission] = gn_build_mission(cfg);
clear mission_sequencer
dt_m = cfg.ctrlTs;
K = ceil((sum(mission.T) + 10)/dt_m);
M.t = (0:K-1).'*dt_m;
M.pos = zeros(K, 3);  M.vel = M.pos;  M.acc = M.pos;  M.stage = zeros(K, 1);
p_meas = mission.home_ned_m;
for k = 1:K
    [M.stage(k), t_in] = mission_sequencer(mission, M.t(k), true, p_meas);
    [p_meas, v_k, a_k] = mission_eval(mission, M.stage(k), t_in);
    M.pos(k,:) = p_meas.';  M.vel(k,:) = v_k.';  M.acc(k,:) = a_k.';
    if M.stage(k) == 6, break; end            % 6 = mission complete
end
M.t = M.t(1:k);  M.pos = M.pos(1:k,:);  M.vel = M.vel(1:k,:);  M.acc = M.acc(1:k,:);
M.stage = M.stage(1:k);

%% Power curve: P_motor = P_hover*(f/f_hover)^n through the sheet's hover and
%% 1.5x-hover points (columns: AUW, hover gf/rotor, 1.5x gf/rotor, hover W x4,
%% peak W x4, battery g)
pw  = readcell(PW.xlsx, 'Sheet', 'Sheet3');
tab = cell2mat(pw(6:end, 1:6));
row = tab(abs(tab(:,1) - PW.AUW) < 1e-6, :);
if isempty(row)
    error('main_motorf_robust:AUW', 'cfg.mass = %g kg is not a row of %s (Sheet3)', PW.AUW, PW.xlsx);
end
PW.f_hover   = row(2)*9.80665e-3;             % N per rotor
PW.P_hover   = row(4)/4;                      % W per motor
PW.n         = log(row(5)/row(4))/log(row(3)/row(2));
PW.avionics  = pw{2, 2};                      % W
PW.batt_g    = row(6);
PW.E_batt_Wh = row(6)/1000*pw{1, 10}*pw{1, 6};   % g -> kg * Wh/kg * usable fraction

t_end = min(SIM.t_end, M.t(end) + 2);           % +2 s to settle after landing
t  = (0:SIM.dt:t_end).';
Nt = numel(t);

%% Controller reference struct: your GB gains in 'velocity' mode
ref0 = GB;
ref0.x_mode = 'velocity';  ref0.y_mode = 'velocity';  ref0.z_mode = 'velocity';
ref0.vx = 0;  ref0.vy = 0;  ref0.vz = 0;
ref0.x  = 0;  ref0.y  = 0;  ref0.z  = 0;
ref0.psi = 0;
ref0.u_max = SIM.v_cap;  ref0.v_max = SIM.v_cap;  ref0.w_max = SIM.v_cap;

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
stg = interp1(M.t, M.stage, min(t, M.t(end)), 'previous');
stg(t > M.t(end)) = 6;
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
    Pref = zeros(Nt, 3);  Gc_h = zeros(Nt, 3);
    Err = zeros(Nt, 12);                        % controller's state minus truth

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
        zp_st = x(1:3) + Sx.sigma_gps_p.*randn(3, numel(1:gps_every:Ns));
        zb_st = -x(3) + Sx.sigma_baro*randn(1, numel(1:baro_every:Ns));
        p0 = [mean(zp_st(1:2,:), 2); mean(zp_st(3,:))];
        if EK.use_baro, p0(3) = -mean(zb_st); end
        xf = eskf16_init(Sx, mean(a_st, 2), mean(w_st, 2), p0, x(6) + EK.yaw0_err, EK.use_baro);
        w_f = zeros(3,1);                       % low-passed body rate for the controller
        wm_prev = [];  am_prev = [];
        VerrN = zeros(Nt, 3);
    end

    for k = 1:Nt
        wk = wind(k,:).';  nk = noise(k,:).';
        if use_eskf
            % IMU sample k-1 held over [t(k-1), t(k)] -> predict to t(k)
            if k > 1
                xf = eskf16_predict(xf, wm_prev, am_prev, SIM.dt, Sx, gN);
            end
            vN = eskf16_euler2dcm(x(4:6))*x(7:9);
            if k > 1 && mod(k-1, gps_every) == 0
                xf = eskf16_update_gps(xf, x(1:3) + n_gp(:,k), vN + n_gv(:,k), Sx);
            end
            if EK.use_baro && k > 1 && mod(k-1, baro_every) == 0
                xf = eskf16_update_baro(xf, -x(3) + bb_t(k) + n_b(k), Sx);
            end
            wm_k = x(10:12) + bg_t(:,k) + sg*n_g(:,k);
            w_f  = w_f + a_lpf*((wm_k - xf.bg) - w_f);           % gyro low-pass
            nk   = eskf16_to_controller(xf, w_f) - x(1:12);      % estimate held over the step
            nk(4:6) = atan2(sin(nk(4:6)), cos(nk(4:6)));        % wrap Euler errors
            VerrN(k,:) = (xf.v - vN).';                          % NED velocity estimate error
        end
        [k1, info] = RobustClosedLoopEOM(t(k), x, P, ref0, M, wk, nk);
        if use_eskf
            % accelerometer = specific force from the EOM: f = vdot + w x v - g_B
            gB = P.g*[-sin(x(5)); cos(x(5))*sin(x(4)); cos(x(5))*cos(x(4))];
            fB = k1(7:9) + cross(x(10:12), x(7:9)) - gB;
            wm_prev = wm_k;
            am_prev = fB + ba_t(:,k) + sa*n_a(:,k);
        end
        Err(k,:) = nk.';
        X(k,:) = x.';
        Fa(k,:) = info.f_act.';  Fcmd(k,:) = info.f_cmd.';
        Pref(k,:) = info.p_ref.';  Gc_h(k,:) = info.Gc.';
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
    R.est_err = Err;                            % [pos att velB rate] estimate - truth
    R.sens = [];
    if use_eskf
        % Raw sensor errors (measurement - truth) next to what the filter gives
        kg = 1 + gps_every:gps_every:Nt;   kb = 1 + baro_every:baro_every:Nt;
        if ~EK.use_baro, kb = []; end
        R.sens = struct('mode', C.eskf, ...
            't_gps', t(kg), 'gps_p', n_gp(:,kg).', 'gps_v', n_gv(:,kg).', ...
            't_baro', t(kb), 'baro_D', -(bb_t(kb) + n_b(kb)).', ...   % baro height error as a D error
            'gyro', (bg_t + sg*n_g).', ...                            % raw gyro error (bias + noise)
            'vel_N', VerrN, 'gyro_lpf_hz', EK.gyro_lpf_hz);
    end
    R.f_peak    = max(Fa(:));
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
    R.Pm         = motor_power(Fa, PW.f_hover, PW.P_hover, PW.n);   % W per motor
    R.P_W        = sum(R.Pm, 2) + PW.avionics;                      % W total
    R.E_Wh       = cumtrapz(t, R.P_W)/3600;
    R.E_stage_Wh = zeros(1, 6);                                     % 6 = settle
    for s = 1:6
        in = stg == s;
        R.E_stage_Wh(s) = trapz(t(in), R.P_W(in))/3600;
    end
    if isempty(results), results = R; else, results(c) = R; end
end

%% Summary table
fprintf('\nHover thrust per motor mg/4 = %.3f N  (%.1f%% of f_max)\n\n', hover_f, 100*hover_f/P.f_max);
fprintf('%-24s %8s %8s %8s %8s %9s %9s %8s %9s %8s\n', 'Case', 'f_peak', 'f_min', '%f_max', ...
        'sat %', 'max|df|', 'rms df', 'tilt', 'max xy e', 'max z e');
fprintf('%-24s %8s %8s %8s %8s %9s %9s %8s %9s %8s\n', '', '[N]', '[N]', '', '[time]', '[N]', '[N]', ...
        '[deg]', '[m]', '[m]');
for c = 1:numel(results)
    R = results(c);
    fprintf('%-24s %8.3f %8.3f %8.1f %8.2f %9.4f %9.4f %8.2f %9.3f %8.3f\n', R.name, R.f_peak, ...
            R.f_min, R.pct_max, R.sat_pct, R.dF_max, R.dF_rms, R.tilt_max, R.herr_max, R.zerr_max);
end
fprintf('\n(df = f_i minus the mean of the four motors at that instant)\n');

%% State-estimate error the controller saw (noise / ESKF cases, t >= 5 s)
sel = t >= 5;
for c = 1:numel(results)
    E = results(c).est_err(sel,:);
    if ~any(E(:)), continue; end
    fprintf('\nEstimate error, %s (RMS, t >= 5 s):\n', results(c).name);
    fprintf('  pos N/E/D  [m]    : %6.3f %6.3f %6.3f\n', sqrt(mean(E(:,1:3).^2)));
    fprintf('  att r/p/y  [deg]  : %6.2f %6.2f %6.2f\n', rad2deg(sqrt(mean(E(:,4:6).^2))));
    fprintf('  vel body   [m/s]  : %6.3f %6.3f %6.3f\n', sqrt(mean(E(:,7:9).^2)));
end

%% Power summary
fprintf('\nAUW %.1f kg | hover %.0f gf/rotor -> %.0f W (4 motors) + %.0f W avionics | P ~ f^%.3f\n', ...
        PW.AUW, row(2), row(4), PW.avionics, PW.n);
fprintf('Usable battery %.0f Wh (%.0f g, %.0f Wh/kg, %.0f%% usable) | mission %.1f s\n\n', ...
        PW.E_batt_Wh, PW.batt_g, pw{1, 10}, 100*pw{1, 6}, M.t(end));
fprintf('%-24s %8s %8s %8s %8s %9s\n', 'Case', 'avg', 'peak', 'energy', 'battery', 'endurance');
fprintf('%-24s %8s %8s %8s %8s %9s\n', '', '[W]', '[W]', '[Wh]', '[%]', '[min]');
for c = 1:numel(results)
    R = results(c);
    avgW = R.E_Wh(end)*3600/t(end);
    fprintf('%-24s %8.1f %8.1f %8.2f %8.1f %9.1f\n', R.name, avgW, max(R.P_W), R.E_Wh(end), ...
            100*R.E_Wh(end)/PW.E_batt_Wh, 60*PW.E_batt_Wh/avgW);
end
fprintf('\nEnergy by stage [Wh] (%s):\n', results(SIM.plot_case).name);
stage_lbl = [M.stage_names, {'settle'}];
for s = 1:6
    fprintf('  %-8s %6.2f\n', stage_lbl{s}, results(SIM.plot_case).E_stage_Wh(s));
end

%% Figures + CSV
fig_dir = fullfile(this_dir, 'figures');
if isfield(cfg.run, 'fig_sub'), fig_dir = fullfile(fig_dir, cfg.run.fig_sub); end
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
PlotMotorfRobust(results, SIM.plot_case, P, M, fig_dir, SIM.save_png);
PlotMissionPower(results, SIM.plot_case, M, stg, PW, fig_dir, SIM.save_png);
PlotMissionTW(results, SIM.plot_case, M, stg, P, fig_dir, SIM.save_png);
if cfg.run.noise_figs
    for c = 1:numel(results)
        PlotNoiseFilter(results(c), fig_dir, SIM.save_png);   % ESKF cases only
    end
end

Rp = results(SIM.plot_case);
csv_name = fullfile(fig_dir, 'motor_forces_robust.csv');
fid = fopen(csv_name, 'w');
fprintf(fid, ['t_s,f1_N,f2_N,f3_N,f4_N,f1_cmd_N,f2_cmd_N,f3_cmd_N,f4_cmd_N,wind_N_mps,wind_E_mps,wind_D_mps,' ...
              'P1_W,P2_W,P3_W,P4_W,P_total_W,E_Wh\n']);
fprintf(fid, ['%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,' ...
              '%.2f,%.2f,%.2f,%.2f,%.2f,%.4f\n'], ...
        [Rp.t, Rp.Fa, Rp.Fcmd, Rp.wind, Rp.Pm, Rp.P_W, Rp.E_Wh].');
fclose(fid);
fprintf('Wrote %s\n', csv_name);
end
