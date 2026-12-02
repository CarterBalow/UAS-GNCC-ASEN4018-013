function [results, info] = SimulateMission(P, ref0, M, t_mis_end, W, NS, EK, CASES, SIM)
% SimulateMission - Fly the mission closed loop, once per case in CASES.
% The one mission simulation of the project, used by:
%   dynamics_control/quadrotor_gnc_2/motorf_robust/main_motorf_robust.m  (motor forces, tracking, ESKF)
%   guidance_navigation/power/power_sim.m                                (power, battery, energy)
%
% Model, per case:
%   mission p,v,a(t) -> velocity command + accel feedforward -> ClosedLoopController
%   (body-tilt cascade, gains in ref0) -> ComputeMotorForces -> motor saturation +
%   first-order lag -> RobustQuadrotorEOM (air-relative drag, CP moment), RK4 at SIM.dt.
%   The controller sees the true state, the true state + colored noise (noise = true),
%   or the 16-state ESKF estimate from simulated IMU, baro and GPS (eskf = 'pvt'/'rtk').
%
% Inputs:
%   P        - vehicle (m, g, Ix, Iy, Iz, d, km, nu, mu, r_cp, f_max, f_min, tau_m; kT optional)
%   ref0     - controller ref struct: GB gains, 'velocity' modes, caps, acc_ff
%   M        - mission (LoadMission): t, pos, vel, acc (Nx1, Nx3)
%   t_mis_end- mission end time (s); the run goes 2 s past it to settle
%   W        - wind: speed, to_deg, W20, h, seed     NS - colored noise settings
%   EK       - ESKF settings (board, t_prearm, gps_dt, baro_dt, use_baro, gyro_lpf_hz,
%              yaw0_err, bg0, ba0, seed)
%   CASES    - struct array: name, wind, noise (optional), eskf ('' | 'pvt' | 'rtk')
%   SIM      - dt (s), t_end (s, Inf = whole mission); slip_max (s, optional, default 30):
%              extra time allowed for the reference to finish when ref0.progress = true
%
% With ref0.progress = true (RobustClosedLoopEOM) the reference waits for the vehicle,
% so each case runs until its reference time tau reaches the end (+2 s to settle) and
% the cases can differ in length: use results(c).t, not info.t, for per-case histories.
%
% Outputs:
%   results(c) - time histories (t, tau, X 27 cols, Fa, Fcmd, Pref, Vref, Gc, wind, accN,
%                est_err, sens, eskf) and metrics (f_peak, herr_max, zerr_max, xtrack_max,
%                slip_s, ...)
%   info       - t (longest grid), Dryden gust info (ginfo)

progress = isfield(ref0, 'progress') && ref0.progress;
slip_max = 30;
if isfield(SIM, 'slip_max'), slip_max = SIM.slip_max; end
% The grid (and so every random draw: gusts, noise, sensors) is the same with progress on
% or off, so the two modes see identical disturbances. Off: the run stops at t_stop.
t_stop = min(SIM.t_end, t_mis_end + 2);          % +2 s to settle after landing (mission time)
t_end  = min(SIM.t_end, t_mis_end + 2 + slip_max);
t  = (0:SIM.dt:t_end).';
Nt = numel(t);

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

    use_noise = isfield(C, 'noise') && C.noise;
    wind  = zeros(Nt, 3);  if C.wind,    wind  = wind_all;  end
    noise = zeros(Nt, 12); if use_noise, noise = noise_all; end

    % Start in hover at the first mission point, motors at hover thrust
    x = zeros(27, 1);
    x(1:3)   = M.pos(1,:).';
    x(13)    = t(1);                            % tau, reference time (progress mode)
    x(24:27) = hover_f;

    X  = zeros(Nt, 27);
    Fa = zeros(Nt, 4);  Fcmd = zeros(Nt, 4);
    Pref = zeros(Nt, 3);  Vref = zeros(Nt, 3);  Gc_h = zeros(Nt, 3);
    est_err = zeros(Nt, 12);                    % what the controller sees minus truth
    accN = zeros(Nt, 3);                        % true inertial (NED) acceleration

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
        vN_err = zeros(Nt, 3);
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
            vN_err(k,:) = (xf.v - vN).';
        end
        [k1, info_k] = RobustClosedLoopEOM(t(k), x, P, ref0, M, wk, nk);
        if use_eskf
            % accelerometer = specific force from the EOM: f = vdot + w x v - g_B
            gB = P.g*[-sin(x(5)); cos(x(5))*sin(x(4)); cos(x(5))*cos(x(4))];
            fB = k1(7:9) + cross(x(10:12), x(7:9)) - gB;
            wm_prev = wm_k;
            am_prev = fB + ba_t(:,k) + sa*n_a(:,k);
        end
        X(k,:) = x.';
        est_err(k,:) = nk.';
        accN(k,:) = (eskf16_euler2dcm(x(4:6))*(k1(7:9) + cross(x(10:12), x(7:9)))).';   % a^N = Q_NB (vdot^B + w x v^B)
        Fa(k,:) = info_k.f_act.';  Fcmd(k,:) = info_k.f_cmd.';
        Pref(k,:) = info_k.p_ref.';  Vref(k,:) = info_k.v_ref.';  Gc_h(k,:) = info_k.Gc.';
        n = k;
        if k == Nt || (progress && x(13) >= t_stop - 1e-9) || (~progress && t(k) >= t_stop - 1e-9), break; end
        h  = SIM.dt;
        k2 = RobustClosedLoopEOM(t(k) + h/2, x + h/2*k1, P, ref0, M, wk, nk);
        k3 = RobustClosedLoopEOM(t(k) + h/2, x + h/2*k2, P, ref0, M, wk, nk);
        k4 = RobustClosedLoopEOM(t(k) + h,   x + h*k3,   P, ref0, M, wk, nk);
        x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
        if any(~isfinite(x))
            error('SimulateMission:diverged', 'Case "%s" diverged at t = %.2f s', C.name, t(k));
        end
    end
    fprintf('%.1f s', toc);
    if progress
        fprintf(' (schedule slip %.1f s)', t(n) - x(13));
        if x(13) < t_stop - 1e-9 && t_end < SIM.t_end
            fprintf('\n');
            warning('SimulateMission:slip', 'Case "%s": reference did not finish within slip_max = %g s', ...
                    C.name, slip_max);
        end
    end
    fprintf('\n');

    % --- Keep this case's own run (progress mode ends when the reference finishes) ---
    tc = t(1:n);
    X = X(1:n,:);  Fa = Fa(1:n,:);  Fcmd = Fcmd(1:n,:);  Pref = Pref(1:n,:);  Vref = Vref(1:n,:);
    Gc_h = Gc_h(1:n,:);  wind = wind(1:n,:);  accN = accN(1:n,:);  est_err = est_err(1:n,:);
    if use_eskf
        Xhat = Xhat(1:n,:);  Eerr = Eerr(1:n,:);  Pd = Pd(1:n,:);  nees = nees(1:n);
        nis_p = nis_p(1:n);  nis_v = nis_v(1:n);  nis_b = nis_b(1:n);  vN_err = vN_err(1:n,:);
        bg_t = bg_t(:,1:n);  n_g = n_g(:,1:n);
    end

    % --- Histories ---
    R = struct();
    R.name   = C.name;
    R.t = tc;  R.tau = X(:,13);  R.X = X;  R.Fa = Fa;  R.Fcmd = Fcmd;  R.Pref = Pref;  R.Vref = Vref;  R.Gc = Gc_h;
    if ~progress, R.tau = tc; end
    R.slip_s = tc(end) - R.tau(end);            % s, how far the reference ran behind the clock
    R.wind = wind;
    R.accN = accN;
    R.est_err = est_err;
    R.eskf = [];
    R.sens = [];
    if use_eskf
        R.eskf = struct('mode', C.eskf, 'Xhat', Xhat, 'err', Eerr, 'Pd', Pd, ...
                        'nees', nees, 'nis_p', nis_p, 'nis_v', nis_v, 'nis_b', nis_b);
        sel = tc >= 5;   % skip the first few seconds of convergence
        R.eskf.rms_p   = sqrt(mean(Eerr(sel,1:3).^2, 1));
        R.eskf.rms_v   = sqrt(mean(Eerr(sel,4:6).^2, 1));
        R.eskf.rms_att = rad2deg(sqrt(mean(Eerr(sel,7:9).^2, 1)));
        R.eskf.nees_mean = mean(nees(sel));
        % raw sensor samples (G&N plot_noise_filter)
        kg = 1 + gps_every:gps_every:n;
        kb = 1 + baro_every:baro_every:n;
        if ~EK.use_baro, kb = []; end
        R.sens = struct('mode', C.eskf, ...
            't_gps_s', tc(kg), 'gps_p_m', n_gp(:, kg).', 'gps_v_mps', n_gv(:, kg).', ...
            't_baro_s', tc(kb), 'baro_D_m', -(bb_t(kb) + n_b(kb)).', ...
            'gyro_rps', (bg_t + sg*n_g).', 'v_ned_mps', vN_err, 'gyro_lpf_hz', EK.gyro_lpf_hz);
    end

    % --- Metrics ---
    dF   = Fa - mean(Fa, 2);
    perr = X(:,1:3) - Pref;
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
    vN_true = zeros(n, 3);                      % flown NED velocity
    for k = 1:n, vN_true(k,:) = (eskf16_euler2dcm(X(k,4:6).')*X(k,7:9).').'; end
    R.speed_max  = max(sqrt(sum(vN_true.^2, 2)));   % m/s, peak flown speed
    R.vaxis_max  = max(abs(vN_true), [], 1);        % m/s, peak |v_N|, |v_E|, |v_D|
    R.alt_max    = max(-X(:,3));                    % m, peak altitude (NED z down)
    R.rpm_peak   = NaN;
    if isfield(P, 'kT'), R.rpm_peak = sqrt(R.f_peak/P.kT)*60/(2*pi); end
    % Along-track error (behind/ahead of the mission point, + = ahead) and
    % the equivalent time lag, over the parts of the mission that move
    spd  = sqrt(sum(Vref.^2, 2));  mv = spd > 0.2;
    alng = sum(perr.*Vref, 2)./max(spd, 1e-9);
    R.along_max = max(abs(alng(mv)));
    R.lag_s     = -mean(alng(mv)./spd(mv));     % s, + = behind the mission
    xtrk = sqrt(max(sum(perr.^2, 2) - alng.^2, 0));
    R.xtrack_max = max(xtrk(mv));
    R.xtrack = xtrk;                            % m, distance across the path direction (all samples)
    if isempty(results), results = R; else, results(c) = R; end
end

info.t = t;
info.ginfo = ginfo;
end
