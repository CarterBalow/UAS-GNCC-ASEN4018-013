function results = power_sim(cfg)
%POWER_SIM  Closed-loop mission simulation -> motor thrust, electrical power, battery use.
%   cfg from mission_params (default). Each case in cfg.cases flies the same planned mission:
%   mission reference -> velocity command -> D&C ClosedLoopController -> mixer ->
%   motor saturation + lag -> quadrotor_eom with wind/gust drag, RK4 at cfg.psim.dt.
%   ESKF cases ('pvt'/'rtk') feed the controller the eskf16 estimate from simulated
%   IMU, baro and GPS. Power: P = P_hover*(f/f_hover)^n per motor, fit to the
%   cfg.mass row of Weight and Power.xlsx. Figures and a CSV go to power/figures/.

    this_dir = fileparts(mfilename('fullpath'));
    addpath(fullfile(fileparts(this_dir), 'gn'), fileparts(this_dir));
    addpath(this_dir, fullfile(fileparts(fileparts(this_dir)), 'common', 'eskf16'));   % shared ESKF (repo common/)

    if nargin < 1
        cfg = mission_params();
    end

    %% Parameters
    P = cfg.drone;
    P.m = cfg.mass;
    P.g = cfg.g;
    P.f_max = cfg.motor.f_max;
    P.f_min = cfg.motor.f_min;
    P.tau_m = cfg.motor.tau_m;
    P.nu = 0.5*cfg.aero.rho*cfg.aero.Cd*cfg.aero.area;    % N/(m/s)^2
    P.r_cp = cfg.aero.r_cp;

    % Controller: D&C's body-tilt cascade (dynamics_control/quadrotor_gnc_2/control/
    % ClosedLoopController.m) with D&C's tuned gains and speed caps (the GB block in
    % run_all_designs.m), flown in 'velocity' mode like D&C's motorf_robust.
    dc_dir = fullfile(fileparts(fileparts(this_dir)), 'dynamics_control', 'quadrotor_gnc_2');
    addpath(fullfile(dc_dir, 'control'), fullfile(dc_dir, 'analysis'));
    S_dc = LoadRunAllSettings(dc_dir);
    G = S_dc.GB;
    G.x_mode = 'velocity';  G.y_mode = 'velocity';  G.z_mode = 'velocity';
    G.psi = 0;                                            % yaw held North
    G.acc_ff = cfg.ctrl.acc_ff;

    W = cfg.wind;
    W.h = cfg.altitude;
    W.V = W.speed;
    EK = cfg.eskf;
    CASES = cfg.cases;
    dt_s = cfg.psim.dt;
    ic = cfg.psim.plot_case;

    %% Mission reference, sampled at the controller rate
    M.stage_names = {'takeoff', 'transit', 'search', 'return', 'landing'};
    [~, ~, ~, ~, mission] = gn_build_mission(cfg);
    [t_m, p_m, v_m, a_m, stg_m] = sample_mission(mission, cfg.ctrlTs);
    M.t_s = t_m.';
    M.p_m = p_m.';
    M.v_mps = v_m.';
    M.a_mps2 = a_m.';
    M.stage = stg_m.';

    %% Power curve through the sheet's hover and 1.5x-hover points
    % Sheet3 columns: AUW, hover gf/rotor, 1.5x gf/rotor, hover W x4, 1.5x W x4, battery g
    PW.xlsx = cfg.power.xlsx;
    PW.AUW_kg = cfg.mass;
    sheet = readcell(PW.xlsx, 'Sheet', 'Sheet3');
    tab = cell2mat(sheet(6:end, 1:6));
    row = tab(abs(tab(:, 1) - PW.AUW_kg) < 1e-6, :);

    if isempty(row)
        error('power_sim:AUW', 'cfg.mass = %g kg is not a row of %s (Sheet3)', PW.AUW_kg, PW.xlsx);
    end

    PW.f_hover_N = row(2)*9.80665e-3;
    PW.P_hover_W = row(4)/4;
    PW.n = log(row(5)/row(4))/log(row(3)/row(2));
    PW.avionics_W = sheet{2, 2};
    PW.V_nom_V = cfg.battery.cells*cfg.battery.V_cell;
    PW.Q_mAh = cfg.battery.capacity_mAh;
    PW.usable = cfg.battery.usable;
    PW.E_batt_Wh = PW.Q_mAh/1000*PW.V_nom_V*PW.usable;

    t_end_s = min(cfg.psim.t_end, M.t_s(end) + 2);          % 2 s to settle after landing
    t_s = (0:dt_s:t_end_s).';
    Nt = numel(t_s);
    stg = interp1(M.t_s, M.stage, min(t_s, M.t_s(end)), 'previous');
    stg(t_s > M.t_s(end)) = 6;

    %% Wind: mean + Dryden gusts (shared by every wind case)
    [gust_mps, ginfo] = dryden_gusts(t_s, W);
    chi_rad = deg2rad(W.to_deg);
    wind_all_mps = W.speed*[cos(chi_rad), sin(chi_rad), 0] + gust_mps;
    fprintf('Dryden gusts: sigma_u = %.2f, sigma_w = %.2f m/s, L_u = %.1f m, L_w = %.1f m\n', ...
            ginfo.sigma_u, ginfo.sigma_w, ginfo.L_u, ginfo.L_w);
    fprintf('Drag nu = %.4g N/(m/s)^2, motor tau = %.3f s, f_max = %.1f N\n\n', P.nu, P.tau_m, P.f_max);

    %% Run every case
    f_hover_N = P.m*P.g/4;
    results = struct([]);

    for c = 1:numel(CASES)
        CS = CASES(c);
        fprintf('Running case %d/%d: %s ... ', c, numel(CASES), CS.name);
        tic;
        wind_mps = zeros(Nt, 3);

        if CS.wind
            wind_mps = wind_all_mps;
        end

        x = zeros(21, 1);                                   % hover at the start point
        x(1:3) = M.p_m(1, :).';
        x(18:21) = f_hover_N;
        X = zeros(Nt, 21);
        f_N = zeros(Nt, 4);
        f_cmd_N = zeros(Nt, 4);
        p_ref_m = zeros(Nt, 3);
        est_err = zeros(Nt, 12);
        e_k = zeros(12, 1);

        use_eskf = ~isempty(CS.eskf);
        if use_eskf
            % Sensor noise and bias random walks for this run
            S = eskf16_specs(EK.board, CS.eskf);
            g_ned = [0; 0; P.g];
            rng(EK.seed, 'v4');                             % generator behind the reported results
            sg = S.sigma_g/sqrt(dt_s);
            sa = S.sigma_a/sqrt(dt_s);
            bg_t = cumsum([EK.bg0, S.sigma_bg*sqrt(dt_s)*randn(3, Nt-1)], 2);
            ba_t = cumsum([EK.ba0, S.sigma_ba*sqrt(dt_s)*randn(3, Nt-1)], 2);
            bb_t = cumsum([0, S.sigma_bb*sqrt(dt_s)*randn(1, Nt-1)], 2);   % baro zeroed at arm
            n_g = randn(3, Nt);
            n_a = randn(3, Nt);
            n_gp = S.sigma_gps_p.*randn(3, Nt);
            n_gv = S.sigma_gps_v.*randn(3, Nt);
            n_b = S.sigma_baro*randn(1, Nt);
            gps_every = round(EK.gps_dt/dt_s);
            baro_every = round(EK.baro_dt/dt_s);
            a_lpf = dt_s/(dt_s + 1/(2*pi*EK.gyro_lpf_hz));   % first-order low-pass gain

            % Pre-arm still window: level and at rest at the start point
            Ns = round(EK.t_prearm/dt_s);
            w_st = EK.bg0 + sg*randn(3, Ns);
            a_st = [0; 0; -g_ned(3)] + EK.ba0 + sa*randn(3, Ns);
            zp_st = x(1:3) + S.sigma_gps_p.*randn(3, numel(1:gps_every:Ns));
            zb_st = -x(3) + S.sigma_baro*randn(1, numel(1:baro_every:Ns));
            p0_m = [mean(zp_st(1:2, :), 2); mean(zp_st(3, :))];

            if EK.use_baro
                p0_m(3) = -mean(zb_st);
            end

            xf = eskf16_init(S, mean(a_st, 2), mean(w_st, 2), p0_m, x(6) + EK.yaw0_err, EK.use_baro);
            w_f_rps = zeros(3, 1);
            wm_prev = [];
            am_prev = [];
            v_err_ned_mps = zeros(Nt, 3);
        end

        for k = 1:Nt
            w_k = wind_mps(k, :).';
            if use_eskf
                % IMU sample k-1 held over [t(k-1), t(k)]: predict to t(k), then update
                if k > 1
                    xf = eskf16_predict(xf, wm_prev, am_prev, dt_s, S, g_ned);
                end

                v_ned_mps = eskf16_euler2dcm(x(4:6))*x(7:9);
                if k > 1 && mod(k-1, gps_every) == 0
                    xf = eskf16_update_gps(xf, x(1:3) + n_gp(:, k), v_ned_mps + n_gv(:, k), S);
                end

                if EK.use_baro && k > 1 && mod(k-1, baro_every) == 0
                    xf = eskf16_update_baro(xf, -x(3) + bb_t(k) + n_b(k), S);
                end

                wm_k = x(10:12) + bg_t(:, k) + sg*n_g(:, k);
                w_f_rps = w_f_rps + a_lpf*((wm_k - xf.bg) - w_f_rps);
                e_k = eskf16_to_controller(xf, w_f_rps) - x(1:12);
                e_k(4:6) = atan2(sin(e_k(4:6)), cos(e_k(4:6)));
                v_err_ned_mps(k, :) = (xf.v - v_ned_mps).';
            end

            [k1, info] = closed_loop_eom(t_s(k), x, P, G, M, w_k, e_k);
            if use_eskf
                % accelerometer: specific force f = v_dot + w x v - g_body
                g_body = P.g*[-sin(x(5)); cos(x(5))*sin(x(4)); cos(x(5))*cos(x(4))];
                f_body = k1(7:9) + cross(x(10:12), x(7:9)) - g_body;
                wm_prev = wm_k;
                am_prev = f_body + ba_t(:, k) + sa*n_a(:, k);
            end

            est_err(k, :) = e_k.';
            X(k, :) = x.';
            f_N(k, :) = info.f_N.';
            f_cmd_N(k, :) = info.f_cmd_N.';
            p_ref_m(k, :) = info.p_ref_m.';

            if k == Nt
                break
            end

            h = dt_s;
            k2 = closed_loop_eom(t_s(k) + h/2, x + h/2*k1, P, G, M, w_k, e_k);
            k3 = closed_loop_eom(t_s(k) + h/2, x + h/2*k2, P, G, M, w_k, e_k);
            k4 = closed_loop_eom(t_s(k) + h, x + h*k3, P, G, M, w_k, e_k);
            x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);

            if any(~isfinite(x))
                error('power_sim:diverged', 'Case "%s" diverged at t = %.2f s', CS.name, t_s(k));
            end
        end

        fprintf('%.1f s\n', toc);

        %% Metrics
        dF_N = f_N - mean(f_N, 2);
        p_err_m = X(:, 1:3) - p_ref_m;
        R = struct();
        R.name = CS.name;
        R.t_s = t_s;
        R.X = X;
        R.f_N = f_N;
        R.f_cmd_N = f_cmd_N;
        R.p_ref_m = p_ref_m;
        R.wind_mps = wind_mps;
        R.est_err = est_err;                                % [p att v_body w_body] estimate - truth
        R.sens = [];

        if use_eskf
            kg = 1 + gps_every:gps_every:Nt;
            kb = 1 + baro_every:baro_every:Nt;

            if ~EK.use_baro
                kb = [];
            end

            R.sens = struct('mode', CS.eskf, ...
                't_gps_s', t_s(kg), 'gps_p_m', n_gp(:, kg).', 'gps_v_mps', n_gv(:, kg).', ...
                't_baro_s', t_s(kb), 'baro_D_m', -(bb_t(kb) + n_b(kb)).', ...
                'gyro_rps', (bg_t + sg*n_g).', 'v_ned_mps', v_err_ned_mps, 'gyro_lpf_hz', EK.gyro_lpf_hz);
        end

        R.f_peak_N = max(f_N(:));
        R.f_min_N = min(f_N(:));
        R.pct_max = 100*R.f_peak_N/P.f_max;
        R.sat_pct = 100*mean(any(f_cmd_N > P.f_max | f_cmd_N < P.f_min, 2));
        R.dF_max_N = max(abs(dF_N(:)));
        R.dF_rms_N = sqrt(mean(dF_N(:).^2));
        R.tilt_max_deg = rad2deg(max(acos(cos(X(:, 4)).*cos(X(:, 5)))));
        R.e_xy_max_m = max(sqrt(sum(p_err_m(:, 1:2).^2, 2)));
        R.e_z_max_m = max(abs(p_err_m(:, 3)));
        R.P_motor_W = motor_power(f_N, PW.f_hover_N, PW.P_hover_W, PW.n);
        R.P_W = sum(R.P_motor_W, 2) + PW.avionics_W;
        R.E_Wh = cumtrapz(t_s, R.P_W)/3600;
        R.Q_used_mAh = cumtrapz(t_s, R.P_W/PW.V_nom_V)/3.6;
        R.Q_rem_mAh = PW.Q_mAh - R.Q_used_mAh;
        R.E_stage_Wh = zeros(1, 6);                         % stage 6 = settle

        for s = 1:6
            in = stg == s;
            R.E_stage_Wh(s) = trapz(t_s(in), R.P_W(in))/3600;
        end

        if isempty(results)
            results = R;
        else
            results(c) = R;
        end
    end

    %% Summary tables
    fprintf('\nHover thrust per motor mg/4 = %.3f N  (%.1f%% of f_max)\n\n', f_hover_N, 100*f_hover_N/P.f_max);
    fprintf('%-24s %8s %8s %8s %8s %9s %9s %8s %9s %8s\n', 'Case', 'f_peak', 'f_min', '%f_max', ...
            'sat %', 'max|df|', 'rms df', 'tilt', 'max xy e', 'max z e');
    fprintf('%-24s %8s %8s %8s %8s %9s %9s %8s %9s %8s\n', '', '[N]', '[N]', '', '[time]', '[N]', '[N]', ...
            '[deg]', '[m]', '[m]');

    for c = 1:numel(results)
        R = results(c);
        fprintf('%-24s %8.3f %8.3f %8.1f %8.2f %9.4f %9.4f %8.2f %9.3f %8.3f\n', R.name, R.f_peak_N, ...
                R.f_min_N, R.pct_max, R.sat_pct, R.dF_max_N, R.dF_rms_N, R.tilt_max_deg, R.e_xy_max_m, R.e_z_max_m);
    end

    fprintf('\n(df = f_i minus the mean of the four motors at that instant)\n');

    sel = t_s >= 5;                                         % skip filter convergence
    for c = 1:numel(results)
        E = results(c).est_err(sel, :);
        if ~any(E(:))
            continue
        end

        fprintf('\nEstimate error, %s (RMS, t >= 5 s):\n', results(c).name);
        fprintf('  pos N/E/D  [m]    : %6.3f %6.3f %6.3f\n', sqrt(mean(E(:, 1:3).^2)));
        fprintf('  att r/p/y  [deg]  : %6.2f %6.2f %6.2f\n', rad2deg(sqrt(mean(E(:, 4:6).^2))));
        fprintf('  vel body   [m/s]  : %6.3f %6.3f %6.3f\n', sqrt(mean(E(:, 7:9).^2)));
    end

    fprintf('\nAUW %.1f kg | hover %.0f gf/rotor -> %.0f W (4 motors) + %.0f W avionics | P ~ f^%.3f\n', ...
            PW.AUW_kg, row(2), row(4), PW.avionics_W, PW.n);
    fprintf('Battery %.0f mAh %dS (%.1f V nominal) = %.0f Wh, %.0f Wh usable (%.0f%%) | mission %.1f s\n\n', ...
            PW.Q_mAh, cfg.battery.cells, PW.V_nom_V, PW.Q_mAh/1000*PW.V_nom_V, PW.E_batt_Wh, 100*PW.usable, M.t_s(end));
    fprintf('%-24s %8s %8s %8s %8s %9s %9s\n', 'Case', 'avg', 'peak', 'energy', 'used', 'left', 'endurance');
    fprintf('%-24s %8s %8s %8s %8s %9s %9s\n', '', '[W]', '[W]', '[Wh]', '[mAh]', '[mAh]', '[min]');

    for c = 1:numel(results)
        R = results(c);
        P_avg_W = R.E_Wh(end)*3600/t_s(end);
        fprintf('%-24s %8.1f %8.1f %8.2f %8.0f %9.0f %9.1f\n', R.name, P_avg_W, max(R.P_W), R.E_Wh(end), ...
                R.Q_used_mAh(end), R.Q_rem_mAh(end), 60*PW.E_batt_Wh/P_avg_W);
    end

    fprintf('\nEnergy by stage [Wh] (%s):\n', results(ic).name);
    stage_lbl = [M.stage_names, {'settle'}];

    for s = 1:6
        fprintf('  %-8s %6.2f\n', stage_lbl{s}, results(ic).E_stage_Wh(s));
    end

    %% Figures and CSV
    fig_dir = fullfile(this_dir, 'figures');
    if isfield(cfg.run, 'fig_sub')
        fig_dir = fullfile(fig_dir, cfg.run.fig_sub);
    end

    if ~exist(fig_dir, 'dir')
        mkdir(fig_dir);
    end

    save_png = cfg.run.save_figs;
    plot_motor_forces(results, ic, P, fig_dir, save_png);
    plot_mission_power(results, ic, M, stg, PW, fig_dir, save_png);
    plot_mission_tw(results, ic, M, stg, P, fig_dir, save_png);

    if cfg.run.noise_figs
        for c = 1:numel(results)
            plot_noise_filter(results(c), fig_dir, save_png);
        end
    end

    Rp = results(ic);
    csv_name = fullfile(fig_dir, 'motor_forces_robust.csv');
    fid = fopen(csv_name, 'w');
    fprintf(fid, ['t_s,f1_N,f2_N,f3_N,f4_N,f1_cmd_N,f2_cmd_N,f3_cmd_N,f4_cmd_N,wind_N_mps,wind_E_mps,wind_D_mps,' ...
                  'P1_W,P2_W,P3_W,P4_W,P_total_W,E_Wh\n']);
    fprintf(fid, ['%.3f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,' ...
                  '%.2f,%.2f,%.2f,%.2f,%.2f,%.4f\n'], ...
            [Rp.t_s, Rp.f_N, Rp.f_cmd_N, Rp.wind_mps, Rp.P_motor_W, Rp.P_W, Rp.E_Wh].');
    fclose(fid);
    fprintf('Wrote %s\n', csv_name);
end
