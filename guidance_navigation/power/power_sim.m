function results = power_sim(cfg)
%POWER_SIM  Closed-loop mission simulation -> motor thrust, electrical power, battery use.
%   cfg from mission_params (default). The flight itself is the project's one mission
%   simulation, dynamics_control/quadrotor_gnc_2/motorf_robust/SimulateMission.m (also
%   used by D&C's main_motorf_robust): D&C ClosedLoopController -> mixer -> motor lag ->
%   RobustQuadrotorEOM with wind/gust drag, RK4 at cfg.psim.dt, one run per cfg.cases
%   (truth, colored noise, or the ESKF estimate). This function adds the power model:
%   P = P_hover*(f/f_hover)^n per motor, fit to Weight and Power.xlsx at cfg.mass (interpolated between rows).
%   Figures and a CSV go to the repo's figures/5_power_battery/.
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
    P.kT = cfg.motor.kT;

    % Controller: D&C's body-tilt cascade (dynamics_control/quadrotor_gnc_2/control/
    % ClosedLoopController.m) with D&C's tuned gains (the GB block in run_all_designs.m),
    % flown in 'velocity' mode exactly as D&C's main_motorf_robust builds it.
    dc_dir = fullfile(fileparts(fileparts(this_dir)), 'dynamics_control', 'quadrotor_gnc_2');
    mf_dir = fullfile(dc_dir, 'motorf_robust');
    addpath(fullfile(dc_dir, 'control'), fullfile(dc_dir, 'mixing'), fullfile(dc_dir, 'analysis'), mf_dir);
    S_dc = LoadRunAllSettings(dc_dir);
    ref0 = S_dc.GB;
    ref0.x_mode = 'velocity';  ref0.y_mode = 'velocity';  ref0.z_mode = 'velocity';
    ref0.vx = 0;  ref0.vy = 0;  ref0.vz = 0;
    ref0.x  = 0;  ref0.y  = 0;  ref0.z  = 0;
    ref0.psi = 0;                                         % yaw held North
    ref0.u_max = cfg.ctrl.v_cap;  ref0.v_max = cfg.ctrl.v_cap;  ref0.w_max = cfg.ctrl.v_cap;
    ref0.acc_ff = cfg.ctrl.acc_ff;
    ref0.progress = cfg.ctrl.progress;  ref0.speed_cap = cfg.ctrl.v_cap;
    ic = cfg.psim.plot_case;

    %% Mission reference: D&C's LoadMission 'gn', planned from this cfg
    [Md, t_mis_end] = LoadMission(struct('mission', 'gn', 'stop_after_landing', true), mf_dir, cfg);
    M.stage_names = Md.stage_names;                       % G&N field names for the plots
    M.t_s = Md.t;
    M.p_m = Md.pos;
    M.v_mps = Md.vel;
    M.a_mps2 = Md.acc;
    M.stage = Md.stage;

    %% Power curve through the sheet's hover and 1.5x-hover points
    % Sheet3 columns: AUW, hover gf/rotor, 1.5x gf/rotor, hover W x4, 1.5x W x4, battery g
    PW.xlsx = cfg.power.xlsx;
    PW.AUW_kg = cfg.mass;
    sheet = readcell(PW.xlsx, 'Sheet', 'Sheet3');
    tab = cell2mat(sheet(6:end, 1:6));
    tab = tab(all(isfinite(tab), 2), :);

    % Linear interpolation between the sheet's AUW rows (exact when cfg.mass is a row)
    if PW.AUW_kg < min(tab(:, 1)) || PW.AUW_kg > max(tab(:, 1))
        error('power_sim:AUW', 'cfg.mass = %g kg is outside %s Sheet3 (%g to %g kg)', ...
              PW.AUW_kg, PW.xlsx, min(tab(:, 1)), max(tab(:, 1)));
    end

    row = interp1(tab(:, 1), tab, PW.AUW_kg, 'linear');
    if ~any(abs(tab(:, 1) - PW.AUW_kg) < 1e-6)
        fprintf('Power sheet: AUW %.3f kg interpolated between rows\n', PW.AUW_kg);
    end

    PW.f_hover_N = row(2)*9.80665e-3;
    PW.P_hover_W = row(4)/4;
    PW.n = log(row(5)/row(4))/log(row(3)/row(2));
    PW.avionics_W = sheet{2, 2};
    if isfield(cfg, 'power') && isfield(cfg.power, 'avionics_W')
        PW.avionics_W = cfg.power.avionics_W;       % mission_params value overrides the sheet
    end
    PW.V_nom_V = cfg.battery.cells*cfg.battery.V_cell;
    PW.Q_mAh = cfg.battery.capacity_mAh;
    PW.usable = cfg.battery.usable;
    PW.E_batt_Wh = PW.Q_mAh/1000*PW.V_nom_V*PW.usable;

    %% Fly every case: SimulateMission.m (the same simulation as D&C's main_motorf_robust)
    SIM.dt = cfg.psim.dt;
    SIM.t_end = cfg.psim.t_end;
    sim_res = SimulateMission(P, ref0, Md, t_mis_end, cfg.wind, cfg.noise, cfg.eskf, cfg.cases, SIM);
    f_hover_N = P.m*P.g/4;

    %% Results in G&N form + power and battery
    % Each case has its own time grid (the reference can run behind the clock: cfg.ctrl.progress);
    % the mission stage at each step follows the reference time tau.
    results = struct([]);

    for c = 1:numel(sim_res)
        S = sim_res(c);
        t_s = S.t;
        stg = interp1(M.t_s, M.stage, min(S.tau, M.t_s(end)), 'previous');
        stg(S.tau > M.t_s(end)) = 6;
        R = struct();
        R.name = S.name;
        R.t_s = t_s;
        R.tau_s = S.tau;                                    % reference (mission) time
        R.stage = stg;
        R.slip_s = S.slip_s;                                % s, mission finished this much late
        R.xtrack_m = S.xtrack;                              % m, error across the path direction
        R.X = [S.X(:, 1:12), S.X(:, 19:23), S.X(:, 24:27)];   % [x12; 5 integrals; 4 motor thrusts]
        R.f_N = S.Fa;
        R.f_cmd_N = S.Fcmd;
        R.p_ref_m = S.Pref;
        R.wind_mps = S.wind;
        R.est_err = S.est_err;                              % [p att v_body w_body] seen - truth
        R.sens = S.sens;
        R.eskf = S.eskf;
        R.f_peak_N = S.f_peak;
        R.f_min_N = S.f_min;
        R.pct_max = S.pct_max;
        R.sat_pct = S.sat_pct;
        R.dF_max_N = S.dF_max;
        R.dF_rms_N = S.dF_rms;
        R.tilt_max_deg = S.tilt_max;
        R.e_xy_max_m = S.herr_max;
        R.e_z_max_m = S.zerr_max;
        R.P_motor_W = motor_power(R.f_N, PW.f_hover_N, PW.P_hover_W, PW.n);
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

    for c = 1:numel(results)
        E = results(c).est_err(results(c).t_s >= 5, :);     % skip filter convergence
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
    fprintf('%-24s %8s %8s %8s %8s %9s %9s %7s\n', 'Case', 'avg', 'peak', 'energy', 'used', 'left', 'endurance', 'slip');
    fprintf('%-24s %8s %8s %8s %8s %9s %9s %7s\n', '', '[W]', '[W]', '[Wh]', '[mAh]', '[mAh]', '[min]', '[s]');

    for c = 1:numel(results)
        R = results(c);
        P_avg_W = R.E_Wh(end)*3600/R.t_s(end);
        fprintf('%-24s %8.1f %8.1f %8.2f %8.0f %9.0f %9.1f %7.1f\n', R.name, P_avg_W, max(R.P_W), R.E_Wh(end), ...
                R.Q_used_mAh(end), R.Q_rem_mAh(end), 60*PW.E_batt_Wh/P_avg_W, R.slip_s);
    end

    fprintf('\nEnergy by stage [Wh] (%s):\n', results(ic).name);
    stage_lbl = [M.stage_names, {'settle'}];

    for s = 1:6
        fprintf('  %-8s %6.2f\n', stage_lbl{s}, results(ic).E_stage_Wh(s));
    end

    %% Figures and CSV
    fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '5_power_battery');
    if isfield(cfg.run, 'fig_sub')
        fig_dir = fullfile(fig_dir, cfg.run.fig_sub);
    end

    if ~exist(fig_dir, 'dir')
        mkdir(fig_dir);
    end

    save_png = cfg.run.save_figs;
    plot_motor_forces(results, ic, P, fig_dir, save_png);
    plot_mission_power(results, ic, M, results(ic).stage, PW, fig_dir, save_png);
    plot_mission_tw(results, ic, M, results(ic).stage, P, fig_dir, save_png);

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
