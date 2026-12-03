%MISSION_STATS  Search-time and tracking-error statistics over random AOIs (inputs: mission_params).
%   Planner only, n_plan AOIs: search and mission time for a full search and with the
%   marker found (sighting, stop, leg to the marker, hover). Closed loop, first n_pow AOIs
%   in every power_sim case: per-run max horizontal tracking error while moving
%   (reference speed > v_min), split by reference curvature kappa = |v x a|/|v|^3 into
%   straight (kappa < kap_line) and curved (kappa > kap_curve) flight.
clear;
clc;
close all;

n_plan    = 300;      % AOIs for the search-time stats
n_pow     = 30;       % AOIs also flown in the closed-loop sim
seed      = 42;       % AOI / marker draws
v_min     = 0.05;     % m/s, slower counts as stopped
kap_line  = 0.05;     % 1/m, straight: radius > 20 m
kap_curve = 0.5;      % 1/m, curve: radius < 2 m (turn arcs are v^2/a = 0.675 m)

root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root, 'gn'), fullfile(root, 'power'));
base = mission_params();
base.run.save_figs  = false;
base.run.noise_figs = false;
base.run.fig_sub    = '_mission_stats_tmp';   % power_sim writes a CSV here; removed at the end
n_pow = min(n_pow, n_plan);

%% Search times (planner)
rng(seed, 'twister');
T_search_s = nan(n_plan, 1);
T_search_mk_s = T_search_s;
T_seen_s = T_search_s;
T_mission_s = T_search_s;
T_mission_mk_s = T_search_s;
n_lanes = T_search_s;
cov_pct = T_search_s;
cov_margin_m = T_search_s;
cfgs = cell(n_plan, 1);

for i = 1:n_plan
    cfg = random_aoi(base);
    cfg.marker.ne = random_marker(cfg.aoiPoly);
    cfgs{i} = cfg;
    c0 = cfg;
    c0.run.marker = false;
    [~, ~, ~, ~, m0, pl] = gn_build_mission(c0);
    c1 = cfg;
    c1.run.marker = true;
    [~, ~, ~, ~, m1] = gn_build_mission(c1);
    T_search_s(i) = m0.T(3);
    T_mission_s(i) = sum(m0.T);
    n_lanes(i) = pl.info.n_lanes;
    T_search_mk_s(i) = m1.T(3);
    T_mission_mk_s(i) = sum(m1.T);
    T_seen_s(i) = m1.halt.t0;                   % Inf: marker never in view
    [~, p0, ~, ~, s0] = sample_mission(m0, cfg.ctrlTs);   % coverage of the planned search track
    cv = coverage_check(cfg.aoiPoly, p0(1:2, s0 == 3), cfg.cameraFootprintWidth/2, cfg.cameraFootprintLength/2, m0.psi);
    cov_pct(i) = cv.pct;
    cov_margin_m(i) = cv.margin_m;              % tracking error tolerated before a gap opens
end

seen = isfinite(T_seen_s);

fprintf('=== %d random AOIs (%gx%g m nominal, >= %d lanes, %g s hover) ===\n', ...
        n_plan, base.run.random_aoi_size, base.run.min_lanes, base.marker.hover_s);
fprintf('lanes                       : mean %.2f (min %d, max %d)\n', mean(n_lanes), min(n_lanes), max(n_lanes));
print_stat('search time, full search', T_search_s, 's');
print_stat('search time, marker found', T_search_mk_s(seen), 's');
print_stat('  time to marker sighting', T_seen_s(seen), 's');
print_stat('  marker search minus hover', T_search_mk_s(seen) - base.marker.hover_s, 's');
print_stat('mission time, full search', T_mission_s, 's');
print_stat('mission time, marker found', T_mission_mk_s(seen), 's');
fprintf('marker never seen           : %d of %d\n', sum(~seen), n_plan);
fprintf('AOI coverage                : min %.2f%% (%d of %d at 100%%)\n', min(cov_pct), sum(cov_pct >= 100 - 1e-9), n_plan);
fprintf('cross-track error tolerated by lane overlap : worst %.3f m (mean %.3f m)\n', min(cov_margin_m), mean(cov_margin_m));

%% Tracking error (closed-loop sim, every case in mission_params)
if n_pow > 0
    nc = numel(base.cases);
    e_line_m = nan(n_pow, nc);
    e_curve_m = e_line_m;
    e_all_m = e_line_m;
    e_z_m = e_line_m;          % max vertical tracking error
    v_axis_mps = nan(n_pow, nc, 3);  % max |v_N|, |v_E|, |v_D|
    v_mag_mps = e_line_m;      % max speed magnitude
    e_3d_m = e_line_m;         % max 3-D tracking error, whole flight
    e_land_m = e_line_m;       % horizontal error at touchdown
    e_xline_m = e_line_m;      % max cross-track error on straights (distance across the path)
    slip_s = e_line_m;         % schedule slip: reference finished this much after the clock
    alt_m = e_line_m;          % max altitude
    E_Wh = e_line_m;           % mission energy
    T_run_s = e_line_m;        % simulated mission length
    fprintf('\nClosed-loop runs: ');

    for i = 1:n_pow
        cfg = cfgs{i};
        cfg.run.marker = false;
        cfg.wind.seed = 100 + i;                       % new disturbances each run
        cfg.eskf.seed = 200 + i;
        [~, ~, ~, ~, mission] = gn_build_mission(cfg);
        [t_ref_s, ~, v_ref, a_ref] = sample_mission(mission, cfg.ctrlTs);
        v_h_mps = vecnorm(v_ref(1:2, :)).';
        kap = zeros(size(v_h_mps));
        mv = v_h_mps > 1e-6;
        kap(mv) = abs(v_ref(1, mv).*a_ref(2, mv) - v_ref(2, mv).*a_ref(1, mv)).'./v_h_mps(mv).^3;
        evalc('R = power_sim(cfg);');
        close all

        for c = 1:nc
            t_s = R(c).t_s;
            tau = min(R(c).tau_s, t_ref_s(end));          % reference time (behind t when the reference waits)
            kk = interp1(t_ref_s, kap, tau, 'previous');
            vv = interp1(t_ref_s, v_h_mps, tau, 'previous');
            e_m = vecnorm(R(c).X(:, 1:2) - R(c).p_ref_m(:, 1:2), 2, 2);
            moving = vv > v_min;
            e_line_m(i, c) = max(e_m(moving & kk < kap_line));
            e_xline_m(i, c) = max(R(c).xtrack_m(moving & kk < kap_line));
            slip_s(i, c) = R(c).slip_s;
            e_curve_m(i, c) = max(e_m(moving & kk > kap_curve));
            e_all_m(i, c) = max(e_m);
            X = R(c).X;
            e_z_m(i, c) = max(abs(X(:, 3) - R(c).p_ref_m(:, 3)));
            vN = zeros(size(X, 1), 3);
            for k = 1:size(X, 1), vN(k, :) = (eskf16_euler2dcm(X(k, 4:6).')*X(k, 7:9).').'; end
            v_axis_mps(i, c, :) = max(abs(vN), [], 1);
            v_mag_mps(i, c) = max(vecnorm(vN, 2, 2));
            e_3d_m(i, c) = max(vecnorm(X(:, 1:3) - R(c).p_ref_m(:, 1:3), 2, 2));
            e_land_m(i, c) = norm(X(end, 1:2) - R(c).p_ref_m(end, 1:2));   % horizontal miss at touchdown
            alt_m(i, c) = max(-X(:, 3));
            E_Wh(i, c) = R(c).E_Wh(end);
            T_run_s(i, c) = t_s(end);
        end

        fprintf('%d ', i);
    end

    fprintf('\n');
    tmp = fullfile(fileparts(root), 'figures', '5_power_battery', base.run.fig_sub);

    if exist(tmp, 'dir')
        rmdir(tmp, 's');
    end

    fprintf('\n=== Max horizontal tracking error, %d closed-loop runs (per-run max, mean +- std) ===\n', n_pow);
    fprintf('%-28s %15s %15s %15s\n', 'case', 'straight [m]', 'curve [m]', 'overall [m]');

    for c = 1:nc
        fprintf('%-28s %7.3f +- %.3f %7.3f +- %.3f %7.3f +- %.3f\n', base.cases(c).name, ...
                mean(e_line_m(:, c)), std(e_line_m(:, c)), mean(e_curve_m(:, c)), std(e_curve_m(:, c)), ...
                mean(e_all_m(:, c)), std(e_all_m(:, c)));
    end

    fprintf('\n=== Worst case over the %d closed-loop runs (max of the per-run values) ===\n', n_pow);
    fprintf('%-28s %9s %9s %9s %9s %9s %9s %21s %7s %8s %9s %6s\n', 'case', 'straight', 'xtrk str', 'curve', 'vertical', ...
            '3-D all', 'landing', 'max |vN| |vE| |vD|', '|v|', 'alt', 'energy', 'slip');
    fprintf('%-28s %9s %9s %9s %9s %9s %9s %21s %7s %8s %9s %6s\n', '', '[m]', '[m]', '[m]', '[m]', '[m]', '[m]', '[m/s]', ...
            '[m/s]', '[m]', '[Wh]', '[s]');
    for c = 1:nc
        fprintf('%-28s %9.3f %9.3f %9.3f %9.3f %9.3f %9.3f %6.3f %6.3f %6.3f %7.3f %8.3f %9.2f %6.1f\n', base.cases(c).name, ...
                max(e_line_m(:, c)), max(e_xline_m(:, c)), max(e_curve_m(:, c)), max(e_z_m(:, c)), max(e_3d_m(:, c)), ...
                max(e_land_m(:, c)), squeeze(max(v_axis_mps(:, c, :), [], 1)), max(v_mag_mps(:, c)), max(alt_m(:, c)), ...
                max(E_Wh(:, c)), max(slip_s(:, c)));
    end
    fprintf('(straight = distance to the reference point; xtrk str = distance across the path on straights;\n');
    fprintf(' slip = how much later than planned the mission finished)\n');
    [~, iw] = max(e_line_m(:, nc));
    fprintf('Worst straight-path run for "%s": AOI %d (%.3f m); median over runs %.3f m\n', base.cases(nc).name, iw, ...
            e_line_m(iw, nc), median(e_line_m(:, nc)));
    P_avg_W = max(E_Wh(:)./T_run_s(:))*3600;
    T_long_s = max(T_mission_s) + max(slip_s(:));
    fprintf('Longest planned mission (%.1f s) + worst slip (%.1f s) at the highest average power (%.0f W): %.1f Wh\n', ...
            max(T_mission_s), max(slip_s(:)), P_avg_W, T_long_s*P_avg_W/3600);
end

function print_stat(label, x, unit)
    fprintf('%-28s: mean %6.1f %s (median %.1f, range %.1f-%.1f)\n', label, mean(x), unit, median(x), min(x), max(x));
end
