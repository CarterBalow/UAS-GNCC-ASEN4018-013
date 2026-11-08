% Mission run: gn_init config -> boustrophedon search -> smoothed flight stages -> plots.
clear; clc; close all;

addpath(fullfile(fileparts(mfilename('fullpath')), 'gn'));
gn_init;                     % -> cfg (inputs: mission_params.m)
random_aoi = cfg.run.random_aoi;
area_m = cfg.run.area_m;
start_dist_m = cfg.run.start_dist_m;
z_exag = cfg.run.z_exag;
height_m = cfg.altitude;
v_max_mps = cfg.vNom;
a_max_mps2 = cfg.aNom;
dt_s = cfg.ctrlTs;
start_ne_m = cfg.home(1:2);
area_lo = [0; 0];

if random_aoi
    while true                                % redraw until the shape plans enough lanes
        nv = randi([4 12]);
        ang = (0:nv-1)/nv*2*pi + rand(1, nv)*2*pi/nv*0.8;
        r = 0.35 + 0.65*rand(1, nv);
        xy = [r.*cos(ang); r.*sin(ang)];
        xy = xy ./ (max(xy, [], 2) - min(xy, [], 2)) .* cfg.run.random_aoi_size .* (0.9 + 0.2*rand(2, 1));   % +/-10%
        xy = xy - min(xy, [], 2);
        cfg_try = cfg;
        cfg_try.aoiPoly = xy;
        cfg_try.run.marker = false;
        [~, ~, ~, ~, ~, plan_try] = gn_build_mission(cfg_try);
        if plan_try.info.n_lanes >= cfg.run.min_lanes
            break
        end
    end
    poly_ne_m = xy + rand(2, 1) .* (area_m - max(xy, [], 2));

    while true
        start_ne_m = area_m * rand(2, 1);
        d = poly_dist(start_ne_m, poly_ne_m);
        if d >= start_dist_m(1) && d <= start_dist_m(2) && ...
                ~inpolygon(start_ne_m(1), start_ne_m(2), poly_ne_m(1, :), poly_ne_m(2, :))
            break
        end
    end
    area_lo = cfg.home(1:2) - start_ne_m;
    cfg.aoiPoly = poly_ne_m + area_lo;
    start_ne_m = cfg.home(1:2);
end

if cfg.run.marker && ~isfield(cfg.marker, 'ne')      % random marker inside the AOI
    aoi_m = plan.aoi_ne_m;
    if isfield(cfg, 'aoiPoly')
        aoi_m = cfg.aoiPoly;
    end
    lo_m = min(aoi_m, [], 2);
    hi_m = max(aoi_m, [], 2);
    cfg.marker.ne = lo_m + rand(2, 1).*(hi_m - lo_m);
    while ~inpolygon(cfg.marker.ne(1), cfg.marker.ne(2), aoi_m(1, :), aoi_m(2, :))
        cfg.marker.ne = lo_m + rand(2, 1).*(hi_m - lo_m);
    end
end

tic;
cfg_full = cfg;                              % main run: full search, no marker
cfg_full.run.marker = false;
[searchW, homeAir, entryPoint, lastPoint, mission, plan] = gn_build_mission(cfg_full);
t_ms = 1e3*toc;
poly_ne_m = plan.aoi_ne_m;
srch_ne_m = plan.search_ne_m;
buf_m = cfg.aoiBuffer * ~isequal(srch_ne_m, poly_ne_m);   % 0 when the planner skipped it
wp = plan.wp_ne_m;
typ = plan.wp_type;
n = plan.n_wp;
info = plan.info;
d = poly_dist(start_ne_m, poly_ne_m);
if ~random_aoi
    area_lo = floor(min([poly_ne_m, start_ne_m], [], 2)) - 2;
    area_m = ceil(max(max([poly_ne_m, start_ne_m], [], 2) - area_lo)) + 2;
end
wp_ned_m = [[start_ne_m; 0], [start_ne_m; -height_m], [wp(:, 2:n); -height_m*ones(1, n-1)], ...
    [start_ne_m; -height_m], [start_ne_m; 0]];

[t_s, p, v, a, stg] = fly_reference(mission, dt_s);
K = numel(t_s);
T_end = t_s(end);
t_stage = [arrayfun(@(s) t_s(find(stg == s, 1)), 1:5), T_end];
fprintf(['status %d | %d lanes | %d cells | heading %.1f deg | start %.2f m from area | %d transits outside\n' ...
    'mission %.1f s | path %.1f m | max |v| %.3f m/s | max |a| %.3f m/s^2 | plan %.1f ms\n'], ...
    info.status, info.n_lanes, info.n_cells, rad2deg(info.lane_heading_rad), d, info.n_transit_outside, ...
    T_end, sum(vecnorm(diff(p, 1, 2))), max(vecnorm(v)), max(vecnorm(a)), t_ms);

% Coverage of the AOI itself by the smoothed search track (camera footprint half-width)
cov = coverage_check(poly_ne_m, p(1:2, stg == 3), cfg.cameraFootprintWidth/2, cfg.cameraFootprintLength/2, mission.psi);
fprintf(['coverage %.2f%% of AOI | worst-case margin %.2f m (tracking error tolerated before a gap) | ' ...
    'buffer %.2g m | hardest point [N E] = [%.2f %.2f]\n'], cov.pct, cov.margin_m, buf_m, cov.worst_ne_m);

wp_plan = [wp(:, 1:n), start_ne_m];
typ_plan = [typ(1:n), 4];
fig0 = figure('Name', 'Waypoint Plan', 'NumberTitle', 'off'); hold on; grid on;
fig0.Theme = 'light';
plot3(area_lo(2) + [0 area_m area_m 0 0], area_lo(1) + [0 0 area_m area_m 0], zeros(1, 5), 'k-', 'LineWidth', 1, 'DisplayName', 'test area');
fill3(poly_ne_m(2, :), poly_ne_m(1, :), zeros(1, size(poly_ne_m, 2)), [0.85 0.9 1], 'EdgeColor', 'k', 'DisplayName', 'search area');
if buf_m > 0
    plot3(srch_ne_m(2, [1:end 1]), srch_ne_m(1, [1:end 1]), zeros(1, size(srch_ne_m, 2) + 1), 'k--', ...
          'DisplayName', sprintf('searched (+%.2g m across lanes)', buf_m));
end
plot3(start_ne_m([2 2]), start_ne_m([1 1]), [0 height_m], 'k:', 'LineWidth', 1.5, 'DisplayName', 'takeoff / landing');
names = {'transit', 'lane', 'connector', 'return'};
styles = {'r--', 'b-', 'g-', 'm--'};
for k = 1:4
    first = true;
    for i = 2:numel(typ_plan)
        if typ_plan(i) == k
            h = plot3(wp_plan(2, i-1:i), wp_plan(1, i-1:i), [height_m height_m], styles{k}, 'LineWidth', 1.5);
            if first
                h.DisplayName = names{k};
                first = false;
            else
                h.HandleVisibility = 'off';
            end
        end
    end
end
plot3(start_ne_m(2), start_ne_m(1), 0, 'ko', 'MarkerFaceColor', 'y', 'DisplayName', 'start / home');
plot3(wp_plan(2, :), wp_plan(1, :), zeros(1, numel(typ_plan)), '-', 'Color', [0.6 0.6 0.6], 'DisplayName', 'ground track');
xlabel('East [m]'); ylabel('North [m]'); zlabel('Altitude AGL [m]');
xlim(area_lo(2) + [0 area_m]); ylim(area_lo(1) + [0 area_m]); zlim([0 1.5*height_m]);
daspect([1 1 1/z_exag]); view(3);
title({'Waypoint plan (unsmoothed)', sprintf('3D (E, N, up), z x%d | FOV %.0f deg, %.0f%% overlap, h %.1f m, spacing %.2f m', ...
    z_exag, cfg.cameraCrossTrackFOV, 100*cfg.cameraLaneOverlap, height_m, cfg.laneSpacing)});
legend('Location', 'bestoutside');

fig = figure('Name', 'Smoothed Path', 'NumberTitle', 'off'); hold on; grid on;
fig.Theme = 'light';
plot3(area_lo(2) + [0 area_m area_m 0 0], area_lo(1) + [0 0 area_m area_m 0], zeros(1, 5), 'k-', 'LineWidth', 1, 'DisplayName', 'test area');
fill3(poly_ne_m(2, :), poly_ne_m(1, :), zeros(1, size(poly_ne_m, 2)), [0.85 0.9 1], 'EdgeColor', 'k', 'DisplayName', 'search area');
if buf_m > 0
    plot3(srch_ne_m(2, [1:end 1]), srch_ne_m(1, [1:end 1]), zeros(1, size(srch_ne_m, 2) + 1), 'k--', ...
          'DisplayName', sprintf('searched (+%.2g m across lanes)', buf_m));
end
plot3(wp_ned_m(2, :), wp_ned_m(1, :), -wp_ned_m(3, :), '--', 'Color', [0.6 0.6 0.6], 'DisplayName', 'waypoints');
plot3(p(2, :), p(1, :), -p(3, :), 'b-', 'LineWidth', 1.5, 'DisplayName', 'smoothed trajectory');
plot3(p(2, :), p(1, :), zeros(1, K), '-', 'Color', [0.6 0.6 0.6], 'DisplayName', 'ground track');
plot3(start_ne_m(2), start_ne_m(1), 0, 'ko', 'MarkerFaceColor', 'y', 'DisplayName', 'start / home');
xlabel('East [m]'); ylabel('North [m]'); zlabel('Altitude AGL [m]');
xlim(area_lo(2) + [0 area_m]); ylim(area_lo(1) + [0 area_m]); zlim([0 1.5*height_m]);
daspect([1 1 1/z_exag]); view(3);
title(sprintf('Mission, 3D (E, N, up), z x%d | FOV %.0f deg, %.0f%% overlap, h %.1f m, spacing %.2f m', ...
    z_exag, cfg.cameraCrossTrackFOV, 100*cfg.cameraLaneOverlap, height_m, cfg.laneSpacing));
legend('Location', 'bestoutside');

stage_names = {'takeoff', 'transit', 'search', 'return', 'landing'};
stage_colors = [0.5 0.5 0.5; 1 0 0; 0 0 1; 1 0 1; 0.2 0.2 0.2];
fig2 = figure('Name', 'Speed & Accel', 'NumberTitle', 'off');
fig2.Theme = 'light';
for sp = 1:2
    subplot(2, 1, sp); hold on; grid on;
    for j = 1:5
        xregion(t_stage(j), t_stage(j+1), 'FaceColor', stage_colors(j, :), 'FaceAlpha', 0.08, ...
            'DisplayName', stage_names{j});
        lbl = '';
        if sp == 1
            lbl = stage_names{j};
        end
        xline(t_stage(j), ':', lbl, 'Color', stage_colors(j, :), 'LabelVerticalAlignment', 'bottom', ...
            'LabelOrientation', 'aligned', 'HandleVisibility', 'off');
    end
    if sp == 1
        plot(t_s, vecnorm(v), 'b-', 'LineWidth', 1.2, 'DisplayName', '|v|');
        yline(v_max_mps, 'r--', 'DisplayName', 'v_{nom}');
        ylabel('Speed [m/s]'); ylim([0 1.2*v_max_mps]);
        title('Reference speed and acceleration by flight stage (NED)');
    else
        plot(t_s, vecnorm(a), 'b-', 'LineWidth', 1.2, 'DisplayName', '|a|');
        yline(a_max_mps2, 'r--', 'DisplayName', 'a_{nom}');
        xlabel('Time [s]'); ylabel('Acceleration [m/s^2]'); ylim([0 1.2*a_max_mps2]);
    end
    xlim([0 T_end]);
    legend('Location', 'eastoutside');
end

axis_names = {'x (N)', 'y (E)', 'z (D)'};
axis_colors = [0 0.45 0.74; 0.85 0.33 0.1; 0.47 0.67 0.19];
fig3 = figure('Name', 'NED Vel & Accel', 'NumberTitle', 'off');
fig3.Theme = 'light';
for sp = 1:2
    subplot(2, 1, sp); hold on; grid on;
    for j = 1:5
        xregion(t_stage(j), t_stage(j+1), 'FaceColor', stage_colors(j, :), 'FaceAlpha', 0.08, ...
            'HandleVisibility', 'off');
        xline(t_stage(j), ':', 'Color', stage_colors(j, :), 'HandleVisibility', 'off');
    end
    for c = 1:3
        if sp == 1
            plot(t_s, v(c, :), '-', 'Color', axis_colors(c, :), 'LineWidth', 1.2, 'DisplayName', ['v_' axis_names{c}]);
        else
            plot(t_s, a(c, :), '-', 'Color', axis_colors(c, :), 'LineWidth', 1.2, 'DisplayName', ['a_' axis_names{c}]);
        end
    end
    if sp == 1
        yline([-v_max_mps v_max_mps], 'r--', 'HandleVisibility', 'off');
        ylabel('Velocity [m/s]'); ylim(1.2*[-v_max_mps v_max_mps]);
        title('Reference velocity and acceleration components (NED)');
    else
        yline([-a_max_mps2 a_max_mps2], 'r--', 'HandleVisibility', 'off');
        xlabel('Time [s]'); ylabel('Acceleration [m/s^2]'); ylim(1.2*[-a_max_mps2 a_max_mps2]);
    end
    xlim([0 T_end]);
    legend('Location', 'eastoutside');
end

% Top-down waypoints vs smoothed path, same window on both, zoomed to the searched area
ext_ne = [srch_ne_m, wp_plan(:, ismember(typ_plan, [2 3])), p(1:2, stg == 3)];
lo = min(ext_ne, [], 2) - 0.5;
hi = max(ext_ne, [], 2) + 0.5;
fig4 = figure('Name', 'Waypoints vs Smoothed', 'NumberTitle', 'off');
fig4.Theme = 'light';
tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for sp = 1:2
    nexttile; hold on; grid on; box on;
    fill(poly_ne_m(2, :), poly_ne_m(1, :), [0.85 0.9 1], 'EdgeColor', 'k', 'DisplayName', 'search area');
    if buf_m > 0
        plot(srch_ne_m(2, [1:end 1]), srch_ne_m(1, [1:end 1]), 'k--', ...
             'DisplayName', sprintf('searched (+%.2g m across lanes)', buf_m));
    end
    if sp == 1
        for k = 1:4
            first = true;
            for i = 2:numel(typ_plan)
                if typ_plan(i) == k
                    h = plot(wp_plan(2, i-1:i), wp_plan(1, i-1:i), styles{k}, 'LineWidth', 1.5);
                    if first
                        h.DisplayName = names{k};
                        first = false;
                    else
                        h.HandleVisibility = 'off';
                    end
                end
            end
        end
        plot(wp_plan(2, :), wp_plan(1, :), 'k.', 'MarkerSize', 10, 'DisplayName', 'waypoints');
        title(sprintf('Unsmoothed waypoints (%d)', numel(typ_plan)));
    else
        plot(wp_plan(2, :), wp_plan(1, :), '--', 'Color', [0.6 0.6 0.6], 'DisplayName', 'waypoints');
        for s = 2:4
            plot(p(2, stg == s), p(1, stg == s), '-', 'Color', stage_colors(s, :), 'LineWidth', 1.5, ...
                 'DisplayName', ['smoothed ' stage_names{s}]);
        end
        title(sprintf('Smoothed path (v %.2g m/s, a %.2g m/s^2)', v_max_mps, a_max_mps2));
    end
    xlabel('East [m]'); ylabel('North [m]');
    xlim([lo(2) hi(2)]); ylim([lo(1) hi(1)]); daspect([1 1 1]);
    legend('Location', 'southoutside', 'NumColumns', 2);
end

% Marker scenario on the same AOI: stop, fly to above the marker, hover, return
if cfg.run.marker
    [~, ~, ~, ~, mission_m] = gn_build_mission(cfg);
    [t_m, p_m, ~, ~, stg_m] = fly_reference(mission_m, dt_s);
    seen_marker = isfinite(mission_m.halt.t0);
    stop_ne_m = mission_m.halt.p1(1:2);              % braked to rest here
    hover_ne_m = mission_m.p_end(1:2, 3);            % then hovered above the marker
    title_m = 'Marker not seen';
    if seen_marker
        title_m = sprintf('Marker found (mission %.1f s)', t_m(end));
        fprintf('marker [N E] = [%.2f %.2f] seen %.1f s into search | stopped at [%.2f %.2f], flew %.2f m (%.1f s) to above it | hover %.1f s | mission %.1f s vs %.1f s full\n', ...
            cfg.marker.ne, mission_m.halt.t0, stop_ne_m, mission_m.halt.L, mission_m.halt.t_go, cfg.marker.hover_s, t_m(end), T_end);
    else
        fprintf('marker [N E] = [%.2f %.2f] never came into view\n', cfg.marker.ne);
    end

    fig5 = figure('Name', 'Full Search vs Marker', 'NumberTitle', 'off');
    fig5.Theme = 'light';
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    lanes = find(typ(3:n) == 2) + 2;                 % waypoints that end a lane
    lane_t = mission.search.t_wp([lanes - 2; lanes - 1]);
    aoi_ps = polyshape(poly_ne_m(2, :), poly_ne_m(1, :), 'Simplify', true);
    tracks = {p, p_m};
    stages = {stg, stg_m};
    titles = {sprintf('Full search (mission %.1f s)', T_end), title_m};
    seen = cell(1, 2);
    over = cell(1, 2);
    for sp = 1:2
        [seen{sp}, over{sp}] = camera_swath(tracks{sp}(1:2, stages{sp} == 3), lane_t, dt_s, ...
            cfg.cameraFootprintWidth/2, cfg.cameraFootprintLength/2, mission.psi);
    end
    [box_e, box_n] = boundingbox(seen{1});           % same window on both, sized to the full view
    for sp = 1:2
        nexttile; hold on; grid on; box on;
        plot(seen{sp}, 'FaceColor', [0.86 0.93 0.84], 'FaceAlpha', 1, 'EdgeColor', 'none', 'DisplayName', 'camera view');
        if over{sp}.NumRegions > 0
            plot(over{sp}, 'FaceColor', [0.62 0.80 0.62], 'FaceAlpha', 1, 'EdgeColor', 'none', 'DisplayName', 'lane overlap');
        end
        plot(poly_ne_m(2, [1:end 1]), poly_ne_m(1, [1:end 1]), 'k-', 'LineWidth', 1.2, 'DisplayName', 'search area');
        for s = 2:4
            plot(tracks{sp}(2, stages{sp} == s), tracks{sp}(1, stages{sp} == s), '-', 'Color', stage_colors(s, :), ...
                 'LineWidth', 1.5, 'DisplayName', stage_names{s});
        end
        plot(cfg.marker.ne(2), cfg.marker.ne(1), 'kp', 'MarkerFaceColor', [1 0.6 0], 'MarkerSize', 13, 'DisplayName', 'marker');
        if sp == 2 && seen_marker
            plot(stop_ne_m(2), stop_ne_m(1), 'ks', 'MarkerFaceColor', 'c', 'MarkerSize', 8, 'DisplayName', 'brake stop');
            plot(hover_ne_m(2), hover_ne_m(1), 'ko', 'MarkerSize', 12, 'LineWidth', 1.5, 'DisplayName', 'hover above marker');
        end
        xlabel('East [m]'); ylabel('North [m]');
        xlim([min(lo(2), box_e(1)) - 0.2, max(hi(2), box_e(2)) + 0.2]);
        ylim([min(lo(1), box_n(1)) - 0.2, max(hi(1), box_n(2)) + 0.2]);
        daspect([1 1 1]);
        title({titles{sp}, sprintf('%.0f%% of AOI seen', 100*area(intersect(seen{sp}, aoi_ps))/area(aoi_ps))});
        legend('Location', 'southoutside', 'NumColumns', 2);
    end
end

if cfg.run.simulink
    out = sim('gncc_uav_toolbox', 'StopTime', num2str(T_end + 60));
    ph = out.phaseLog;
    t_done = ph.Time(find(squeeze(ph.Data) == 6, 1));
    fprintf('Simulink: complete (phase 6) at %s s | reference mission %.1f s\n', num2str(t_done), T_end);
    if any(strcmp(out.who, 'posLog'))
        ps = squeeze(out.posLog.Data);
        if size(ps, 1) ~= 3
            ps = ps.';
        end
        figure(fig);
        plot3(ps(2, :), ps(1, :), -ps(3, :), 'r-', 'LineWidth', 1.2, 'DisplayName', 'Simulink flown');
    end
end

if cfg.run.save_figs
    fig_dir = fullfile(fileparts(mfilename('fullpath')), 'gn', 'figures');
    figs = [fig0, fig, fig2, fig3, fig4];
    files = {'waypoint_plan.png', 'smoothed_path.png', 'speed_accel.png', 'ned_vel_accel.png', 'waypoints_vs_smoothed.png'};
    if cfg.run.marker
        figs(end + 1) = fig5;
        files{end + 1} = 'full_vs_marker.png';
    end
    for k = 1:numel(figs)
        figure(figs(k));
        SaveCurrentFigure(fig_dir, files{k});
    end
end

if cfg.run.power
    power_results = main_motorf_robust(cfg_full);
    if cfg.run.marker
        fprintf('\n=== Marker scenario ===\n');
        cfg_m = cfg;
        cfg_m.run.noise_figs = false;
        cfg_m.run.fig_sub = 'marker';                % own folder, so the full-search PNGs stay
        figs_full = findall(0, 'Type', 'figure');
        marker_results = main_motorf_robust(cfg_m);
        figs_m = findall(0, 'Type', 'figure');
        figs_m = figs_m(~ismember([figs_m.Number], [figs_full.Number]));
        for k = 1:numel(figs_m)
            figs_m(k).Name = ['Marker - ' figs_m(k).Name];
        end
    end
end

% Shortest distance from point p to the polygon boundary.
function d = poly_dist(p, poly)
    A = poly;
    B = poly(:, [2:end 1]);
    AB = B - A;
    s = max(0, min(1, sum((p - A).*AB, 1) ./ sum(AB.^2, 1)));
    d = min(vecnorm(p - (A + AB.*s)));
end

% Sample a mission's reference from takeoff to landed.
function [t_s, p, v, a, stg] = fly_reference(mission, dt_s)
    clear mission_sequencer
    K = ceil((sum(mission.T) + 10) / dt_s);
    t_s = (0:K-1) * dt_s;
    p = zeros(3, K); v = p; a = p;
    stg = zeros(1, K);
    p_meas = mission.home_ned_m;
    for i = 1:K
        [stg(i), t_in] = mission_sequencer(mission, t_s(i), true, p_meas);
        [p(:, i), v(:, i), a(:, i)] = mission_eval(mission, stg(i), t_in);
        p_meas = p(:, i);
        if stg(i) == 6
            break
        end
    end
    t_s = t_s(1:i); p = p(:, 1:i); v = v(:, 1:i); a = a(:, 1:i); stg = stg(1:i);
end

% Rectangular camera view along a search track: seen = everything in view, overlap = seen
% from two lanes. lane_t 2xL [start; end] s of each lane since the search began; the track
% is sampled at dt_s. half_w across and half_l along the lanes, at heading psi.
function [seen, overlap] = camera_swath(track_ne, lane_t, dt_s, half_w, half_l, psi)
    u = [cos(psi); sin(psi)];
    w = [-sin(psi); cos(psi)];
    c = half_l*u*[1 1 -1 -1] + half_w*w*[1 -1 -1 1];     % footprint corners about the camera
    seen = swept_rect(track_ne, c);
    N = size(track_ne, 2);
    L = polyshape.empty;
    for i = 1:size(lane_t, 2)
        k = round(lane_t(1, i)/dt_s) + 1 : min(round(lane_t(2, i)/dt_s) + 1, N);
        if numel(k) >= 2
            L(end + 1) = swept_rect(track_ne(:, k), c);  %#ok<AGROW>
        end
    end
    overlap = polyshape();
    for i = 1:numel(L)
        for j = i+1:numel(L)
            overlap = union(overlap, intersect(L(i), L(j)));
        end
    end
end

% Area swept by footprint corners c moving along track tr (polyshape in East, North).
function s = swept_rect(tr, c)
    tr = tr(:, unique([1:20:size(tr, 2), size(tr, 2)]));
    tr = tr(:, [true, vecnorm(diff(tr, 1, 2)) > 1e-6]);
    P = polyshape.empty;
    K = size(tr, 2);
    for k = 1:max(K - 1, 1)                              % one position still gets one piece
        q = [tr(:, k) + c, tr(:, min(k + 1, K)) + c];
        h = convhull(q(2, :), q(1, :), 'Simplify', true);
        P(k) = polyshape(q(2, h(1:end-1)), q(1, h(1:end-1)), 'Simplify', false);
    end
    s = union(P);
end
