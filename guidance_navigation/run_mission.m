%RUN_MISSION  Plan the mission, print a summary and plot it; optionally fly it in Simulink
%   and the power simulation, and fly the marker scenario. Inputs in mission_params.m.
clear;
clc;
close all;

addpath(fullfile(fileparts(mfilename('fullpath')), 'gn'));
gn_init;                                        % cfg and the Simulink workspace
height_m = cfg.altitude;
v_max_mps = cfg.vNom;
a_max_mps2 = cfg.aNom;
dt_s = cfg.ctrlTs;
z_exag = cfg.run.z_exag;
home_ne_m = cfg.home(1:2);

if cfg.run.random_aoi
    [cfg, area_lo_m] = random_aoi(cfg);
    area_m = cfg.run.area_m;
end

if cfg.run.marker && ~isfield(cfg.marker, 'ne')
    aoi_m = plan.aoi_ne_m;
    if isfield(cfg, 'aoiPoly')
        aoi_m = cfg.aoiPoly;
    end

    cfg.marker.ne = random_marker(aoi_m);
end

%% Plan (full search, no marker) and sample the reference
tic;
cfg_full = cfg;
cfg_full.run.marker = false;
[searchW, homeAir, entryPoint, lastPoint, mission, plan] = gn_build_mission(cfg_full);
t_plan_ms = 1e3*toc;
poly_ne_m = plan.aoi_ne_m;
srch_ne_m = plan.search_ne_m;
buf_m = cfg.aoiBuffer*~isequal(srch_ne_m, poly_ne_m);   % 0 when the planner skipped it
wp = plan.wp_ne_m;
typ = plan.wp_type;
n = plan.n_wp;
info = plan.info;
d_home_m = poly_dist(home_ne_m, poly_ne_m);

if ~cfg.run.random_aoi
    area_lo_m = floor(min([poly_ne_m, home_ne_m], [], 2)) - 2;
    area_m = ceil(max(max([poly_ne_m, home_ne_m], [], 2) - area_lo_m)) + 2;
end

wp_ned_m = [[home_ne_m; 0], [home_ne_m; -height_m], [wp(:, 2:n); -height_m*ones(1, n-1)], ...
            [home_ne_m; -height_m], [home_ne_m; 0]];
wp_plan = [wp(:, 1:n), home_ne_m];             % with the return leg
typ_plan = [typ(1:n), 4];

[t_s, p, v, a, stg] = sample_mission(mission, dt_s);

% Store the plan as CSV (UAS-GNCC-12.5): planner corners, smoothed waypoints for avionics, sampled reference
wp_kind = {'start', 'transit', 'lane', 'connector'};
wp_label = [{'home_ground', 'home_air'}, wp_kind(typ(2:n) + 1), {'home_air', 'home_ground'}];
write_mission_csv(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'figures', '1_mission_planning'), ...
                  wp_ned_m, wp_label, t_s, p, v, a, stg, mission.psi);
T_end_s = t_s(end);
t_stage_s = [arrayfun(@(s) t_s(find(stg == s, 1)), 1:5), T_end_s];
fprintf(['status %d | %d lanes | %d cells | heading %.1f deg | start %.2f m from area | %d transits outside\n' ...
         'mission %.1f s | path %.1f m | max |v| %.3f m/s | max |a| %.3f m/s^2 | plan %.1f ms\n'], ...
        info.status, info.n_lanes, info.n_cells, rad2deg(info.lane_heading_rad), d_home_m, info.n_transit_outside, ...
        T_end_s, sum(vecnorm(diff(p, 1, 2))), max(vecnorm(v)), max(vecnorm(a)), t_plan_ms);

cov = coverage_check(poly_ne_m, p(1:2, stg == 3), cfg.cameraFootprintWidth/2, cfg.cameraFootprintLength/2, mission.psi);
fprintf(['coverage %.2f%% of AOI | worst-case margin %.2f m (tracking error tolerated before a gap) | ' ...
         'buffer %.2g m | hardest point [N E] = [%.2f %.2f]\n'], cov.pct, cov.margin_m, buf_m, cov.worst_ne_m);

stage_names = {'takeoff', 'transit', 'search', 'return', 'landing'};
stage_colors = [0.5 0.5 0.5; 1 0 0; 0 0 1; 1 0 1; 0.2 0.2 0.2];
geom = sprintf('FOV %.0f deg, %.0f%% overlap, h %.1f m, spacing %.2f m', ...
               cfg.cameraCrossTrackFOV, 100*cfg.cameraLaneOverlap, height_m, cfg.laneSpacing);

%% 3D waypoint plan
fig_wp = new_figure('Waypoint Plan');
draw_aoi(poly_ne_m, srch_ne_m, buf_m, [area_lo_m; area_m]);
plot3(home_ne_m([2 2]), home_ne_m([1 1]), [0 height_m], 'k:', 'LineWidth', 1.5, 'DisplayName', 'takeoff / landing');
plot_wp_types(wp_plan, typ_plan, height_m);
plot3(home_ne_m(2), home_ne_m(1), 0, 'ko', 'MarkerFaceColor', 'y', 'DisplayName', 'start / home');
plot3(wp_plan(2, :), wp_plan(1, :), zeros(1, numel(typ_plan)), '-', 'Color', [0.6 0.6 0.6], 'DisplayName', 'ground track');
format_3d(area_lo_m, area_m, height_m, z_exag);
title({'Waypoint plan (unsmoothed)', sprintf('3D (E, N, up), z x%d | %s', z_exag, geom)});
legend('Location', 'bestoutside');

%% 3D smoothed path
fig_path = new_figure('Smoothed Path');
draw_aoi(poly_ne_m, srch_ne_m, buf_m, [area_lo_m; area_m]);
plot3(wp_ned_m(2, :), wp_ned_m(1, :), -wp_ned_m(3, :), '--', 'Color', [0.6 0.6 0.6], 'DisplayName', 'waypoints');
plot3(p(2, :), p(1, :), -p(3, :), 'b-', 'LineWidth', 1.5, 'DisplayName', 'smoothed trajectory');
plot3(p(2, :), p(1, :), zeros(1, numel(t_s)), '-', 'Color', [0.6 0.6 0.6], 'DisplayName', 'ground track');
plot3(home_ne_m(2), home_ne_m(1), 0, 'ko', 'MarkerFaceColor', 'y', 'DisplayName', 'start / home');
format_3d(area_lo_m, area_m, height_m, z_exag);
title(sprintf('Mission, 3D (E, N, up), z x%d | %s', z_exag, geom));
legend('Location', 'bestoutside');

%% Speed and acceleration by stage
fig_speed = new_figure('Speed & Accel');
for sp = 1:2
    subplot(2, 1, sp);
    hold on;
    grid on;
    shade_stages(t_stage_s, stage_colors, stage_names, true, sp == 1);

    if sp == 1
        plot(t_s, vecnorm(v), 'b-', 'LineWidth', 1.2, 'DisplayName', '|v|');
        yline(v_max_mps, 'r--', 'DisplayName', 'v_{nom}');
        ylabel('Speed [m/s]');
        ylim([0 1.2*v_max_mps]);
        title('Reference speed and acceleration by flight stage (NED)');
    else
        plot(t_s, vecnorm(a), 'b-', 'LineWidth', 1.2, 'DisplayName', '|a|');
        yline(a_max_mps2, 'r--', 'DisplayName', 'a_{nom}');
        xlabel('Time [s]');
        ylabel('Acceleration [m/s^2]');
        ylim([0 1.2*a_max_mps2]);
    end

    xlim([0 T_end_s]);
    legend('Location', 'eastoutside');
end

%% NED velocity and acceleration components
axis_names = {'x (N)', 'y (E)', 'z (D)'};
axis_colors = [0 0.45 0.74; 0.85 0.33 0.1; 0.47 0.67 0.19];
fig_ned = new_figure('NED Vel & Accel');

for sp = 1:2
    subplot(2, 1, sp);
    hold on;
    grid on;
    shade_stages(t_stage_s, stage_colors, stage_names, false, false);

    for c = 1:3
        if sp == 1
            plot(t_s, v(c, :), '-', 'Color', axis_colors(c, :), 'LineWidth', 1.2, 'DisplayName', ['v_' axis_names{c}]);
        else
            plot(t_s, a(c, :), '-', 'Color', axis_colors(c, :), 'LineWidth', 1.2, 'DisplayName', ['a_' axis_names{c}]);
        end
    end

    if sp == 1
        yline([-v_max_mps v_max_mps], 'r--', 'HandleVisibility', 'off');
        ylabel('Velocity [m/s]');
        ylim(1.2*[-v_max_mps v_max_mps]);
        title('Reference velocity and acceleration components (NED)');
    else
        yline([-a_max_mps2 a_max_mps2], 'r--', 'HandleVisibility', 'off');
        xlabel('Time [s]');
        ylabel('Acceleration [m/s^2]');
        ylim(1.2*[-a_max_mps2 a_max_mps2]);
    end

    xlim([0 T_end_s]);
    legend('Location', 'eastoutside');
end

%% Top down: waypoints vs. smoothed path, zoomed to the searched area
ext_ne_m = [srch_ne_m, wp_plan(:, ismember(typ_plan, [2 3])), p(1:2, stg == 3)];
lo_m = min(ext_ne_m, [], 2) - 0.5;
hi_m = max(ext_ne_m, [], 2) + 0.5;
fig_cmp = new_figure('Waypoints vs Smoothed');
tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

for sp = 1:2
    nexttile;
    hold on;
    grid on;
    box on;
    draw_aoi(poly_ne_m, srch_ne_m, buf_m, []);

    if sp == 1
        plot_wp_types(wp_plan, typ_plan, []);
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

    xlabel('East [m]');
    ylabel('North [m]');
    xlim([lo_m(2) hi_m(2)]);
    ylim([lo_m(1) hi_m(1)]);
    daspect([1 1 1]);
    legend('Location', 'southoutside', 'NumColumns', 2);
end

%% Marker scenario on the same AOI: stop, fly above the marker, hover, return
if cfg.run.marker
    [~, ~, ~, ~, mission_mk] = gn_build_mission(cfg);
    [t_mk_s, p_mk, ~, ~, stg_mk] = sample_mission(mission_mk, dt_s);
    seen_marker = isfinite(mission_mk.halt.t0);
    stop_ne_m = mission_mk.halt.p1(1:2);
    hover_ne_m = mission_mk.p_end(1:2, 3);
    title_mk = 'Marker not seen';

    if seen_marker
        title_mk = sprintf('Marker found (mission %.1f s)', t_mk_s(end));
        fprintf(['marker [N E] = [%.2f %.2f] seen %.1f s into search | stopped at [%.2f %.2f], ' ...
                 'flew %.2f m (%.1f s) to above it | hover %.1f s | mission %.1f s vs %.1f s full\n'], ...
                cfg.marker.ne, mission_mk.halt.t0, stop_ne_m, mission_mk.halt.L, mission_mk.halt.t_go, ...
                cfg.marker.hover_s, t_mk_s(end), T_end_s);
    else
        fprintf('marker [N E] = [%.2f %.2f] never came into view\n', cfg.marker.ne);
    end

    fig_marker = new_figure('Full Search vs Marker');
    tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    lanes = find(typ(3:n) == 2) + 2;            % waypoints that end a lane
    lane_t_s = mission.search.t_wp([lanes - 2; lanes - 1]);
    aoi_ps = polyshape(poly_ne_m(2, :), poly_ne_m(1, :), 'Simplify', true);
    tracks = {p, p_mk};
    stages = {stg, stg_mk};
    titles = {sprintf('Full search (mission %.1f s)', T_end_s), title_mk};
    seen = cell(1, 2);
    over = cell(1, 2);

    for sp = 1:2
        [seen{sp}, over{sp}] = camera_swath(tracks{sp}(1:2, stages{sp} == 3), lane_t_s, dt_s, ...
            cfg.cameraFootprintWidth/2, cfg.cameraFootprintLength/2, mission.psi);
    end

    [box_e, box_n] = boundingbox(seen{1});      % same window on both
    for sp = 1:2
        nexttile;
        hold on;
        grid on;
        box on;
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

        xlabel('East [m]');
        ylabel('North [m]');
        xlim([min(lo_m(2), box_e(1)) - 0.2, max(hi_m(2), box_e(2)) + 0.2]);
        ylim([min(lo_m(1), box_n(1)) - 0.2, max(hi_m(1), box_n(2)) + 0.2]);
        daspect([1 1 1]);
        title({titles{sp}, sprintf('%.0f%% of AOI seen', 100*area(intersect(seen{sp}, aoi_ps))/area(aoi_ps))});
        legend('Location', 'southoutside', 'NumColumns', 2);
    end
end

%% Simulink
if cfg.run.simulink
    % Andrei's current G&N Simulink model (integrated_model/Most-Current-Sim-Build/gncc_uav_toolbox.slx);
    % it reads the cfg, C, searchW, homeAir, entryPoint, lastPoint and buses gn_init defined above.
    addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'integrated_model', 'Most-Current-Sim-Build'));
    out = sim('gncc_uav_toolbox', 'StopTime', num2str(T_end_s + 60));
    ph = out.phaseLog;
    t_done_s = ph.Time(find(squeeze(ph.Data) == 6, 1));
    fprintf('Simulink: complete (phase 6) at %s s | reference mission %.1f s\n', num2str(t_done_s), T_end_s);

    if any(strcmp(out.who, 'posLog'))
        ps = squeeze(out.posLog.Data);
        if size(ps, 1) ~= 3
            ps = ps.';
        end

        figure(fig_path);
        plot3(ps(2, :), ps(1, :), -ps(3, :), 'r-', 'LineWidth', 1.2, 'DisplayName', 'Simulink flown');
    end
end

%% Save figures
if cfg.run.save_figs
    fig_dir = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'figures', '1_mission_planning');
    figs = [fig_wp, fig_path, fig_speed, fig_ned, fig_cmp];
    files = {'waypoint_plan.png', 'smoothed_path.png', 'speed_accel.png', 'ned_vel_accel.png', 'waypoints_vs_smoothed.png'};

    if cfg.run.marker
        figs(end + 1) = fig_marker;
        files{end + 1} = 'full_vs_marker.png';
    end

    for k = 1:numel(figs)
        figure(figs(k));
        save_figure(fig_dir, files{k});
    end
end

%% Power simulation
if cfg.run.power
    power_results = power_sim(cfg_full);
    if cfg.run.marker
        fprintf('\n=== Marker scenario ===\n');
        cfg_mk = cfg;
        cfg_mk.run.noise_figs = false;
        cfg_mk.run.fig_sub = 'marker';          % own folder, so the full-search PNGs stay
        figs_full = findall(0, 'Type', 'figure');
        marker_results = power_sim(cfg_mk);
        figs_mk = findall(0, 'Type', 'figure');
        figs_mk = figs_mk(~ismember([figs_mk.Number], [figs_full.Number]));

        for k = 1:numel(figs_mk)
            figs_mk(k).Name = ['Marker - ' figs_mk(k).Name];
        end
    end
end

%% Local functions
function f = new_figure(name)
    f = figure('Name', name, 'NumberTitle', 'off');
    f.Theme = 'light';
end

% AOI (filled) and the buffered search area; box = [area_lo_m; area_m] adds the
% test-area outline and draws in 3D at ground level, [] draws in 2D.
function draw_aoi(poly_ne_m, srch_ne_m, buf_m, box)
    hold on;
    grid on;
    lbl = sprintf('searched (+%.2g m across lanes)', buf_m);

    if isempty(box)
        fill(poly_ne_m(2, :), poly_ne_m(1, :), [0.85 0.9 1], 'EdgeColor', 'k', 'DisplayName', 'search area');
        if buf_m > 0
            plot(srch_ne_m(2, [1:end 1]), srch_ne_m(1, [1:end 1]), 'k--', 'DisplayName', lbl);
        end

        return
    end

    lo = box(1:2);
    L = box(3);
    plot3(lo(2) + [0 L L 0 0], lo(1) + [0 0 L L 0], zeros(1, 5), 'k-', 'LineWidth', 1, 'DisplayName', 'test area');
    fill3(poly_ne_m(2, :), poly_ne_m(1, :), zeros(1, size(poly_ne_m, 2)), [0.85 0.9 1], 'EdgeColor', 'k', ...
          'DisplayName', 'search area');

    if buf_m > 0
        plot3(srch_ne_m(2, [1:end 1]), srch_ne_m(1, [1:end 1]), zeros(1, size(srch_ne_m, 2) + 1), 'k--', ...
              'DisplayName', lbl);
    end
end

% Waypoint legs colored by type (1 transit, 2 lane, 3 connector, 4 return), one legend
% entry per type. h_m: altitude for a 3D plot, [] for 2D.
function plot_wp_types(wp_ne_m, typ, h_m)
    names = {'transit', 'lane', 'connector', 'return'};
    styles = {'r--', 'b-', 'g-', 'm--'};

    for k = 1:4
        first = true;
        for i = 2:numel(typ)
            if typ(i) ~= k
                continue
            end

            if isempty(h_m)
                h = plot(wp_ne_m(2, i-1:i), wp_ne_m(1, i-1:i), styles{k}, 'LineWidth', 1.5);
            else
                h = plot3(wp_ne_m(2, i-1:i), wp_ne_m(1, i-1:i), [h_m h_m], styles{k}, 'LineWidth', 1.5);
            end

            if first
                h.DisplayName = names{k};
                first = false;
            else
                h.HandleVisibility = 'off';
            end
        end
    end
end

function format_3d(area_lo_m, area_m, height_m, z_exag)
    xlabel('East [m]');
    ylabel('North [m]');
    zlabel('Altitude AGL [m]');
    xlim(area_lo_m(2) + [0 area_m]);
    ylim(area_lo_m(1) + [0 area_m]);
    zlim([0 1.5*height_m]);
    daspect([1 1 1/z_exag]);
    view(3);
end

% Shade the flight stages; in_legend adds them to the legend, labels names the boundaries.
function shade_stages(t_stage_s, colors, names, in_legend, labels)
    for j = 1:5
        if in_legend
            xregion(t_stage_s(j), t_stage_s(j+1), 'FaceColor', colors(j, :), 'FaceAlpha', 0.08, 'DisplayName', names{j});
        else
            xregion(t_stage_s(j), t_stage_s(j+1), 'FaceColor', colors(j, :), 'FaceAlpha', 0.08, 'HandleVisibility', 'off');
        end

        lbl = '';
        if labels
            lbl = names{j};
        end

        xline(t_stage_s(j), ':', lbl, 'Color', colors(j, :), 'LabelVerticalAlignment', 'bottom', ...
              'LabelOrientation', 'aligned', 'HandleVisibility', 'off');
    end
end

% Camera view along a search track: seen = everything in view, overlap = seen from two
% lanes. lane_t_s 2xL [start; end] of each lane since the search began; track sampled
% every dt_s; footprint half-sizes half_w across and half_l along the lanes at heading psi.
function [seen, overlap] = camera_swath(track_ne, lane_t_s, dt_s, half_w, half_l, psi)
    u = [cos(psi); sin(psi)];
    w = [-sin(psi); cos(psi)];
    c = half_l*u*[1 1 -1 -1] + half_w*w*[1 -1 -1 1];   % footprint corners about the camera
    seen = swept_rect(track_ne, c);
    N = size(track_ne, 2);
    L = polyshape.empty;

    for i = 1:size(lane_t_s, 2)
        k = round(lane_t_s(1, i)/dt_s) + 1 : min(round(lane_t_s(2, i)/dt_s) + 1, N);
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

    for k = 1:max(K - 1, 1)
        q = [tr(:, k) + c, tr(:, min(k + 1, K)) + c];
        h = convhull(q(2, :), q(1, :), 'Simplify', true);
        P(k) = polyshape(q(2, h(1:end-1)), q(1, h(1:end-1)), 'Simplify', false);
    end

    s = union(P);
end
