%LONG_FLIGHT_POWER  Power and battery use on a square AOI sized for a ~T_target mission,
%   flown in power_sim (Ideal and RTK cases). Saves battery_long_flight.png and
%   flight_path.png to power/figures/long_flight/.
clear;
clc;
close all;

T_target_s = 15*60;        % target total mission time
sides_m    = 15:0.5:45;    % square sides tried by the planner
gap_m      = 2;            % home is this far south-west of the AOI corner

this_dir = fileparts(mfilename('fullpath'));
root = fileparts(this_dir);
addpath(root, fullfile(root, 'gn'), this_dir);
cfg = mission_params();
cfg.run.random_aoi = false;
cfg.run.marker     = false;
cfg.run.save_figs  = false;                 % only the figures below are saved
cfg.run.noise_figs = false;
cfg.run.fig_sub    = 'long_flight';
cfg.aoiCorner      = cfg.home(1:2) + gap_m;

if isfield(cfg, 'aoiPoly')
    cfg = rmfield(cfg, 'aoiPoly');
end

fig_dir = fullfile(fileparts(root), 'figures', '5_power_battery', cfg.run.fig_sub);

%% Square side whose mission is closest to T_target
T_s = nan(size(sides_m));
for i = 1:numel(sides_m)
    cfg.aoiSize = sides_m(i)*[1; 1];
    [~, ~, ~, ~, m] = gn_build_mission(cfg);
    T_s(i) = sum(m.T);
end

[~, i] = min(abs(T_s - T_target_s));
side_m = sides_m(i);
cfg.aoiSize = side_m*[1; 1];
[~, ~, ~, ~, m, plan] = gn_build_mission(cfg);
fprintf('Square AOI %.1f x %.1f m | %d lanes | search %.1f s | mission %.1f s (%.1f min)\n', ...
        side_m, side_m, plan.info.n_lanes, m.T(3), sum(m.T), sum(m.T)/60);

%% Closed-loop sim: Ideal + RTK
names = {cfg.cases.name};
cfg.cases = cfg.cases(strcmp(names, 'Ideal') | contains(names, 'RTK'));
cfg.psim.plot_case = numel(cfg.cases);
R = power_sim(cfg);
close all

%% Reference path and stage start times
[t_ref_s, p_ref_m, ~, ~, stg_ref] = sample_mission(m, cfg.ctrlTs);
t_st_s = [arrayfun(@(s) t_ref_s(find(stg_ref == s, 1)), 1:5), R(1).t_s(end)];   % landing shaded through settle
stage_names = {'takeoff', 'transit', 'search', 'return', 'landing'};
pc = plot_colors({R.name});
fprintf('Stages [s]: %s\n', strjoin(compose('%s %.1f-%.1f', string(stage_names(:)), t_st_s(1:5).', t_st_s(2:6).'), ' | '));

%% Total power and battery left
Q_mAh = cfg.battery.capacity_mAh;
usable = cfg.battery.usable;
V_nom_V = cfg.battery.cells*cfg.battery.V_cell;

figure('Name', 'Long flight battery', 'NumberTitle', 'off', 'Position', [100 100 1100 650]);
tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
short = strrep(strrep({R.name}, 'Wind + gusts + ESKF (RTK)', 'Wind + gusts + RTK'), ' + ', '+');
fs = 8;                                     % legend font size
styles = [{'--'}, repmat({'-'}, 1, numel(R) - 1)];   % Ideal dashed: the lines coincide
win_s = [0 max(arrayfun(@(r) r.t_s(end), R))];

for pnl = 1:2
    nexttile;
    hold on;
    grid on;

    for j = 1:5
        xregion(t_st_s(j)/60, t_st_s(j+1)/60, 'FaceColor', pc.stage(j, :), 'FaceAlpha', pc.alpha, ...
                'DisplayName', stage_names{j}, 'HandleVisibility', onoff(pnl == 1));
        if (t_st_s(j+1) - t_st_s(j))/diff(win_s) > 0.06            % label wide-enough stages
            text((t_st_s(j) + t_st_s(j+1))/2/60, 1, stage_names{j}, 'HorizontalAlignment', 'center', ...
                 'VerticalAlignment', 'top', 'FontWeight', 'bold', 'Color', [0.3 0.3 0.3], 'Tag', 'stage_label');
        end
    end

    for c = numel(R):-1:1                   % Ideal drawn last, on top
        if pnl == 1
            plot(R(c).t_s/60, R(c).P_W, 'Color', pc.case(c, :), 'LineWidth', 0.8, 'DisplayName', short{c});
        else
            plot(R(c).t_s/60, R(c).Q_rem_mAh, 'Color', pc.case(c, :), 'LineWidth', 1.5, 'LineStyle', styles{c}, ...
                 'DisplayName', short{c});
        end
    end

    xlim(win_s/60);
    xlabel('Time [min]');

    if pnl == 1
        ylabel('Total power [W]');
        title(sprintf('Electrical power, %.0f x %.0f m square AOI, %.1f min mission (avg %.0f W)', ...
              side_m, side_m, sum(m.T)/60, R(end).E_Wh(end)*3600/R(end).t_s(end)));
        legend('Location', 'southoutside', 'Orientation', 'horizontal', 'NumColumns', 7, 'FontSize', fs, 'Box', 'off');
    else
        yline(Q_mAh*(1 - usable), 'k--', sprintf('reserve (%.0f%% usable)', 100*usable), ...
              'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
        ylim([0 1.05*Q_mAh]);
        ylabel('Battery left [mAh]');
        title(sprintf('Battery %.0f mAh, %dS (%.1f V nominal): %.0f mAh used, %.0f left (%.1f%%)', ...
              Q_mAh, cfg.battery.cells, V_nom_V, R(end).Q_used_mAh(end), R(end).Q_rem_mAh(end), ...
              100*R(end).Q_rem_mAh(end)/Q_mAh));
        legend('Location', 'southwest', 'FontSize', fs);
    end

    yl = ylim;                              % stage labels at the top of the final y-range
    for h = findobj(gca, 'Tag', 'stage_label').'
        h.Position(2) = yl(2);
    end
end

save_figure(fig_dir, 'battery_long_flight.png');

%% Flight path, top down
aoi_m = cfg.aoiCorner + side_m*[0, 1, 1, 0, 0; 0, 0, 1, 1, 0];

figure('Name', 'Long flight path', 'NumberTitle', 'off', 'Position', [150 150 800 750]);
hold on;
grid on;
axis equal;
fill(aoi_m(2, :), aoi_m(1, :), [0.94 0.94 0.93], 'EdgeColor', 'k', 'DisplayName', 'AOI');

for j = 1:5
    in = stg_ref == j;
    plot(p_ref_m(2, in), p_ref_m(1, in), '-', 'Color', pc.stage(j, :), 'LineWidth', 1.5, 'DisplayName', stage_names{j});
end

iK = numel(R);
plot(R(iK).X(:, 2), R(iK).X(:, 1), '-', 'Color', [pc.case(iK, :) 0.6], 'LineWidth', 0.6, ...
     'DisplayName', [short{iK} ' flown']);
plot(cfg.home(2), cfg.home(1), 'k^', 'MarkerSize', 9, 'MarkerFaceColor', 'w', 'DisplayName', 'home');
xlabel('East [m]');
ylabel('North [m]');
title(sprintf('%.0f x %.0f m square AOI: %d lanes, %.0f m flown, %.1f min mission', side_m, side_m, ...
      plan.info.n_lanes, sum(vecnorm(diff(p_ref_m, 1, 2))), sum(m.T)/60));
legend('Location', 'southoutside', 'Orientation', 'horizontal', 'NumColumns', 4, 'FontSize', fs, 'Box', 'off');
save_figure(fig_dir, 'flight_path.png');

function s = onoff(tf)
    s = 'off';
    if tf
        s = 'on';
    end
end
