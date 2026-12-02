function PlotMotorf3D(results, fig_dir, save_png)
% PlotMotorf3D - One 3-D flight-path figure per ESKF case of main_motorf_robust
% (standalone GPS and RTK), each with:
%   mission reference (black dashed), TRUE flown path (blue), and the ESKF's
%   ESTIMATED path (orange dotted), plus start/end markers.
% Axes: East, North, altitude (= -z_D), so the view matches a map.
% If no ESKF case was run, one figure with every case's flown path is drawn.
%
% Inputs:
%   results  - struct array from main_motorf_robust (needs X, Pref, eskf, name)
%   fig_dir  - folder for PNGs
%   save_png - true to save with SaveCurrentFigure

has_eskf = arrayfun(@(r) ~isempty(r.eskf), results);
c_fl = [0 0.35 0.85];  c_es = [0.9 0.45 0.05];

if ~any(has_eskf)
    % fallback: all cases on one figure
    figure('Name', '3D flight path - all cases', 'NumberTitle', 'off', 'Color', 'w');
    hold on; grid on; box on;
    Pref = results(1).Pref;
    plot3(Pref(:,2), Pref(:,1), -Pref(:,3), 'k--', 'LineWidth', 1.5);
    for c = 1:numel(results)
        X = results(c).X;
        plot3(X(:,2), X(:,1), -X(:,3), '-', 'LineWidth', 1.1);
    end
    finish_axes_(Pref, [{'mission'}, {results.name}, {'start', 'end'}], '3D flight path - all cases');
    if save_png, SaveCurrentFigure(fig_dir, 'flight_path_3d_all_cases.png'); end
    return
end

for c = find(has_eskf)
    R = results(c);  E = R.eskf;
    X = R.X;  Xh = E.Xhat;  Pref = R.Pref;
    sel = R.t >= 5;
    e_tr = sqrt(sum((X(:,1:3) - Pref).^2, 2));          % tracking: flown - mission
    e_es = sqrt(sum((Xh(:,1:3) - X(:,1:3)).^2, 2));     % estimation: estimate - flown
    switch lower(E.mode)
        case 'rtk', gps_lbl = 'RTK';
        otherwise,  gps_lbl = 'standalone GPS';
    end

    figure('Name', ['3D flight path - ' gps_lbl], 'NumberTitle', 'off', 'Color', 'w');
    hold on; grid on; box on;
    plot3(Pref(:,2), Pref(:,1), -Pref(:,3), 'k--', 'LineWidth', 1.5);
    plot3(X(:,2),    X(:,1),    -X(:,3),    '-',  'Color', c_fl, 'LineWidth', 1.2);
    plot3(Xh(:,2),   Xh(:,1),   -Xh(:,3),   ':',  'Color', c_es, 'LineWidth', 1.2);
    ttl = {sprintf('3D flight path - %s + baro (%s)', gps_lbl, R.name), ...
           sprintf('max tracking error %.2f m  |  RMS / max estimation error %.2f / %.2f m', ...
                   max(e_tr), sqrt(mean(e_es(sel).^2)), max(e_es(sel)))};
    finish_axes_(Pref, {'mission', 'flown (true)', 'ESKF estimate', 'start', 'end'}, ttl);
    if save_png
        SaveCurrentFigure(fig_dir, ['flight_path_3d_' lower(E.mode) '.png']);
    end
end
end

function finish_axes_(Pref, leg, ttl)
plot3(Pref(1,2),   Pref(1,1),   -Pref(1,3),   'go', 'MarkerFaceColor', 'g', 'MarkerSize', 7);
plot3(Pref(end,2), Pref(end,1), -Pref(end,3), 'rs', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
xlabel('East [m]'); ylabel('North [m]'); zlabel('altitude [m]');
title(ttl, 'Interpreter', 'none');
legend(leg, 'Location', 'northeastoutside', 'Interpreter', 'none');
view(-35, 25);  axis tight;
zl = zlim;  zlim([min(zl(1), 0), max(zl(2), 0.5)]);
end
