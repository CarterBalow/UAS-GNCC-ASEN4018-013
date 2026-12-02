function plot_mission_tw(results, ic, M, stg, P, fig_dir, save_png)
%PLOT_MISSION_TW  Thrust-to-weight over the mission, mission stages shaded.
%   Panels: total T/W = sum(f)/(mg), all cases | per-motor f/(mg/4), case ic |
%   headroom on the most-loaded motor, 1 - max(f)/f_max, all cases

    t_s = results(ic).t_s;                     % stage shading from the plotted case (stg)
    i6 = find(stg == 6, 1);
    if isempty(i6), i6 = numel(t_s); end
    t_stage_s = [arrayfun(@(s) t_s(find(stg == s, 1)), 1:5), t_s(i6)];
    stage_colors = [0.5 0.5 0.5; 1 0 0; 0 0 1; 1 0 1; 0.2 0.2 0.2];
    Rp = results(ic);
    W_N = P.m*P.g;
    TW_max = 4*P.f_max/W_N;

    figure('Name', 'Thrust to Weight', 'NumberTitle', 'off');
    for sp = 1:3
        subplot(3, 1, sp);
        hold on;
        grid on;
        xlim([0 max(arrayfun(@(r) r.t_s(end), results))]);

        for j = 1:5
            xregion(t_stage_s(j), t_stage_s(j+1), 'FaceColor', stage_colors(j, :), 'FaceAlpha', 0.08, ...
                    'DisplayName', M.stage_names{j});
        end

        if sp == 1
            for c = numel(results):-1:1
                TW = sum(results(c).f_N, 2)/W_N;
                plot(results(c).t_s, TW, 'LineWidth', 1.1, 'DisplayName', sprintf('%s (peak %.2f)', results(c).name, max(TW)));
            end

            yline(1, 'k:', 'DisplayName', 'hover (T/W = 1)');
            yline(TW_max, 'r--', 'DisplayName', sprintf('available (%.2f)', TW_max));
            ylabel('Total T/W [-]');
            title(sprintf('Thrust-to-weight, %.1f kg AUW (max available %.2f)', P.m, TW_max));
            legend('Location', 'eastoutside');
        elseif sp == 2
            plot(Rp.t_s, Rp.f_N/(W_N/4), 'LineWidth', 1);
            yline(1, 'k:');
            ylabel('Per motor T/W [-]');
            legend([repmat({''}, 1, 5), {'f_1', 'f_2', 'f_3', 'f_4', 'hover'}], 'Location', 'eastoutside');
            title(sprintf('Per-motor thrust / (mg/4) - %s (f_{max} = %.2f)', Rp.name, TW_max));
        else
            for c = numel(results):-1:1
                hr = 100*(1 - max(results(c).f_N, [], 2)/P.f_max);
                plot(results(c).t_s, hr, 'LineWidth', 1.1, 'DisplayName', sprintf('%s (min %.0f%%)', results(c).name, min(hr)));
            end

            yline(100*(1 - (W_N/4)/P.f_max), 'k:', 'DisplayName', 'hover');
            ylabel('Headroom [% f_{max}]');
            xlabel('Time [s]');
            title('Thrust headroom on the most-loaded motor, 1 - max_i f_i / f_{max}');
            legend('Location', 'eastoutside');
        end
    end

    if save_png
        save_figure(fig_dir, 'thrust_to_weight.png');
    end
end
