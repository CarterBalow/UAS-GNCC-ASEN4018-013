function plot_mission_power(results, ic, M, stg, PW, fig_dir, save_png)
%PLOT_MISSION_POWER  Total power, per-motor power (case ic), extra energy over Ideal, battery left.
%   results from power_sim | M sampled mission | stg stage at each sim step | PW power model
%   Mission stages shaded; one legend for the figure.

    t_s = results(ic).t_s;                     % stage shading from the plotted case (stg)
    i6 = find(stg == 6, 1);
    if isempty(i6), i6 = numel(t_s); end
    t_stage_s = [arrayfun(@(s) t_s(find(stg == s, 1)), 1:5), t_s(i6)];
    Rp = results(ic);
    short = strrep(regexprep({results.name}, 'ESKF \((\w+)\)', '$1'), ' + ', '+');   % e.g. Wind+gusts+RTK
    pc = plot_colors({results.name});
    cols = pc.case;
    fs = 8;                                                 % legend font size
    isgps = contains({results.name}, 'GPS');
    ord = [fliplr(find(isgps)), fliplr(find(~isgps))];      % noisy GPS case drawn at the back

    figure('Name', 'Power Draw', 'NumberTitle', 'off');
    tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

    for sp = 1:4
        nexttile;
        hold on;
        grid on;
        xlim([0 max(arrayfun(@(r) r.t_s(end), results))]);

        for j = 1:5
            xregion(t_stage_s(j), t_stage_s(j+1), 'FaceColor', pc.stage(j, :), 'FaceAlpha', pc.alpha, ...
                    'DisplayName', M.stage_names{j}, 'HandleVisibility', onoff(sp == 1));
        end

        if sp == 1
            for c = ord
                plot(results(c).t_s, results(c).P_W, 'Color', cols(c, :), 'LineWidth', 1.1, 'DisplayName', short{c});
            end

            yline(4*PW.P_hover_W + PW.avionics_W, 'k:', 'DisplayName', 'sheet hover');
            ylabel('Total power [W]');
            title(sprintf('Electrical power, %.1f kg AUW (P \\propto f^{%.2f}, + %.0f W avionics)', ...
                  PW.AUW_kg, PW.n, PW.avionics_W));
            lgd = legend('FontSize', fs);
            lgd.Layout.Tile = 'east';
        elseif sp == 2
            hm = plot(Rp.t_s, Rp.P_motor_W, 'LineWidth', 1);
            for q = 1:numel(hm)
                hm(q).Color = pc.motor(1 + mod(q-1, 4), :);
            end

            yline(PW.P_hover_W, 'k:', 'HandleVisibility', 'off');
            ylabel('Per motor [W]');
            legend(hm, {'P_1', 'P_2', 'P_3', 'P_4'}, 'Location', 'northeast', 'Orientation', 'horizontal', ...
                   'FontSize', fs);
            title(['Per-motor power - ' Rp.name ' (dotted: sheet hover)']);
        elseif sp == 3
            % Hover dominates, so E(t) is nearly the same line for every case: plot the excess.
            for c = ord
                E0_Wh = interp1(results(1).t_s, results(1).E_Wh, results(c).t_s, 'linear', 'extrap');  % cases can differ in length
                plot(results(c).t_s, results(c).E_Wh - E0_Wh, 'Color', cols(c, :), 'LineWidth', 1.1);
            end

            ylabel(['\DeltaE vs ' results(1).name ' [Wh]']);
            E_end_Wh = arrayfun(@(r) r.E_Wh(end), results);
            tot = strjoin(compose('%s %.2f', string(short(:)), E_end_Wh(:)), ', ');
            title({sprintf('Extra energy over %s (usable battery %.0f Wh)', results(1).name, PW.E_batt_Wh), ...
                   ['Totals [Wh]: ' tot]});
        else
            for c = ord
                plot(results(c).t_s, results(c).Q_rem_mAh, 'Color', cols(c, :), 'LineWidth', 1.1);
            end

            yline(PW.Q_mAh*(1 - PW.usable), 'k--', sprintf('reserve (%.0f%% usable)', 100*PW.usable), ...
                  'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
            ylim([0 1.05*PW.Q_mAh]);
            ylabel('Battery left [mAh]');
            xlabel('Time [s]');
            title(sprintf('Battery %.0f mAh, %.1f V nominal: %.0f mAh used, %.0f left (%.1f%%) - %s (all cases overlap)', ...
                  PW.Q_mAh, PW.V_nom_V, Rp.Q_used_mAh(end), Rp.Q_rem_mAh(end), ...
                  100*Rp.Q_rem_mAh(end)/PW.Q_mAh, short{ic}));
        end
    end

    if save_png
        save_figure(fig_dir, 'power_draw.png');
    end
end

function s = onoff(tf)
    s = 'off';
    if tf
        s = 'on';
    end
end
