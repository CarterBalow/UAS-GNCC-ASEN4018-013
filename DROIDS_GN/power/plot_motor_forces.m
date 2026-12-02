function plot_motor_forces(results, ic, P, fig_dir, save_png)
%PLOT_MOTOR_FORCES  Motor forces and tracking for case ic, and a thrust comparison of all cases.
%   results from power_sim | P vehicle params (m, g, f_max) | save_png: write PNGs to fig_dir

    R = results(ic);
    t_s = R.t_s;
    f_hover_N = P.m*P.g/4;

    % Motor forces, attitude and wind
    figure('Name', 'Motor Forces', 'NumberTitle', 'off');

    ax(1) = subplot(4, 1, 1);
    plot(t_s, R.f_N);
    hold on;
    plot(t_s([1 end]), f_hover_N*[1 1], 'k:');
    ylabel('f_i [N]');
    legend('f_1', 'f_2', 'f_3', 'f_4', 'hover', 'Location', 'northeast', 'Orientation', 'horizontal');
    title(sprintf('Per-motor thrust - %s  (peak %.2f N = %.0f%% of f_{max})', R.name, R.f_peak_N, R.pct_max));
    grid on;

    ax(2) = subplot(4, 1, 2);
    plot(t_s, R.f_N - mean(R.f_N, 2));
    ylabel('f_i - mean [N]');
    legend('f_1', 'f_2', 'f_3', 'f_4', 'Location', 'northeast', 'Orientation', 'horizontal');
    title('Differential thrust');
    grid on;

    ax(3) = subplot(4, 1, 3);
    plot(t_s, rad2deg(R.X(:, 4:5)));
    ylabel('[deg]');
    legend('\phi', '\theta', 'Location', 'northeast', 'Orientation', 'horizontal');
    grid on;
    title('Attitude');

    ax(4) = subplot(4, 1, 4);
    plot(t_s, R.wind_mps);
    ylabel('[m/s]');
    xlabel('t [s]');
    legend('w_N', 'w_E', 'w_D', 'Location', 'northeast', 'Orientation', 'horizontal');
    grid on;
    title('Wind (mean + gust)');
    linkaxes(ax, 'x');
    xlim(ax(1), t_s([1 end]));

    if save_png
        save_figure(fig_dir, 'motor_forces.png');
    end

    % Mission tracking
    figure('Name', 'Tracking', 'NumberTitle', 'off');

    subplot(2, 2, [1 3]);
    plot(R.p_ref_m(:, 2), R.p_ref_m(:, 1), 'k--');
    hold on;
    plot(R.X(:, 2), R.X(:, 1), 'b');
    axis equal;
    grid on;
    xlabel('y_E [m]');
    ylabel('x_N [m]');
    legend('mission', 'flown', 'Location', 'best');
    title('Ground track');
    p_err_m = R.X(:, 1:3) - R.p_ref_m;

    bx(1) = subplot(2, 2, 2);
    plot(t_s, sqrt(sum(p_err_m(:, 1:2).^2, 2)));
    grid on;
    ylabel('|e_{xy}| [m]');
    title('Horizontal tracking error');

    bx(2) = subplot(2, 2, 4);
    plot(t_s, -R.X(:, 3), 'b', t_s, -R.p_ref_m(:, 3), 'k--');
    grid on;
    ylabel('altitude [m]');
    xlabel('t [s]');
    legend('flown', 'mission', 'Location', 'best');
    title('Altitude');
    linkaxes(bx, 'x');
    xlim(bx(1), t_s([1 end]));

    if save_png
        save_figure(fig_dir, 'tracking.png');
    end

    % Case comparison
    figure('Name', 'Case Comparison', 'NumberTitle', 'off');
    nc = numel(results);

    subplot(2, 1, 1);
    hold on;

    for c = 1:nc
        dF_N = results(c).f_N - mean(results(c).f_N, 2);
        plot(results(c).t_s, max(abs(dF_N), [], 2));
    end

    grid on;
    ylabel('max_i |f_i - mean| [N]');
    xlabel('t [s]');
    xlim(t_s([1 end]));
    legend({results.name}, 'Location', 'best');
    title('Largest motor-to-motor deviation, by case');

    subplot(2, 1, 2);
    bar([[results.f_min_N]; [results.f_peak_N]].');
    hold on;
    plot([0.5 nc+0.5], f_hover_N*[1 1], 'k:');
    set(gca, 'XTick', 1:nc, 'XTickLabel', {results.name});
    ylabel('[N]');
    legend('min f_i', 'peak f_i', 'hover', 'Location', 'best');
    grid on;
    title(sprintf('Thrust envelope per case (f_{max} = %.1f N)', P.f_max));

    if save_png
        save_figure(fig_dir, 'case_comparison.png');
    end
end
