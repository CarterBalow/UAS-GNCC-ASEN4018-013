function plot_noise_filter(R, fig_dir, save_png)
%PLOT_NOISE_FILTER  Raw sensor error vs. estimate error after the filters, for one ESKF case.
%   R one power_sim result (skipped unless it has R.sens). Rows: north position, down
%   position, down velocity, roll rate. Each row shares y-limits across both columns.

    S = R.sens;
    if isempty(S)
        return
    end

    t_s = R.t_s;
    E = R.est_err;
    c_raw = [0.85 0.33 0.10];
    c_flt = [0 0.45 0.74];
    c_alt = [0.47 0.67 0.19];
    rmsf = @(x) sqrt(mean(x(~isnan(x)).^2));
    sel = t_s >= 5;                                         % skip filter convergence in the RMS

    % label, units, scale, raw {t, error, name}, second raw source, filtered error
    rows = {
      'North position', 'm',     1,      {S.t_gps_s, S.gps_p_m(:, 1), 'GPS'},   {},                                 E(:, 1)
      'Down position',  'm',     1,      {S.t_gps_s, S.gps_p_m(:, 3), 'GPS'},   {S.t_baro_s, S.baro_D_m, 'baro'},   E(:, 3)
      'Down velocity',  'm/s',   1,      {S.t_gps_s, S.gps_v_mps(:, 3), 'GPS'}, {},                                 S.v_ned_mps(:, 3)
      'Roll rate',      'deg/s', 180/pi, {t_s, S.gyro_rps(:, 1), 'gyro'},       {},                                 E(:, 10)
    };
    nr = size(rows, 1);

    figure('Name', ['Noise vs Filter - ' upper(S.mode)], 'NumberTitle', 'off');
    for i = 1:nr
        [lbl, un, sc, raw, raw2, flt] = rows{i, :};

        ax1 = subplot(nr, 2, 2*i - 1);
        hold on;
        grid on;

        if ~isempty(raw2)
            plot(raw2{1}, sc*raw2{2}, '.', 'Color', c_alt, 'MarkerSize', 3, 'DisplayName', ...
                 sprintf('%s (rms %.3g)', raw2{3}, rmsf(sc*raw2{2})));
        end

        mk = '.';
        if numel(raw{1}) > 5000
            mk = '-';
        end

        plot(raw{1}, sc*raw{2}, mk, 'Color', c_raw, 'MarkerSize', 5, 'DisplayName', ...
             sprintf('%s (rms %.3g)', raw{3}, rmsf(sc*raw{2})));
        ylabel(sprintf('%s [%s]', lbl, un));
        legend('Location', 'northeast');

        if i == 1
            title('Noise only: raw sensor error');
        end

        if i == nr
            xlabel('Time [s]');
        end

        ax2 = subplot(nr, 2, 2*i);
        hold on;
        grid on;
        nm = 'ESKF estimate';

        if i == nr
            nm = sprintf('bias-corrected + %g Hz LPF', S.gyro_lpf_hz);
        end

        plot(t_s, sc*flt, '-', 'Color', c_flt, 'LineWidth', 1, 'DisplayName', ...
             sprintf('%s (rms %.3g)', nm, rmsf(sc*flt(sel))));
        legend('Location', 'northeast');

        if i == 1
            title(['With filters: error sent to the controller (' upper(S.mode) ' GPS)']);
        end

        if i == nr
            xlabel('Time [s]');
        end

        linkaxes([ax1 ax2], 'xy');
        xlim(ax1, [t_s(1) t_s(end)]);
    end

    sgtitle(sprintf('Sensor noise vs. filtered estimate - %s', R.name));
    if save_png
        save_figure(fig_dir, sprintf('noise_filter_%s.png', S.mode));
    end
end
