function PlotMonteCarlo(allres, MC)
% PlotMonteCarlo - Histograms of the Monte Carlo results, one color per
% gain set / design: position overshoot (%), settling time (s), max speed.
f = fieldnames(allres);
figure('Name', 'Monte Carlo', 'NumberTitle', 'off', 'Position', [60 60 1300 450]);
titles = {'Max position overshoot (%)', '5% settling time (s)', 'Max horizontal speed (m/s)'};
cols = [1 4 5];  scale = [100 1 1];
for p = 1:3
    subplot(1, 3, p); hold on;
    for i = 1:numel(f)
        v = allres.(f{i})(:, cols(p)) * scale(p);
        v = v(isfinite(v));
        [n, x] = hist(v, 15);
        plot(x, n, '-o', 'LineWidth', 1.3, 'MarkerSize', 4);
    end
    if p == 1, plot(100*MC.max_overshoot*[1 1], ylim, 'r--'); end
    if p == 3, plot(MC.speed_limit*[1 1], ylim, 'r--'); end
    title(titles{p});  ylabel('runs');  grid on;
end
legend(strrep(f, '_', ' '), 'Location', 'best');
end
