function save_figure(fig_dir, filename)
%SAVE_FIGURE  Save the current figure as a PNG in fig_dir (created if missing), light theme.

    if ~exist(fig_dir, 'dir')
        mkdir(fig_dir);
    end

    fig = gcf;
    theme(fig, 'light');
    set(fig, 'Color', 'w');
    ax_list = findall(fig, 'Type', 'axes');

    for k = 1:numel(ax_list)
        set(ax_list(k), 'Color', 'w', 'XColor', 'k', 'YColor', 'k');
    end

    saveas(fig, fullfile(fig_dir, filename));
end
