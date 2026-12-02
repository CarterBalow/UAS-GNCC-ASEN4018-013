function generate_all_figures(mode)
%GENERATE_ALL_FIGURES  Re-run every figure-producing script, in report order.
%   generate_all_figures            run everything (several minutes; Monte Carlo is the slowest)
%   generate_all_figures('quick')   skip the slow ones (Monte Carlo, long-flight battery check)
%
%   Each script saves into its folder in figures/ (see figures/README.md). A script that
%   fails is reported and the rest still run. At the end, files in figures/ that this run
%   did not rewrite are listed: they come from scripts not run here, or from older
%   versions of a script, and may be out of date.
%
%   Not run here (they change inputs, or need extra toolboxes):
%     design_gains.m, tune_gains.m, tune_gains_robust.m  - rewrite gains in run_all_designs.m
%     guidance_navigation/mission_stats.m                - statistics only (300 AOIs), no figures
%     integrated_model/ Simulink models                  - need Aerospace Blockset
%   run_mission draws a random AOI unless cfg.run.random_aoi = false in mission_params.m.

    if nargin < 1
        mode = 'all';
    end
    quick = strcmpi(mode, 'quick');

    repo = fileparts(mfilename('fullpath'));
    gn = fullfile(repo, 'guidance_navigation');
    dc = fullfile(repo, 'dynamics_control', 'quadrotor_gnc_2');

    % {figures folder, script (or special job), slow?}
    jobs = {
        '1_mission_planning',   fullfile(gn, 'run_mission.m'),                                   false
        '2_control_design',     fullfile(dc, 'run_all_designs.m'),                               false
        '2_control_design',     fullfile(dc, 'compare_bodytilt_vs_thrustvec.m'),                 false
        '2_control_design',     fullfile(dc, 'test_yz_control.m'),                               false
        '2_control_design',     fullfile(dc, 'monte_carlo.m'),                                   true
        '3_requirement_tests',  fullfile(dc, 'DR1 test response', 'dr1_pitch_rate_disturbance.m'), false
        '3_requirement_tests',  fullfile(dc, 'DR2_wind_response.m'),                             false
        '4_mission_simulation', fullfile(dc, 'motorf_robust', 'main_motorf_robust.m'),           false
        '5_power_battery',      'power_sim',                                                     false
        '5_power_battery',      fullfile(gn, 'power', 'long_flight_power.m'),                    true
        '6_state_estimation',   fullfile(dc, 'state estimation', 'Extended_Kalman_filter_quadrotor.m'), false
    };

    t_start = now;
    n = size(jobs, 1);
    status = cell(n, 1);
    secs = zeros(n, 1);

    for k = 1:n
        [folder, job, slow] = jobs{k, :};
        [~, name] = fileparts(job);
        if quick && slow
            status{k} = 'skipped (quick)';
            continue
        end
        fprintf('\n===== [%d/%d] %s -> figures/%s =====\n', k, n, name, folder);
        t0 = tic;
        try
            if strcmp(job, 'power_sim')
                run_power_sim(gn);
            else
                run_script(job);
            end
            status{k} = 'ok';
        catch err
            status{k} = ['FAILED: ' err.message];
        end
        secs(k) = toc(t0);
        close all force
    end

    %% Summary
    fprintf('\n===== Summary =====\n');
    for k = 1:n
        [~, name] = fileparts(jobs{k, 2});
        fprintf('  %-34s %-22s %6.0f s  %s\n', name, jobs{k, 1}, secs(k), status{k});
    end

    stale = {};
    files = dir(fullfile(repo, 'figures', '**', '*.*'));
    files = files(~[files.isdir]);
    for i = 1:numel(files)
        if files(i).datenum < t_start - 2/86400 && ~strcmpi(files(i).name, 'README.md')   % dir() times are whole seconds
            stale{end+1} = strrep(fullfile(files(i).folder, files(i).name), [repo filesep], ''); %#ok<AGROW>
        end
    end
    if ~isempty(stale)
        fprintf('\nNot rewritten by this run (from other scripts or older versions; may be out of date):\n');
        fprintf('  %s\n', stale{:});
    end
end

function run_script(file)
% Run a script in its own workspace, so its clear/clc can't touch the caller.
    run(file);
end

function run_power_sim(gn)
% power_sim is a function: fly the default mission_params cases and save the figures.
    addpath(gn, fullfile(gn, 'power'));
    cfg = mission_params();
    cfg.run.save_figs = true;
    power_sim(cfg);
end
