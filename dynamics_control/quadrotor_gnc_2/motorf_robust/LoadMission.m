function [M, t_mis_end] = LoadMission(SIM, this_dir, cfg)
% LoadMission - Mission profile -> reference position / velocity /
% acceleration (NED). Used by main_motorf_robust.m and tune_gains_robust.m,
% so both fly the same path.
%   SIM.mission = 'gn',  SIM.stop_after_landing
%   this_dir    = the motorf_robust folder
%   cfg         = (optional, 'gn' only) G&N mission_params struct to plan from;
%                 default mission_params()
root_dir = fileparts(this_dir);
M.stage_names = {'takeoff', 'transit', 'search', 'return', 'landing'};
switch SIM.mission
    case 'gn'
        % Straight from the G&N planner: the same mission_params,
        % gn_build_mission and sample_mission as guidance_navigation/power/
        % power_sim.m, so both teams fly one mission. Exact p, v, a (no
        % integration). Stage: 1 takeoff ... 5 landing, 6 landed.
        repo_dir = fileparts(fileparts(root_dir));
        addpath(fullfile(repo_dir, 'guidance_navigation'), fullfile(repo_dir, 'guidance_navigation', 'gn'));
        if nargin < 3 || isempty(cfg), cfg = mission_params(); end
        [~, ~, ~, ~, mission] = gn_build_mission(cfg);
        [t_s, p_m, v_m, a_m, stg] = sample_mission(mission, cfg.ctrlTs);
        M.t = t_s(:);  M.pos = p_m.';  M.vel = v_m.';  M.acc = a_m.';  M.stage = stg(:);
        k_land = find(M.stage >= 6, 1);
        if isempty(k_land), M.t_touch = M.t(end); else, M.t_touch = M.t(k_land); end
        t_mis_end = M.t(end);
        if SIM.stop_after_landing, t_mis_end = M.t_touch; end
    otherwise
        error('SIM.mission must be ''gn'' (the CSV/xlsx profiles were retired; see historical/mission_profiles)');
end
end
