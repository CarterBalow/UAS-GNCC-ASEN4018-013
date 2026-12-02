function [M, t_mis_end] = LoadMission(SIM, this_dir, cfg)
% LoadMission - Mission profile -> reference position / velocity /
% acceleration (NED). Used by main_motorf_robust.m and tune_gains_robust.m,
% so both fly the same path.
%   SIM.mission = 'gn' | 'acc_att' | 'vel_acc',  SIM.stop_after_landing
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
    case 'acc_att'
        mis_file = fullfile(root_dir, 'state estimation', 'mission_acceleration_attitude.csv');
        D_ = dlmread(mis_file, ',', 1, 0);
        M.t = D_(:,1);  A_ = D_(:,2:4);  n_ = numel(M.t);  dtm = M.t(2) - M.t(1);
        V_ = zeros(n_,3);  P_ = zeros(n_,3);
        airborne = false;  landed = false;  M.t_touch = NaN;
        for k = 1:n_-1
            if landed, A_(k,:) = 0; end
            V_(k+1,:) = V_(k,:) + A_(k,:)*dtm;
            P_(k+1,:) = P_(k,:) + V_(k,:)*dtm + 0.5*A_(k,:)*dtm^2;
            if P_(k+1,3) < -0.05, airborne = true; end
            if airborne && ~landed && P_(k+1,3) >= 0          % touchdown
                A_(k,:)   = -V_(k,:)/dtm;
                V_(k+1,:) = 0;
                P_(k+1,:) = P_(k,:) + 0.5*V_(k,:)*dtm;
                landed = true;  M.t_touch = M.t(k+1);
            end
        end
        if landed, A_(end,:) = 0; end
        M.vel = V_;  M.acc = A_;  M.pos = P_;  M.stage = zeros(n_,1);
        t_mis_end = M.t(end);
        if landed && SIM.stop_after_landing, t_mis_end = M.t_touch; end
    case 'vel_acc'
        mis_xlsx = fullfile(this_dir, 'mission_vel_acc.xlsx');
        mis_csv  = fullfile(this_dir, 'mission_vel_acc.csv');
        if exist(mis_xlsx, 'file') && ~exist('OCTAVE_VERSION', 'builtin')
            T = readtable(mis_xlsx, 'Sheet', 'data');
            mis = [T.t_s, T.vx_N_mps, T.vy_E_mps, T.vz_D_mps, T.ax_N_mps2, T.ay_E_mps2, T.az_D_mps2];
            [~, stage_id] = ismember(T.stage, M.stage_names);
            mis = [mis, stage_id];
        else
            mis = dlmread(mis_csv, ',', 1, 0);
        end
        M.t = mis(:,1);  M.vel = mis(:,2:4);  M.acc = mis(:,5:7);  M.stage = mis(:,8);
        M.pos = [zeros(1,3); cumsum(0.5*(M.vel(1:end-1,:) + M.vel(2:end,:)).*diff(M.t))];
        t_mis_end = M.t(end);
    otherwise
        error('SIM.mission must be ''gn'', ''acc_att'' or ''vel_acc''');
end
end
