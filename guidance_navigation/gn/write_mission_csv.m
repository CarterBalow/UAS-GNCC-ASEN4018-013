function files = write_mission_csv(out_dir, wp_ned_m, wp_label, t_s, p_ned_m, v_ned_mps, a_ned_mps2, stage, psi_rad, tol_m)
%WRITE_MISSION_CSV  Store the planned mission as CSV (requirement UAS-GNCC-12.5).
%   out_dir folder | wp_ned_m 3xW planned waypoints (NED, m) in flight order | wp_label 1xW cellstr
%   t_s 1xK, p_ned_m / v_ned_mps / a_ned_mps2 3xK, stage 1xK: the sampled reference (sample_mission)
%   psi_rad heading held during the mission | tol_m (optional, default 0.02) max distance between
%   the smoothed path and the thinned waypoint list
%
%   Writes three files and returns their paths:
%     mission_plan_waypoints.csv           planner corners (index, type, N, E, D, altitude); not smoothed
%     mission_plan_smoothed_waypoints.csv  the smoothed path as a waypoint list for the flight computer
%                                          (PX4 offboard, local NED from the takeoff point): the fewest
%                                          points that stay within tol_m of the smoothed path. Sparse on
%                                          straights, dense in turns. Columns: planned arrival time t_s,
%                                          position, velocity feed-forward at the point, leg_speed_mps
%                                          (average speed to the next row), yaw_rad, hold_s (time to wait
%                                          at the point before leaving), path_m (distance flown so far).
%     mission_plan_trajectory.csv          the smoothed reference at every controller step (t, p, v, a)

    if nargin < 10 || isempty(tol_m)
        tol_m = 0.02;
    end
    if ~exist(out_dir, 'dir')
        mkdir(out_dir);
    end

    stage_names = {'takeoff', 'transit', 'search', 'return', 'landing', 'landed'};
    files = {fullfile(out_dir, 'mission_plan_waypoints.csv'), ...
             fullfile(out_dir, 'mission_plan_smoothed_waypoints.csv'), ...
             fullfile(out_dir, 'mission_plan_trajectory.csv')};
    clean = @(x) round(x*1e4)/1e4 + 0;                  % 4 decimals, no "-0.0000"
    st = stage(:).';
    name = stage_names(min(max(st, 1), 6));
    spd = vecnorm(v_ned_mps, 2, 1);
    yaw_rad = atan2(sin(psi_rad), cos(psi_rad));        % PX4 yaw: rad from north, (-pi, pi]

    % Planner corners, in flight order
    fid = fopen(files{1}, 'w');
    fprintf(fid, 'index,type,N_m,E_m,D_m,altitude_m\n');
    w = clean(wp_ned_m);
    for k = 1:size(w, 2)
        fprintf(fid, '%d,%s,%.4f,%.4f,%.4f,%.4f\n', k, wp_label{k}, w(:, k), clean(-w(3, k)));
    end
    fclose(fid);

    % Smoothed path as a waypoint list
    idx = thin_path(p_ned_m, spd, st, tol_m);
    t_arr = t_s(idx);                                   % arrival time at each row
    t_dep = t_arr;                                      % departure time (later if the row is a stop)
    stg_row = st(idx);
    j = 1;
    while j < numel(idx)                                % rows at the same spot become one row with a hold
        if norm(p_ned_m(:, idx(j + 1)) - p_ned_m(:, idx(j))) < 1e-3
            t_dep(j) = t_dep(j + 1);
            stg_row(j) = stg_row(j + 1);                % labelled with the stage that starts here
            idx(j + 1) = [];  t_arr(j + 1) = [];  t_dep(j + 1) = [];  stg_row(j + 1) = [];
        else
            j = j + 1;
        end
    end
    hold_s = t_dep - t_arr;
    hold_s(hold_s < 0.1) = 0;                           % one controller step is not a stop
    P = p_ned_m(:, idx);
    leg_m = [vecnorm(diff(P, 1, 2), 2, 1), 0];          % to the next row
    leg_s = [t_arr(2:end) - t_dep(1:end-1), 0];
    leg_mps = zeros(size(leg_m));
    leg_mps(leg_s > 0) = leg_m(leg_s > 0)./leg_s(leg_s > 0);
    d_m = [0, cumsum(leg_m(1:end-1))];
    V = clean(v_ned_mps(:, idx));
    P = clean(P);
    fid = fopen(files{2}, 'w');
    fprintf(fid, 'index,t_s,stage,stage_name,N_m,E_m,D_m,vN_mps,vE_mps,vD_mps,leg_speed_mps,yaw_rad,hold_s,path_m\n');
    for j = 1:numel(idx)
        fprintf(fid, '%d,%.3f,%d,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f,%.3f\n', j, t_arr(j), stg_row(j), ...
                stage_names{min(max(stg_row(j), 1), 6)}, P(:, j), V(:, j), clean(leg_mps(j)), yaw_rad, hold_s(j), d_m(j));
    end
    fclose(fid);

    % Smoothed reference at every controller step
    P = clean(p_ned_m);
    V = clean(v_ned_mps);
    A = clean(a_ned_mps2);
    fid = fopen(files{3}, 'w');
    fprintf(fid, ['t_s,stage,stage_name,N_m,E_m,D_m,vN_mps,vE_mps,vD_mps,aN_mps2,aE_mps2,aD_mps2,' ...
                  'speed_mps,heading_deg\n']);
    for k = 1:numel(t_s)
        fprintf(fid, '%.3f,%d,%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.2f\n', ...
                t_s(k), st(k), name{k}, P(:, k), V(:, k), A(:, k), clean(spd(k)), rad2deg(psi_rad));
    end
    fclose(fid);

    fprintf('Mission plan CSV: %d corner waypoints, %d smoothed waypoints (within %.0f mm), %d samples -> %s\n', ...
            size(wp_ned_m, 2), numel(idx), 1e3*tol_m, numel(t_s), out_dir);
end

function idx = thin_path(p, spd, st, tol_m)
% Indices of the fewest samples whose straight-line connection stays within tol_m of p.
% Always kept: first/last sample, stage changes, and every start or end of a stop.
    K = size(p, 2);
    moving = spd > 1e-3;
    brk = [1, find(diff(st) ~= 0 | diff(moving) ~= 0), K];
    brk = unique([brk, brk(2:end-1) + 1]);
    keep = false(1, K);
    keep(brk) = true;
    for b = 1:numel(brk) - 1                        % Douglas-Peucker on each piece, iterative
        stack = [brk(b), brk(b + 1)];
        while ~isempty(stack)
            i0 = stack(end, 1);
            i1 = stack(end, 2);
            stack(end, :) = [];
            if i1 - i0 < 2
                continue
            end
            [d, m] = max(dist_to_segment(p(:, i0 + 1:i1 - 1), p(:, i0), p(:, i1)));
            if d > tol_m
                k = i0 + m;
                keep(k) = true;
                stack = [stack; i0, k; k, i1]; %#ok<AGROW>
            end
        end
    end
    idx = find(keep);
end

function d = dist_to_segment(q, a, b)
% Distance from each column of q to the segment a-b.
    ab = b - a;
    L2 = ab.'*ab;
    if L2 < eps
        d = vecnorm(q - a, 2, 1);
        return
    end
    s = min(max((ab.'*(q - a))/L2, 0), 1);
    d = vecnorm(q - (a + ab*s), 2, 1);
end
