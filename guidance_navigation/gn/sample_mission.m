function [t_s, p_ned_m, v_ned_mps, a_ned_mps2, stage] = sample_mission(mission, dt_s)
%SAMPLE_MISSION  Mission reference from takeoff to landed, sampled every dt_s.
%   Runs mission_sequencer + mission_eval with the vehicle on the reference.
%   t_s 1xK | p_ned_m, v_ned_mps, a_ned_mps2 3xK | stage 1xK (ends at 6, landed)

    clear mission_sequencer
    K = ceil((sum(mission.T) + 10)/dt_s);
    t_s = (0:K-1)*dt_s;
    p_ned_m = zeros(3, K);
    v_ned_mps = p_ned_m;
    a_ned_mps2 = p_ned_m;
    stage = zeros(1, K);
    p_meas_m = mission.home_ned_m;

    for i = 1:K
        [stage(i), t_in_s] = mission_sequencer(mission, t_s(i), true, p_meas_m);
        [p_ned_m(:, i), v_ned_mps(:, i), a_ned_mps2(:, i)] = mission_eval(mission, stage(i), t_in_s);
        p_meas_m = p_ned_m(:, i);

        if stage(i) == 6
            break
        end
    end

    t_s = t_s(1:i);
    p_ned_m = p_ned_m(:, 1:i);
    v_ned_mps = v_ned_mps(:, 1:i);
    a_ned_mps2 = a_ned_mps2(:, 1:i);
    stage = stage(1:i);
    clear mission_sequencer
end
