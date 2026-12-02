function [p_ned_m, v_ned_mps, a_ned_mps2, psi_rad, psi_dot_rps, done] = mission_eval(mission, stage, t_stage_s) %#codegen
%MISSION_EVAL  Reference p, v, a, yaw for a stage at time t_stage_s since that stage began.
%   stage: 0 idle on ground, 1 takeoff, 2 transit, 3 search, 4 return, 5 landing, 6 landed
%   done: stage trajectory finished (holding its end point at rest).

    p_ned_m = mission.home_ned_m;
    v_ned_mps = zeros(3, 1);
    a_ned_mps2 = zeros(3, 1);
    psi_rad = mission.psi;
    psi_dot_rps = 0;
    done = true;

    switch stage
        case 1
            [p_ned_m, v_ned_mps, a_ned_mps2, psi_rad, psi_dot_rps] = traj_eval(mission.takeoff, t_stage_s);
        case 2
            [p_ned_m, v_ned_mps, a_ned_mps2, psi_rad, psi_dot_rps] = traj_eval(mission.transit, t_stage_s);
        case 3
            if t_stage_s < mission.halt.t0
                [p_ned_m, v_ned_mps, a_ned_mps2, psi_rad, psi_dot_rps] = traj_eval(mission.search, t_stage_s);
            else
                [p_ned_m, v_ned_mps, a_ned_mps2] = halt_eval(mission.halt, t_stage_s - mission.halt.t0);
            end
        case 4
            [p_ned_m, v_ned_mps, a_ned_mps2, psi_rad, psi_dot_rps] = traj_eval(mission.return_home, t_stage_s);
        case 5
            [p_ned_m, v_ned_mps, a_ned_mps2, psi_rad, psi_dot_rps] = traj_eval(mission.landing, t_stage_s);
    end

    if stage >= 1 && stage <= 5
        done = t_stage_s >= mission.T(stage);
    end
end

% After a marker sighting: straight-line stop, straight rest-to-rest leg to the point
% above the marker (trapezoidal speed, peak h.vg), then hold there at rest.
function [p, v, a] = halt_eval(h, tau)
    if tau < h.t_stop
        p = h.p0 + (h.speed*tau - 0.5*h.a*tau^2)*h.e;
        v = (h.speed - h.a*tau)*h.e;
        a = -h.a*h.e;
        return
    end

    s = 0;
    sd = 0;
    sdd = 0;

    if h.vg > 0
        tg = min(tau - h.t_stop, h.t_go);
        ta = h.vg/h.a;                             % accel / decel time

        if tg < ta
            s = 0.5*h.a*tg^2;
            sd = h.a*tg;
            sdd = h.a;
        elseif tg < h.t_go - ta
            s = 0.5*h.a*ta^2 + h.vg*(tg - ta);
            sd = h.vg;
        else
            r = h.t_go - tg;
            s = h.L - 0.5*h.a*r^2;
            sd = h.a*r;
            sdd = -h.a*(r > 0);
        end
    end

    p = h.p1 + s*h.eg;
    v = sd*h.eg;
    a = sdd*h.eg;
end
