function mission = marker_halt(mission, marker_ne_m, half_width_m, half_length_m, hover_s, v_max_mps, a_max_mps2, dt_s)
%MARKER_HALT  Cut the search short when the marker comes into camera view.
%   Search runs until the marker is inside the rectangular camera footprint (half-sizes
%   across and along the lanes, with yaw held at the lane heading mission.psi), then
%   brakes in a straight line at a_max_mps2, flies straight (rest to rest, trapezoidal
%   speed) to the point above the marker, hovers hover_s there, and returns straight home.
%   The stop, the leg to the marker and the hover count as search time (see mission_eval).
%   Marker never seen: no change.

    u = [cos(mission.psi); sin(mission.psi)];        % along the lanes
    t = 0:dt_s:mission.T(3);
    for k = 1:numel(t)
        [p0, v0] = traj_eval(mission.search, t(k));
        d = marker_ne_m - p0(1:2);
        if abs(u.'*d) <= half_length_m && abs(u(1)*d(2) - u(2)*d(1)) <= half_width_m
            speed = norm(v0);
            e = zeros(3, 1);
            if speed > 0
                e = v0 / speed;
            end
            p_stop = p0 + speed^2/(2*a_max_mps2)*e;
            t_stop = speed / a_max_mps2;

            % straight leg from the stop point to the point above the marker
            p_mk = [marker_ne_m(:); p_stop(3)];
            L = norm(p_mk - p_stop);
            eg = zeros(3, 1);
            if L > 0
                eg = (p_mk - p_stop) / L;
            end
            vg = min(v_max_mps, sqrt(L*a_max_mps2));  % peak speed (triangular if the leg is short)
            t_go = 0;
            if vg > 0
                t_go = 2*vg/a_max_mps2 + (L - vg^2/a_max_mps2)/vg;
            end

            mission.halt = struct('t0', t(k), 'p0', p0, 'e', e, 'speed', speed, 'a', a_max_mps2, 't_stop', t_stop, ...
                                  'p1', p_stop, 'eg', eg, 'L', L, 'vg', vg, 't_go', t_go);
            mission.return_home = smooth_path([p_mk, mission.p_end(:, 4)], 2, false(1, 2), v_max_mps, a_max_mps2, mission.psi);
            mission.T(3) = t(k) + t_stop + t_go + hover_s;
            mission.T(4) = mission.return_home.T;
            mission.p_end(:, 3) = p_mk;
            return
        end
    end
end
