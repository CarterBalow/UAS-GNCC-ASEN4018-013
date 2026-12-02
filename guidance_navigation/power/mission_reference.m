function [p_ned_m, v_ned_mps, a_ned_mps2] = mission_reference(M, t_s)
%MISSION_REFERENCE  Mission p, v, a (NED) at t_s, linearly interpolated from the sampled profile.
%   M.t_s Kx1 uniform, M.p_m / M.v_mps / M.a_mps2 Kx3 | outside the profile: end point, a = 0

    dt_s = M.t_s(2) - M.t_s(1);
    u = (t_s - M.t_s(1))/dt_s;
    k = floor(u) + 1;

    if k < 1
        p_ned_m = M.p_m(1, :).';
        v_ned_mps = M.v_mps(1, :).';
        a_ned_mps2 = zeros(3, 1);
        return
    elseif k >= numel(M.t_s)
        p_ned_m = M.p_m(end, :).';
        v_ned_mps = M.v_mps(end, :).';
        a_ned_mps2 = zeros(3, 1);
        return
    end

    a = u - (k - 1);
    p_ned_m = ((1 - a)*M.p_m(k, :) + a*M.p_m(k+1, :)).';
    v_ned_mps = ((1 - a)*M.v_mps(k, :) + a*M.v_mps(k+1, :)).';
    a_ned_mps2 = ((1 - a)*M.a_mps2(k, :) + a*M.a_mps2(k+1, :)).';
end
