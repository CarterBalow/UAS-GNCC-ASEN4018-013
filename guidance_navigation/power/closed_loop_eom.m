function [x_dot, info] = closed_loop_eom(t_s, x, P, G, M, wind_ned_mps, est_err)
%CLOSED_LOOP_EOM  Closed-loop quadrotor flying the sampled mission reference.
%   x 21x1 [x12 true state; 5 controller integrals; 4 actual motor thrusts N]
%   x12 = [p_ned_m; euler_rad (3-2-1); v_body_mps; w_body_rps]
%   G controller ref struct: D&C gains (GB from run_all_designs.m), 'velocity' modes
%   M sampled mission (see mission_reference) | wind_ned_mps 3x1 mean + gust
%   est_err 12x1 estimate minus truth; the controller sees x12 + est_err
%   Velocity command v_mis + kp_pos*(p_mis - p_est), mission acceleration fed forward,
%   into D&C's ClosedLoopController (same call as D&C's RobustClosedLoopEOM).
%   Motors: tau_m*f_dot + f = sat(f_cmd, f_min, f_max).

    x12 = x(1:12);
    xi = x(13:17);
    f_N = x(18:21);
    x12_est = x12 + est_err(:);

    [p_ref_m, v_ref_mps, a_ref_mps2] = mission_reference(M, t_s);
    ref = G;
    ref.vx = v_ref_mps(1) + G.kpx_pos*(p_ref_m(1) - x12_est(1));
    ref.vy = v_ref_mps(2) + G.kpy_pos*(p_ref_m(2) - x12_est(2));
    ref.vz = v_ref_mps(3) + G.kpz_pos*(p_ref_m(3) - x12_est(3));
    if G.acc_ff
        ref.ax_ff = a_ref_mps2(1);  ref.ay_ff = a_ref_mps2(2);  ref.az_ff = a_ref_mps2(3);
    end

    % D&C state layout: 1:12 state, 19:23 integrals [phi theta u v z] (same order as xi)
    var = zeros(23, 1);
    var(1:12) = x12_est;
    var(19:23) = xi;
    [F_body_N, G_body_Nm, xi_dot] = ClosedLoopController(var, P, ref);
    f_cmd_N = compute_motor_forces(F_body_N, G_body_Nm, P.d, P.km);
    f_dot = (min(max(f_cmd_N, P.f_min), P.f_max) - f_N)/P.tau_m;

    x_dot = [quadrotor_eom(x12, P, f_N, wind_ned_mps); xi_dot(:); f_dot];
    info = struct('f_cmd_N', f_cmd_N, 'f_N', f_N, 'p_ref_m', p_ref_m);
end
