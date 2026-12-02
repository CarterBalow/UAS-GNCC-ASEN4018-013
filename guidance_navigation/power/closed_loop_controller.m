function [F_body_N, G_body_Nm, xi_dot] = closed_loop_controller(x12, xi, P, G, cmd)
%CLOSED_LOOP_CONTROLLER  Body-tilt cascade: velocity PI -> tilt and thrust -> attitude PID.
%   x12 [p_ned_m; euler_rad (3-2-1); v_body_mps; w_body_rps] state seen by the controller
%   xi 5x1 integrals [roll; pitch; v_N; v_E; v_D] | P vehicle params | G outer-loop gains
%   cmd.v_ned_mps velocity command | cmd.a_ff_ned_mps2 feedforward | cmd.psi_rad yaw
%   F_body_N [0; 0; -T] thrust | G_body_Nm [L; M; N] moments | xi_dot integrand
%   Tilt from small-angle inversion in the heading frame; thrust projected through the
%   actual tilt. Each velocity integral freezes while its tilt or thrust command saturates.

    phi_rad = x12(4);
    theta_rad = x12(5);
    psi_rad = x12(6);
    p_rps = x12(10);
    q_rps = x12(11);
    r_rps = x12(12);

    cph = cos(phi_rad);
    sph = sin(phi_rad);
    cth = cos(theta_rad);
    sth = sin(theta_rad);
    cps = cos(psi_rad);
    sps = sin(psi_rad);
    Q_EB = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;
            cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
            -sth,    sph*cth,               cph*cth];
    v_ned_mps = Q_EB*x12(7:9);

    % Velocity PI with acceleration feedforward (NED)
    v_cmd_mps = max(min(cmd.v_ned_mps, G.v_cap_mps), -G.v_cap_mps);
    e_v_mps = v_ned_mps - v_cmd_mps;
    a_des_mps2 = cmd.a_ff_ned_mps2 - G.kp_vel.*e_v_mps - G.ki_vel.*xi(3:5);

    % Horizontal acceleration -> tilt (heading frame)
    ax_H = cps*a_des_mps2(1) + sps*a_des_mps2(2);
    ay_H = -sps*a_des_mps2(1) + cps*a_des_mps2(2);
    tilt_lim_rad = P.att.tilt_lim;
    theta_raw_rad = -ax_H/P.g;
    phi_raw_rad = ay_H/P.g;
    theta_ref_rad = max(min(theta_raw_rad, tilt_lim_rad), -tilt_lim_rad);
    phi_ref_rad = max(min(phi_raw_rad, tilt_lim_rad), -tilt_lim_rad);

    % Vertical acceleration -> thrust
    tilt_cos = max(cph*cth, cos(tilt_lim_rad + deg2rad(15)));   % guard against /0
    T_cmd_N = P.m*(P.g - a_des_mps2(3))/tilt_cos;
    T_max_N = 4*P.f_max;
    T_N = max(min(T_cmd_N, T_max_N), 0);
    F_body_N = [0; 0; -T_N];

    % Anti-windup
    sat = [abs(theta_raw_rad) >= tilt_lim_rad;
           abs(phi_raw_rad) >= tilt_lim_rad;
           (T_cmd_N > T_max_N && e_v_mps(3) > 0) || (T_cmd_N < 0 && e_v_mps(3) < 0)];

    % Attitude: roll/pitch PID (gains from mission_params), yaw PD with poles at -1/Tpsi
    A = P.att;
    kp_yaw = P.Iz/(A.Tpsi(1)*A.Tpsi(2));
    kd_yaw = P.Iz*(1/A.Tpsi(1) + 1/A.Tpsi(2));
    e_phi_rad = phi_rad - phi_ref_rad;
    e_theta_rad = theta_rad - theta_ref_rad;
    e_psi_rad = atan2(sin(psi_rad - cmd.psi_rad), cos(psi_rad - cmd.psi_rad));
    G_body_Nm = [-A.kp_roll*e_phi_rad - A.kd_roll*p_rps - A.ki_roll*xi(1);
                 -A.kp_pitch*e_theta_rad - A.kd_pitch*q_rps - A.ki_pitch*xi(2);
                 -kp_yaw*e_psi_rad - kd_yaw*r_rps];

    xi_dot = [e_phi_rad; e_theta_rad; e_v_mps.*~sat];
end
