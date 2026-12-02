function x12_dot = quadrotor_eom(x12, P, f_N, wind_ned_mps)
%QUADROTOR_EOM  12-state nonlinear quadrotor dynamics (X configuration, body FRD).
%   x12 [p_ned_m; euler_rad (3-2-1); v_body_mps; w_body_rps] | f_N 4x1 motor thrusts
%   wind_ned_mps 3x1 | P: m, g, Ix, Iy, Iz, d, km, nu, mu, r_cp
%   Quadratic drag on the air-relative velocity, acting at the center of pressure
%   r_cp, plus quadratic rotational damping.

    phi_rad = x12(4);
    theta_rad = x12(5);
    psi_rad = x12(6);
    v_body_mps = x12(7:9);
    w_body_rps = x12(10:12);
    p_rps = w_body_rps(1);
    q_rps = w_body_rps(2);
    r_rps = w_body_rps(3);

    % Rotor forces and moments
    s_m = P.d/sqrt(2);
    Z_N = -(f_N(1) + f_N(2) + f_N(3) + f_N(4));
    L_Nm = s_m*(-f_N(1) - f_N(2) + f_N(3) + f_N(4));
    M_Nm = s_m*( f_N(1) - f_N(2) - f_N(3) + f_N(4));
    N_Nm = P.km*(f_N(1) - f_N(2) + f_N(3) - f_N(4));

    cph = cos(phi_rad);
    sph = sin(phi_rad);
    cth = cos(theta_rad);
    sth = sin(theta_rad);
    cps = cos(psi_rad);
    sps = sin(psi_rad);
    Q_EB = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;
            cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
            -sth,    sph*cth,               cph*cth];

    % Aerodynamics
    v_rel_mps = v_body_mps - Q_EB.'*wind_ned_mps(:);
    F_aero_N = -P.nu*v_rel_mps.*abs(v_rel_mps);
    G_aero_Nm = -P.mu*w_body_rps.*abs(w_body_rps) + cross(P.r_cp(:), F_aero_N);
    F_N = [0; 0; Z_N] + F_aero_N;
    G_Nm = [L_Nm; M_Nm; N_Nm] + G_aero_Nm;

    p_dot = Q_EB*v_body_mps;
    euler_dot = [p_rps + sph*tan(theta_rad)*q_rps + cph*tan(theta_rad)*r_rps;
                 cph*q_rps - sph*r_rps;
                 (sph*q_rps + cph*r_rps)/cth];
    v_dot = -cross(w_body_rps, v_body_mps) + P.g*[-sth; cth*sph; cth*cph] + F_N/P.m;
    w_dot = [(G_Nm(1) + (P.Iy - P.Iz)*q_rps*r_rps)/P.Ix;
             (G_Nm(2) + (P.Iz - P.Ix)*p_rps*r_rps)/P.Iy;
             (G_Nm(3) + (P.Ix - P.Iy)*p_rps*q_rps)/P.Iz];

    x12_dot = [p_dot; euler_dot; v_dot; w_dot];
end
