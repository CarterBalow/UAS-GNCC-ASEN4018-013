function f_N = compute_motor_forces(F_body_N, G_body_Nm, d_m, km)
%COMPUTE_MOTOR_FORCES  X-configuration mixer: body thrust and moments -> four motor thrusts.
%   F_body_N [X; Y; Z] (Z used) | G_body_Nm [L; M; N] | d_m arm length | km torque constant
%   Z = -sum(f),  L = s(-f1 - f2 + f3 + f4),  M = s(f1 - f2 - f3 + f4),
%   N = km(f1 - f2 + f3 - f4),  s = d/sqrt(2)

    s_m = d_m/sqrt(2);
    A = [ -1,   -1,   -1,   -1;
         -s_m, -s_m,  s_m,  s_m;
          s_m, -s_m, -s_m,  s_m;
          km,  -km,   km,  -km];
    f_N = A\[F_body_N(3); G_body_Nm(1); G_body_Nm(2); G_body_Nm(3)];
end
