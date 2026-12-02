function motor_forces = ComputeMotorForcesThrustVecCommon(T, Gc, gam, eta, d, km)
% ComputeMotorForcesThrustVecCommon - Motor-force allocation for THRUST VEC
% (COMMON TILT): all four rotors share one (gam, eta).
%
% With all four rotors at the same tilt (gam, eta), the shared thrust
% direction is n = [n_x; n_y; n_z] (see ThrustDirection.m). Summing the
% per-rotor force/moment
%   F_i = f_i*n,   G_i = r_i x (f_i*n) - c_i*km*f_i*n
% over i = 1..4 gives, for fixed (gam, eta), a system LINEAR in f:
%
%   T = sum f_i
%   L = sum f_i*( n_z*r_y,i - km*c_i*n_x )
%   M = sum f_i*(-n_z*r_x,i - km*c_i*n_y )
%   N = sum f_i*( n_y*r_x,i - n_x*r_y,i - km*c_i*n_z )
%
% i.e.  A(gam,eta) * f = [T; L; M; N]. At gam = eta = 0 this is exactly the
% matrix in ComputeMotorForces.m (with Zc = -T).
%
% Use the ACTUAL servo angles here (not the commanded ones) so the
% moments the inner loop asks for are what the motors really produce.
%
% Inputs:
%   T        - total thrust magnitude (N, positive)
%   Gc       - [L; M; N] desired control moment (N*m)
%   gam, eta - actual common propeller tilt angles (rad)
%   d, km    - arm length (m), motor torque constant
% Output:
%   motor_forces - [f1; f2; f3; f4] (N)

[r, c] = RotorGeometry(d);
n = ThrustDirection(gam, eta);

A = zeros(4,4);
for i = 1:4
    A(1,i) = 1;
    A(2,i) =  n(3)*r(2,i) - km*c(i)*n(1);
    A(3,i) = -n(3)*r(1,i) - km*c(i)*n(2);
    A(4,i) =  n(2)*r(1,i) - n(1)*r(2,i) - km*c(i)*n(3);
end

motor_forces = A \ [T; Gc(1); Gc(2); Gc(3)];
end
