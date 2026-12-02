function motor_forces = ComputeMotorForcesThrustVecSeparate(Fz_B, Gc, gam, eta, d, km)
% ComputeMotorForcesThrustVecSeparate - Motor forces for THRUST VEC
% (SEPARATE TILT), given each rotor's ACTUAL tilt (gam_i, eta_i).
%
% With the angles fixed, every force/moment is linear in f. Same split as
% the common-tilt design: the tilts supply the horizontal force, and the
% four motor forces are solved to hit the body-z force and all three
% moments exactly:
%
%   Fz = sum f_i * n_z,i
%   G  = sum f_i * ( r_i x n_i - c_i*km*n_i )
%
% i.e. B(gam,eta) * f = [Fz; L; M; N]  (4x4). With all angles equal this
% is the common-tilt matrix (its first row scaled by n_z); with all angles
% zero it is ComputeMotorForces.m.
%
% Inputs:  Fz_B (N, body-z force, negative = up), Gc = [L;M;N],
%          gam, eta (4x1 actual angles, rad), d, km
% Output:  motor_forces = [f1; f2; f3; f4] (N)

[r, c] = RotorGeometry(d);
B = zeros(4,4);
for i = 1:4
    n = ThrustDirection(gam(i), eta(i));
    B(1,i)   = n(3);
    B(2:4,i) = cross(r(:,i), n) - c(i)*km*n;
end
motor_forces = B \ [Fz_B; Gc(1); Gc(2); Gc(3)];
end
