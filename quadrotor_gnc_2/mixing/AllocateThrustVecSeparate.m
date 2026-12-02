function [gam_ref, eta_ref, f_ln, sat, gam_raw, eta_raw] = AllocateThrustVecSeparate(F_B, Gc, d, km, tilt_max)
% AllocateThrustVecSeparate - Per-rotor tilt commands for THRUST VEC
% (SEPARATE TILT): each rotor i has its own gam_i (about body-y) and
% eta_i (about body-x).
%
% Trick: use each rotor's force VECTOR u_i = f_i*n_i (3x1) as the
% unknown. The total wrench is then LINEAR in u:
%
%   [F; G] = A * [u_1; u_2; u_3; u_4],
%   A = [ I3            I3            I3            I3           ;
%         [r_1]x-c_1kmI [r_2]x-c_2kmI [r_3]x-c_3kmI [r_4]x-c_4kmI ]
%
% 6 equations, 12 unknowns -> take the least-norm solution u = A^+ w
% (smallest total rotor force that produces the wrench). Then each rotor
% is just a 3D force vector:
%   f_i   = |u_i|
%   gam_i = atan( u_x,i / -u_z,i )
%   eta_i = asin( u_y,i / f_i )
% each saturated to +/- tilt_max.
%
% For a pure force request the least-norm answer is u_i = F/4 (all rotors
% identical = common tilt); rotors only tilt differently when moments are
% requested -- most noticeably yaw, where tilting at the arm tips has ~9x
% the authority of rotor drag torque.
%
% Inputs:  F_B (3x1, N), Gc (3x1, N*m), d, km, tilt_max (rad)
% Outputs: gam_ref, eta_ref (4x1, saturated), f_ln (4x1 least-norm thrust,
%          reference only -- the actual motor forces are re-solved from the
%          ACTUAL angles in ComputeMotorForcesThrustVecSeparate), sat (1x2
%          logical: any gam / any eta saturated), gam_raw, eta_raw (4x1,
%          before saturation)

persistent A_pinv d_last km_last
if isempty(A_pinv) || d ~= d_last || km ~= km_last
    [r, c] = RotorGeometry(d);
    A = zeros(6, 12);
    for i = 1:4
        rx = [    0,   -r(3,i),  r(2,i);
               r(3,i),    0,    -r(1,i);
              -r(2,i),  r(1,i),    0   ];      % [r_i]x (cross-product matrix)
        cols = 3*i-2 : 3*i;
        A(1:3, cols) = eye(3);
        A(4:6, cols) = rx - c(i)*km*eye(3);
    end
    A_pinv = pinv(A);
    d_last = d; km_last = km;
end

u = A_pinv * [F_B(:); Gc(:)];
U = reshape(u, 3, 4);                 % column i = u_i

f_ln    = sqrt(sum(U.^2, 1))';
gam_raw = atan2(U(1,:), -U(3,:))';
eta_raw = asin(max(min(U(2,:)' ./ max(f_ln, eps), 1), -1));

gam_ref = max(min(gam_raw, tilt_max), -tilt_max);
eta_ref = max(min(eta_raw, tilt_max), -tilt_max);
sat = [any(abs(gam_raw) >= tilt_max), any(abs(eta_raw) >= tilt_max)];
end
