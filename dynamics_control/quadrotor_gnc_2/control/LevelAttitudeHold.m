function [Gc, att_int_dot] = LevelAttitudeHold(var, params, ref)
% LevelAttitudeHold - Inner loop for BOTH thrust-vectoring designs: holds
% the airframe LEVEL (phi_ref = theta_ref = 0) and holds heading ref.psi.
%   Roll/pitch: PID, 3rd-order pole placement (T1=0.5, T2=0.05, T3=1 s),
%               identical gains to the body-tilt design.
%   Yaw:        PD angle hold, Iz*s^2 + kd*s + kp with poles at 0.5, 0.2 s.
%
% Outputs:
%   Gc          - [L; M; N] desired control moment (N*m)
%   att_int_dot - [phi_err; theta_err] -> d/dt of xi_phi, xi_theta (19:20)

if ~isfield(ref, 'psi'), ref.psi = 0; end
Ix = params.Ix; Iy = params.Iy; Iz = params.Iz;

phi = var(4); theta = var(5); psi = var(6);
p = var(10); q = var(11); r = var(12);
xi_phi = var(19); xi_theta = var(20);

T1 = .5; T2 = .05; T3 = 1;
l1 = -1/T1; l2 = -1/T2; l3 = -1/T3;
kp_roll  = Ix*(l1*l2 + l1*l3 + l2*l3);
kd_roll  = -Ix*(l1 + l2 + l3);
ki_roll  = -Ix*l1*l2*l3;
kp_pitch = Iy*(l1*l2 + l1*l3 + l2*l3);
kd_pitch = -Iy*(l1 + l2 + l3);
ki_pitch = -Iy*l1*l2*l3;

Tpsi1 = 0.5; Tpsi2 = 0.2;
kp_yaw = Iz*(1/Tpsi1)*(1/Tpsi2);
kd_yaw = Iz*(1/Tpsi1 + 1/Tpsi2);

phi_err   = phi;      % phi_ref   = 0
theta_err = theta;    % theta_ref = 0
psi_err   = atan2(sin(psi - ref.psi), cos(psi - ref.psi));

L = -kp_roll*phi_err    - kd_roll*p  - ki_roll*xi_phi;
M = -kp_pitch*theta_err - kd_pitch*q - ki_pitch*xi_theta;
N = -kp_yaw*psi_err     - kd_yaw*r;

Gc = [L; M; N];
att_int_dot = [phi_err; theta_err];
end
