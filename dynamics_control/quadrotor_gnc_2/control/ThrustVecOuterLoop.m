function [F_B, ev, dbg] = ThrustVecOuterLoop(var, params, ref)
% ThrustVecOuterLoop - Shared outer loop for BOTH thrust-vectoring designs
% (common tilt and separate tilt). Identical cascade to the body-tilt
% controller -- per axis, (position ->) saturated velocity command -> PI:
%   v_cmd = VelocityCommand(...)
%   rddot = -kp*(r_dot_E - v_cmd) - ki*xi
% -- then, instead of converting the acceleration to body tilt, converts
% it to the force the PROPS must produce, in the body frame:
%   F_des^B = m * Q_{B/E} * ( rddot_des - g*z_hat_E )
%
% Inputs:  var (state, uses 1:12 and integrals 21:23), params, ref
% Outputs:
%   F_B - 3x1 desired control force, body frame (N)
%   ev  - 3x1 velocity errors [ex_v; ey_v; ez_v] (integrand of xi_u/v/z;
%         the caller applies its own anti-windup before integrating)
%   dbg - struct: vx/vy/vz_cmd, xE/yE/zE_dot, Q_EB

m = params.m; g = params.g;

xE = var(1); yE = var(2); zE = var(3);
phi = var(4); theta = var(5); psi = var(6);
VB = var(7:9); VB = VB(:);
xi_u = var(21); xi_v = var(22); xi_z = var(23);

if ~all(isfield(ref, {'u_max', 'v_max', 'w_max'}))
    error('%s: ref has no speed caps (u_max/v_max/w_max). Merge in LoadTunedGains(root_dir, ...)', mfilename);
end
if ~isfield(ref, 'x_mode'), ref.x_mode = 'position'; end
if ~isfield(ref, 'y_mode'), ref.y_mode = 'position'; end
if ~isfield(ref, 'z_mode'), ref.z_mode = 'position'; end

% --- Inertial velocity: V^E = Q_{E/B} V^B ---
cph = cos(phi); sph = sin(phi);
cth = cos(theta); sth = sin(theta);
cps = cos(psi); sps = sin(psi);
Q_EB = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;
        cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
        -sth,    sph*cth,               cph*cth];
VE = Q_EB * VB;

% --- Velocity commands + PI velocity loops ---
vx_cmd = VelocityCommand(ref.x_mode, ref, 'x', 'vx', ref.kpx_pos, xE, ref.u_max);
vy_cmd = VelocityCommand(ref.y_mode, ref, 'y', 'vy', ref.kpy_pos, yE, ref.v_max);
vz_cmd = VelocityCommand(ref.z_mode, ref, 'z', 'vz', ref.kpz_pos, zE, ref.w_max);

ev = VE - [vx_cmd; vy_cmd; vz_cmd];
rddot_des = [-ref.kpu*ev(1) - ref.kiu*xi_u;
             -ref.kpv*ev(2) - ref.kiv*xi_v;
             -ref.kpw*ev(3) - ref.kiw*xi_z];

% --- Desired force, body frame (Q_{B/E} = Q_{E/B}^T) ---
F_B = Q_EB' * ( m*(rddot_des - [0; 0; g]) );

dbg = struct('vx_cmd', vx_cmd, 'vy_cmd', vy_cmd, 'vz_cmd', vz_cmd, ...
             'xE_dot', VE(1), 'yE_dot', VE(2), 'zE_dot', VE(3), 'Q_EB', Q_EB);
end
