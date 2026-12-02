function [T, Gc, int_dot, servo_dot, dbg] = closedloopthrustvec_common(var, params, ref)
% closedloopthrustvec_common - Controller for THRUST VEC (COMMON TILT):
% all four propellers tilt TOGETHER -- one gamma (about body-y, forward)
% and one eta (about body-x, lateral) shared by every rotor, +/-30 deg.
% Body is held level. 2 servos.
%
% 1) Outer loop (shared, ThrustVecOuterLoop): v_cmd cascade -> desired
%    body-frame force F_des^B = m Q_{B/E} (rddot_des - g z_hat_E).
% 2) Point the shared thrust direction at it:
%      gam_ref = atan( F_x / -F_z ),  eta_ref = asin( F_y / |F| )  (sat +/-30)
% 3) Total thrust meets the body-z demand through the ACTUAL tilt:
%      T = -F_z / (cos(gam)cos(eta))
% 4) Inner loop (shared, LevelAttitudeHold): phi = theta = 0, yaw hold.
% 5) Servos (shared, TiltServo): I-PD, no overshoot.
% Motor forces then come from ComputeMotorForcesThrustVecCommon (4x4).
%
% State layout (29 elements):
%   1:12  real states [xE yE zE phi theta psi uB vB wB p q r]
%   13:18 unused Fc/Gc slots (plotting only)
%   19:23 integrals [xi_phi; xi_theta; xi_u; xi_v; xi_z]
%   24:29 servos [gam; gam_dot; gam_int; eta; eta_dot; eta_int]
%
% Outputs:
%   T         - total thrust magnitude (N)
%   Gc        - [L; M; N] desired control moment (N*m)
%   int_dot   - d/dt of states 19:23
%   servo_dot - d/dt of states 24:29
%   dbg       - intermediate signals for plotting

if ~isfield(params, 'f_max'), params.f_max = Inf; end
if ~isfield(params, 'tilt_max'), params.tilt_max = deg2rad(30); end
tilt_max = params.tilt_max;

gam = var(24); eta = var(27);

% --- 1) Outer loop -> desired body force ---
[F_B, ev, dbg] = ThrustVecOuterLoop(var, params, ref);

% --- 2) Common tilt commands ---
F_mag = norm(F_B);
gam_ref_raw = atan2(F_B(1), -F_B(3));
eta_ref_raw = asin(max(min(F_B(2)/F_mag, 1), -1));
gam_ref = max(min(gam_ref_raw, tilt_max), -tilt_max);
eta_ref = max(min(eta_ref_raw, tilt_max), -tilt_max);

% --- 3) Total thrust through the actual (hard-stopped) tilt ---
gam_act = max(min(gam, tilt_max), -tilt_max);
eta_act = max(min(eta, tilt_max), -tilt_max);
T_cmd = -F_B(3) / (cos(gam_act)*cos(eta_act));
T_max = 4*params.f_max;
T = max(min(T_cmd, T_max), 0);

% --- Anti-windup on the velocity integrators ---
x_sat = abs(gam_ref_raw) >= tilt_max;
y_sat = abs(eta_ref_raw) >= tilt_max;
z_sat = (T_cmd > T_max && ev(3) > 0) || (T_cmd < 0 && ev(3) < 0);

% --- 4) Inner loop: level body + yaw hold ---
[Gc, att_int_dot] = LevelAttitudeHold(var, params, ref);

int_dot = [att_int_dot; ev(1)*~x_sat; ev(2)*~y_sat; ev(3)*~z_sat];

% --- 5) Servos ---
servo_dot = [TiltServo(var(24:26), gam_ref);
             TiltServo(var(27:29), eta_ref)];

dbg.gam_ref = gam_ref;  dbg.eta_ref = eta_ref;
dbg.T = T;  dbg.F_B = F_B;  dbg.x_sat = x_sat;  dbg.y_sat = y_sat;
end
