function [Fz_B, Gc, int_dot, servo_dot, dbg] = closedloopthrustvec_separate(var, params, ref)
% closedloopthrustvec_separate - Controller for THRUST VEC (SEPARATE
% TILT): each of the four propellers has its OWN gamma_i (about body-y)
% and eta_i (about body-x), +/-30 deg. Body is held level. 8 servos.
%
% 1) Outer loop (shared, ThrustVecOuterLoop): v_cmd cascade -> desired
%    body-frame force F_des^B = m Q_{B/E} (rddot_des - g z_hat_E).
% 2) Inner loop (shared, LevelAttitudeHold): phi = theta = 0, yaw hold
%    -> desired moment G_des.
% 3) Allocation (AllocateThrustVecSeparate): least-norm u = A^+ [F; G]
%    over the four rotor force vectors -> per-rotor angle commands
%    gam_i,ref, eta_i,ref (sat +/-30).
% 4) Servos (shared, TiltServo, I-PD): drive each angle to its command.
% Motor forces then come from ComputeMotorForcesThrustVecSeparate, which
% solves body-z force + all three moments exactly from the ACTUAL angles.
%
% Compared with common tilt, the extra freedom only shows up when moments
% are requested (rotors tilt differently to help make them); for a pure
% force request all four rotors end up at the same angle.
%
% State layout (47 elements):
%   1:12  real states [xE yE zE phi theta psi uB vB wB p q r]
%   13:18 unused Fc/Gc slots (plotting only)
%   19:23 integrals [xi_phi; xi_theta; xi_u; xi_v; xi_z]
%   24:47 servos, 6 per rotor, rotor i at 24+6(i-1) :
%         [gam_i; gam_i_dot; gam_i_int; eta_i; eta_i_dot; eta_i_int]
%
% Outputs:
%   Fz_B      - body-z force demand (N, negative = up) for the mixing
%   Gc        - [L; M; N] desired control moment (N*m)
%   int_dot   - d/dt of states 19:23
%   servo_dot - d/dt of states 24:47
%   dbg       - intermediate signals for plotting

if ~isfield(params, 'tilt_max'), params.tilt_max = deg2rad(30); end
tilt_max = params.tilt_max;

% --- 1) Outer loop -> desired body force ---
[F_B, ev, dbg] = ThrustVecOuterLoop(var, params, ref);

% --- 2) Inner loop: level body + yaw hold ---
[Gc, att_int_dot] = LevelAttitudeHold(var, params, ref);

% --- 3) Per-rotor allocation ---
[gam_ref, eta_ref, f_ln, sat] = AllocateThrustVecSeparate(F_B, Gc, params.d, params.km, tilt_max);

% --- Anti-windup: freeze x/y velocity integrators while any rotor's
%     gamma/eta command is saturated ---
int_dot = [att_int_dot; ev(1)*~sat(1); ev(2)*~sat(2); ev(3)];

% --- 4) Eight servos ---
servo_dot = zeros(24,1);
for i = 1:4
    k = 24 + 6*(i-1);                 % index into var of gam_i
    servo_dot(6*(i-1)+(1:3)) = TiltServo(var(k:k+2),   gam_ref(i));
    servo_dot(6*(i-1)+(4:6)) = TiltServo(var(k+3:k+5), eta_ref(i));
end

Fz_B = F_B(3);

dbg.gam_ref = gam_ref;  dbg.eta_ref = eta_ref;
dbg.F_B = F_B;  dbg.Gc = Gc;  dbg.f_ln = f_ln;  dbg.sat = sat;
end
