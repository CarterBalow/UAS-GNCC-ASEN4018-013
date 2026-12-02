function var_dot = closedloopEOMthrustvec_common(t, var, params, ref)
% closedloopEOMthrustvec_common - Closed-loop dynamics for THRUST VEC
% (COMMON TILT): controller (closedloopthrustvec_common) + tilt-aware
% mixing (ComputeMotorForcesThrustVecCommon) + per-rotor EOM
% (quadrotor_thrustvec, shared with the separate-tilt design), so ode45
% sees one self-contained function.
%
% var is the 29-element augmented state:
%   1:12  - real states [xE yE zE phi theta psi uB vB wB p q r]
%   13:18 - unused Fc/Gc slots, kept only for PlotAllStates compatibility
%   19:23 - integrals [xi_phi; xi_theta; xi_u; xi_v; xi_z]
%   24:29 - servos [gam; gam_dot; gam_int; eta; eta_dot; eta_int]
%
% Mixing uses the ACTUAL servo angles, limited to the +/-30 deg mechanical
% stop, not the commanded ones.

if ~isfield(params, 'tilt_max'), params.tilt_max = deg2rad(30); end
gam = max(min(var(24), params.tilt_max), -params.tilt_max);
eta = max(min(var(27), params.tilt_max), -params.tilt_max);

[T, Gc, int_dot, servo_dot] = closedloopthrustvec_common(var, params, ref);

motor_forces = ComputeMotorForcesThrustVecCommon(T, Gc, gam, eta, params.d, params.km);

% Common tilt: same angle on all four rotors
xdot12 = quadrotor_thrustvec(t, var(1:12), params.g, params.m, params.I, ...
    params.d, params.km, params.nu, params.mu, motor_forces, ...
    gam*ones(4,1), eta*ones(4,1), WindAtTime(params, t), CpOffset(params));

var_dot = [xdot12(1:12); zeros(6,1); int_dot; servo_dot];
end

function r_cp = CpOffset(params)
r_cp = zeros(3,1); if isfield(params, 'r_cp'), r_cp = params.r_cp; end
end
