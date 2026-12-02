function var_dot = closedloopEOMthrustvec_separate(t, var, params, ref)
% closedloopEOMthrustvec_separate - Closed-loop dynamics for THRUST VEC
% (SEPARATE TILT): controller (closedloopthrustvec_separate) + per-rotor
% mixing (ComputeMotorForcesThrustVecSeparate) + per-rotor EOM
% (quadrotor_thrustvec, shared with the common-tilt design).
%
% var is the 47-element augmented state:
%   1:12  - real states [xE yE zE phi theta psi uB vB wB p q r]
%   13:18 - unused Fc/Gc slots, kept only for PlotAllStates compatibility
%   19:23 - integrals [xi_phi; xi_theta; xi_u; xi_v; xi_z]
%   24:47 - servos, 6 per rotor: [gam_i; gam_i_dot; gam_i_int;
%                                 eta_i; eta_i_dot; eta_i_int]
%
% Mixing uses each rotor's ACTUAL angles, limited to the +/-30 deg
% mechanical stop.

[gam, eta] = SeparateTiltAngles(var, params);

[Fz_B, Gc, int_dot, servo_dot] = closedloopthrustvec_separate(var, params, ref);

motor_forces = ComputeMotorForcesThrustVecSeparate(Fz_B, Gc, gam, eta, params.d, params.km);

xdot12 = quadrotor_thrustvec(t, var(1:12), params.g, params.m, params.I, ...
    params.d, params.km, params.nu, params.mu, motor_forces, gam, eta, ...
    WindAtTime(params, t), CpOffset(params));

var_dot = [xdot12(1:12); zeros(6,1); int_dot; servo_dot];
end

function r_cp = CpOffset(params)
r_cp = zeros(3,1); if isfield(params, 'r_cp'), r_cp = params.r_cp; end
end
