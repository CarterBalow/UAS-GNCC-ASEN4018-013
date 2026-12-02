function var_dot = ClosedLoopQuadrotorEOM(t, var, params, ref)
% ClosedLoopQuadrotorEOM - Wraps the nonlinear QuadrotorEOM with the
% ClosedLoopController (x/y/z outer loops + PID attitude / PD yaw inner
% loop) + motor mixing, so ode45 sees a self-contained closed-loop
% dynamics function. Feedback is recomputed from the current state at
% every integration step.
%
% var is the 23-element augmented state:
%   1:12  - real states [xE yE zE phi theta psi uB vB wB p q r]
%   13:18 - unused Fc/Gc slots, kept only for PlotAllStates compatibility
%           (overwritten in post-processing, not integrated meaningfully)
%   19:23 - integral states [xi_phi; xi_theta; xi_u; xi_v; xi_z]
%           roll/pitch angle-error integrals (attitude PID), x/y velocity-
%           error integrals (cruise PI loops), altitude-error integral (z PID)

x12 = var(1:12);

[Fc, Gc, int_dot] = ClosedLoopController(var, params, ref);

motor_forces = ComputeMotorForces(Fc, Gc, params.d, params.km);

% Wind (zero unless run_all_designs.m set params.wind) + CP offset
wind_NED = WindAtTime(params, t);
r_cp = zeros(3,1); if isfield(params, 'r_cp'), r_cp = params.r_cp; end

xdot12 = QuadrotorEOM(t, x12, params.g, params.m, params.I, ...
    params.d, params.km, params.nu, params.mu, motor_forces, wind_NED, r_cp);

var_dot = [xdot12(1:12); zeros(6,1); int_dot];

end
