function [x_dot, info] = RobustClosedLoopEOM(t, x, P, ref0, M, wind_NED, meas_noise)
% RobustClosedLoopEOM - Closed-loop quadrotor flying the mission profile:
%
%   mission p,v,a(t) -> velocity command + accel feedforward -> ClosedLoopController (your
%   body-tilt cascade, unchanged) -> ComputeMotorForces (mixer) ->
%   saturation [f_min, f_max] -> first-order motor lag -> RobustQuadrotorEOM
%   (wind/gust drag + CP moment)
%
% The controller sees a MEASURED state (true state + sensor noise); the
% plant integrates the TRUE state.
%
% State x (27 elements):
%   1:12   real states [xE yE zE phi theta psi uB vB wB p q r]
%   13     tau, mission (reference) time, when ref0.progress = true; else unused
%   14:18  unused (kept so the 1:23 layout matches ClosedLoopController)
%   19:23  controller integrals [xi_phi xi_theta xi_u xi_v xi_z]
%   24:27  actual motor thrusts [f1 f2 f3 f4] (N)
%
% Velocity command per axis (mission tracking, inertial NED):
%   v_cmd = v_mis(t) + kpos*(p_mis(t) - p_meas)
% i.e. the mission velocity as feedforward plus your position-loop gain
% pulling the vehicle back onto the mission path. With ref0.acc_ff = true
% the mission acceleration a_mis(t) is also fed forward:
%   r_ddot_des = a_mis(t) - kp*(r_dot - v_cmd) - ki*int(r_dot - v_cmd) It is passed to
% ClosedLoopController in 'velocity' mode, so the PI velocity loop, tilt
% inversion, thrust law and attitude PID are exactly your existing ones.
%
% Inputs:
%   ref0       - ref struct: body-tilt gains (GB.*) + caps + mode fields
%   M          - mission struct (t, pos, vel)
%   wind_NED   - wind (mean + gust) at this step, 3x1 (m/s), held over the step
%   meas_noise - 12x1 sensor noise added to x(1:12) for the controller
%
% Outputs:
%   x_dot - state derivative
%   info  - (optional) struct with commanded/actual motor forces, Fc, Gc, refs

x12 = x(1:12);
f_act = x(24:27);

% --- Measured state for the controller ---
xm = x(1:23);
xm(1:12) = x12 + meas_noise(:);

% --- Mission tracking -> velocity commands ---
% Progress-based reference (ref0.progress = true): the reference point is read at
% mission time tau = x(13), not at t, and tau advances at rate s in [0, 1]. When the
% vehicle falls behind the reference point by lag L along the path, s = 1 - k*L/V,
% so the along-path command s*V + k*L stays at the planned speed V: the reference
% waits for the vehicle instead of the vehicle speeding up to catch the reference.
% Cross-track and vertical errors are still corrected at the full gain. The cost
% is schedule slip (t - tau), not position error.
progress = isfield(ref0, 'progress') && ref0.progress;
tau = t;
if progress
    tau = x(13);
end
[p_ref, v_ref, a_ref] = MissionReference(M, tau);
kpos = [ref0.kpx_pos; ref0.kpy_pos; ref0.kpz_pos];
s = 1;
V = norm(v_ref);
if progress && V > 0.05
    e_dir = v_ref/V;
    lag = (p_ref - xm(1:3)).'*e_dir;                % m, + = vehicle behind the reference point
    k_al = kpos.'*e_dir.^2;                         % position gain along the path direction
    s = min(max(1 - k_al*max(lag, 0)/V, 0), 1);
end
v_cmd = s*v_ref + kpos.*(p_ref - xm(1:3));
% Speed limit on the whole velocity vector (ref0.speed_cap), not per axis
if isfield(ref0, 'speed_cap') && norm(v_cmd) > ref0.speed_cap
    v_cmd = v_cmd*(ref0.speed_cap/norm(v_cmd));
end
ref = ref0;
ref.vx = v_cmd(1);  ref.vy = v_cmd(2);  ref.vz = v_cmd(3);
% Acceleration feedforward: the mission's own acceleration goes straight
% into the tilt/thrust commands (r_ddot_des = a_ref + PI feedback), so the
% vehicle doesn't have to fall behind before it starts to accelerate.
% (Time-scaled by s^2 when the reference runs slow.)
if isfield(ref0, 'acc_ff') && ref0.acc_ff
    ref.ax_ff = s^2*a_ref(1);  ref.ay_ff = s^2*a_ref(2);  ref.az_ff = s^2*a_ref(3);
end

% --- Your controller and mixer (unchanged, from quadrotor_gnc 2) ---
[Fc, Gc, int_dot, dbg] = ClosedLoopController(xm, P, ref);
f_cmd = ComputeMotorForces(Fc, Gc, P.d, P.km);

% --- Motor saturation + first-order lag:  tau_m*f_dot + f = sat(f_cmd) ---
f_sat = min(max(f_cmd, P.f_min), P.f_max);
f_dot = (f_sat - f_act)/P.tau_m;

% --- Plant ---
x12_dot = RobustQuadrotorEOM(x12, P, f_act, wind_NED);

x_dot = [x12_dot; progress*s; zeros(5,1); int_dot(:); f_dot];   % x(13) = tau (progress mode)

if nargout > 1
    info = struct('f_cmd', f_cmd, 'f_act', f_act, 'Fc', Fc, 'Gc', Gc, ...
                  'p_ref', p_ref, 'v_ref', v_ref, 'tau', tau, 's', s, 'v_cmd', v_cmd, ...
                  'phi_ref', dbg.phi_ref, 'theta_ref', dbg.theta_ref);
end
end
