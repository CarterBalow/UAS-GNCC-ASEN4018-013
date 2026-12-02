function var_dot = quadrotor_thrustvec(t, var, g, m, I, d, km, nu, mu, motor_forces, gam, eta, wind_NED, r_cp)
% quadrotor_thrustvec - Nonlinear EOM for BOTH thrust-vectoring designs
% (THRUST VEC COMMON and THRUST VEC SEPARATE).
% Every rotor can tilt on two body axes: gam_i about body-y (thrust toward
% +x_B) and eta_i about body-x (thrust toward +y_B), each limited to
% +/-30 deg by the controller. The airframe itself is held level by the
% inner loop; the propellers redirect thrust.
%
% Written PER ROTOR so it supports independent tilt: the
% common-tilt wrapper passes the same angle to all four rotors; the
% separate-tilt wrapper passes each rotor its own.
%
% Per rotor i (body frame):
%   n_i = [sin(gam_i)cos(eta_i); sin(eta_i); -cos(gam_i)cos(eta_i)]
%   F_i = f_i * n_i
%   G_i = r_i x F_i  -  c_i*km*f_i*n_i      (lever arm + drag torque about
%                                            the TILTED spin axis)
% Totals: Fc = sum F_i,  Gc = sum G_i.
% With gam_i = eta_i = 0 this reduces exactly to QuadrotorEOM.m.
%
% Not modeled: gyroscopic/reaction torques from the servos slewing the
% spinning props (small for this prop size at these tilt rates).
%
% Inputs:
%   var          - 12 real states [xE yE zE phi theta psi uB vB wB p q r]
%   motor_forces - 4x1 rotor thrusts f_i (N)
%   gam, eta     - 4x1 (or scalar, applied to all) rotor tilt angles (rad)
% Output:
%   var_dot      - [12 state derivatives; Fc (3); Gc (3)] (same 18-element
%                  logging convention as QuadrotorEOM.m)

%   wind_NED     - (optional) 3x1 wind W^E, NED (m/s); drag acts on the
%                  air-relative velocity V^B - Q_{B/E} W^E. Default zeros.
%   r_cp         - (optional) 3x1 center of pressure rel. to CG, body (m);
%                  adds r_cp x F_aero. Default zeros.

if nargin < 13 || isempty(wind_NED), wind_NED = zeros(3,1); end
if nargin < 14 || isempty(r_cp),     r_cp     = zeros(3,1); end
if isscalar(gam), gam = gam*ones(4,1); end
if isscalar(eta), eta = eta*ones(4,1); end

phi   = var(4);  theta = var(5);  psi = var(6);
uB    = var(7);  vB    = var(8);  wB  = var(9);
p     = var(10); q     = var(11); r   = var(12);

Ix = I(1,1); Iy = I(2,2); Iz = I(3,3);

% --- Per-rotor forces and moments, summed ---
[rpos, c] = RotorGeometry(d);
Fc = zeros(3,1);
Gc = zeros(3,1);
for i = 1:4
    n_i = ThrustDirection(gam(i), eta(i));
    F_i = motor_forces(i) * n_i;
    Fc  = Fc + F_i;
    Gc  = Gc + cross(rpos(:,i), F_i) - c(i)*km*motor_forces(i)*n_i;
end

% --- Aerodynamic drag forces and moments (air-relative velocity) ---
cph_ = cos(phi); sph_ = sin(phi); cth_ = cos(theta); sth_ = sin(theta);
cps_ = cos(psi); sps_ = sin(psi);
Q_EB = [cth_*cps_, sph_*sth_*cps_ - cph_*sps_, cph_*sth_*cps_ + sph_*sps_;
        cth_*sps_, sph_*sth_*sps_ + cph_*cps_, cph_*sth_*sps_ - sph_*cps_;
        -sth_,     sph_*cth_,                  cph_*cth_];
V_rel  = [uB; vB; wB] - Q_EB.'*wind_NED(:);
F_aero = -nu * V_rel .* abs(V_rel);
Xaero = F_aero(1);
Yaero = F_aero(2);
Zaero = F_aero(3);
G_cp  = cross(r_cp(:), F_aero);
Laero = -mu * p * abs(p) + G_cp(1);
Maero = -mu * q * abs(q) + G_cp(2);
Naero = -mu * r * abs(r) + G_cp(3);

% --- Total forces and moments in body frame ---
X = Fc(1) + Xaero;
Y = Fc(2) + Yaero;
Z = Fc(3) + Zaero;
L = Gc(1) + Laero;
M = Gc(2) + Maero;
N = Gc(3) + Naero;

% --- Trig shorthands ---
cphi   = cos(phi);   sphi   = sin(phi);
ctheta = cos(theta); stheta = sin(theta);
cpsi   = cos(psi);   spsi   = sin(psi);
ttheta = tan(theta); stheta_sec = 1/ctheta;

% --- Position kinematics (inertial frame) ---
xE_dot = (ctheta*cpsi)*uB + (sphi*stheta*cpsi - cphi*spsi)*vB + (cphi*stheta*cpsi + sphi*spsi)*wB;
yE_dot = (ctheta*spsi)*uB + (sphi*stheta*spsi + cphi*cpsi)*vB + (cphi*stheta*spsi - sphi*cpsi)*wB;
zE_dot = (-stheta)*uB    + (sphi*ctheta)*vB                   + (cphi*ctheta)*wB;

% --- Euler angle kinematics ---
phi_dot   = p + sphi*ttheta*q   + cphi*ttheta*r;
theta_dot =     cphi*q          - sphi*r;
psi_dot   =     sphi*stheta_sec*q + cphi*stheta_sec*r;

% --- Translational dynamics (body frame) ---
uB_dot = r*vB - q*wB + g*(-stheta)        + (1/m)*X;
vB_dot = p*wB - r*uB + g*(ctheta*sphi)    + (1/m)*Y;
wB_dot = q*uB - p*vB + g*(ctheta*cphi)    + (1/m)*Z;

% --- Rotational dynamics (Euler's equations, Ixz = 0) ---
p_dot = (1/Ix)*(L + (Iy - Iz)*q*r);
q_dot = (1/Iy)*(M + (Iz - Ix)*p*r);
r_dot = (1/Iz)*(N + (Ix - Iy)*p*q);

var_dot = [xE_dot; yE_dot; zE_dot; ...
           phi_dot; theta_dot; psi_dot; ...
           uB_dot; vB_dot; wB_dot; ...
           p_dot; q_dot; r_dot; Fc; Gc];
end
