function [r, c] = RotorGeometry(d)
% RotorGeometry - Rotor positions and spin directions, X configuration.
% Matches the existing mixing in ComputeMotorForces.m / QuadrotorEOM.m:
%   Lc = (d/sqrt2)(-f1 - f2 + f3 + f4)  ->  r_y = (+, +, -, -)*d/sqrt2
%   Mc = (d/sqrt2)( f1 - f2 - f3 + f4)  ->  r_x = (+, -, -, +)*d/sqrt2
%   Nc = km( f1 - f2 + f3 - f4)         ->  c   = (+, -, +, -)
%
% Outputs:
%   r - 3x4, column i = position of rotor i from the CG, body frame (m)
%   c - 1x4, spin-direction sign of rotor i (drag-torque sign)

s = d/sqrt(2);
r = [ s, -s, -s,  s;     % r_x
      s,  s, -s, -s;     % r_y
      0,  0,  0,  0];    % r_z (rotors in the CG plane)
c = [1, -1, 1, -1];
end
