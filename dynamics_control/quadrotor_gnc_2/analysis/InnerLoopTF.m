function [Ng, Dg] = InnerLoopTF(design, axis_group, T, tau_z)
% InnerLoopTF - Linear model of how the commanded acceleration becomes
% actual acceleration (a = G(s) a_des), G = Ng/Dg, for the outer-loop design.
%
% Horizontal:
%   bodytilt  - accel follows pitch/roll, which follows the PID loop
%               (P and I on the angle error, D on the rate):
%                 G = (kp s + ki)/(s^3 + kd s^2 + kp s + ki)   (per unit I)
%               with poles at -1/T1, -1/T2, -1/T3
%   thrustvec - accel follows the prop tilt servo (I-PD, no zeros):
%                 G = ki/(s^3 + kd s^2 + kp s + ki), poles at -1/Tg
% Vertical (both): thrust acts directly, so the sim has no lag; a first-
%   order motor lag 1/(tau_z s + 1) is used to keep the design realistic.
l = -1 ./ T(:)';
den = real(poly(l));                  % s^3 + kd s^2 + kp s + ki
if strcmp(axis_group, 'vertical')
    Ng = 1;  Dg = [tau_z 1];
elseif strcmp(design, 'bodytilt')
    Ng = den(3:4);  Dg = den;         % (kp s + ki)/den
else
    Ng = den(4);    Dg = den;         % ki/den
end
end
