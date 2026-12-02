function n = ThrustDirection(gam, eta)
% ThrustDirection - Unit thrust direction of one tilted rotor, body frame.
% Rotor tilts by gam about body-y, then eta about body-x:
%   n = [ sin(gam)*cos(eta);  sin(eta);  -cos(gam)*cos(eta) ]
% gam > 0 tips thrust toward +x_B, eta > 0 toward +y_B.
% gam = eta = 0 gives n = [0; 0; -1] (straight up, NED body frame).
n = [ sin(gam)*cos(eta);
      sin(eta);
     -cos(gam)*cos(eta)];
end
