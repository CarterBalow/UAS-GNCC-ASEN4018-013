function [J, g, L] = DesignScore(z, wn, b, Ng, Dg, band, rise_band, os_lim, gb)
% DesignScore - cost of one (zeta, wn, beta) point for design_gains.m:
% linear 5% settling time + big penalty for overshoot above os_lim.
kp = 2*z*wn;  kpos = wn/(2*z);  ki = kp*wn/b;
g = min(max([kpos kp ki], gb(1)), gb(2));
L = CascadeLinearMetrics(g(1), g(2), g(3), Ng, Dg, band, rise_band);
if ~L.stable || ~L.pos.settled, J = 1e6; return; end
J = L.pos.t_s + 1e3*max(0, L.pos.Mp - os_lim) + 1e3*max(0, L.vel.Mp - os_lim);
end

