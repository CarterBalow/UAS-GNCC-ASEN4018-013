function a = CascadeAnalyticPoles(k_pos, kp_v, ki_v)
% CascadeAnalyticPoles - Linear (unsaturated) closed-loop poles of the
% outer-loop cascade, computed from the CURRENT gains, assuming the inner
% attitude / tilt loop is fast enough that r_ddot = r_ddot_des.
%
% Velocity loop alone (PI on a 1/s plant), V/V_cmd:
%     (kp_v s + ki_v) / (s^2 + kp_v s + ki_v)
% Full position cascade, R/R_ref:
%     k_pos (kp_v s + ki_v) / (s^3 + kp_v s^2 + (kp_v k_pos + ki_v) s + k_pos ki_v)
%
% Both have the PI zero at s = -ki_v/kp_v, which can nearly cancel a slow
% pole, so "slowest pole" is a misleading time constant. Instead each
% pole is weighted by how much it shows up in the step response,
% |r_i/p_i| (r_i = residue of the transfer function), and
%     p_dom    = pole with the LARGEST weight (sets the bulk of the response)
%     tau      = 1/|Re(p_dom)|
%     zeta     = -Re(p_dom)/|p_dom|    (= 1 for a real pole)
%     zeta_min = lowest damping over poles with >= 5% of the max weight
%     tau_slow = 1/|Re| of the slowest such pole (sets the settling tail)
%
% Outputs (struct a):
%   a.pos / a.vel with fields: poles, weights, zeta, tau, wn, zeta_min, tau_slow

a.pos = Summarize(k_pos*[kp_v, ki_v], [1, kp_v, kp_v*k_pos + ki_v, k_pos*ki_v]);
a.vel = Summarize([kp_v, ki_v], [1, kp_v, ki_v]);
end

function out = Summarize(num, den)
out = struct('poles', [], 'weights', [], 'zeta', NaN, 'tau', NaN, 'wn', NaN, 'zeta_min', NaN, 'tau_slow', NaN);
if all(num == 0), return; end
[r, p] = residue(num, den);
keep = abs(p) > 1e-12;            % drop exact zeros (e.g. ki = 0 integrator)
r = r(keep); p = p(keep);
if isempty(p), return; end
w = abs(r ./ p);
out.poles = p;
out.weights = w / max(w);
sig = out.weights >= 0.05;
[~, i] = max(out.weights);
pd = p(i);
out.tau  = 1/abs(real(pd));
out.wn   = abs(pd);
out.zeta = -real(pd)/abs(pd);
out.zeta_min = min(-real(p(sig))./abs(p(sig)));
out.tau_slow = 1/min(abs(real(p(sig))));
end
