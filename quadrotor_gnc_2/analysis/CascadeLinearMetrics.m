function L = CascadeLinearMetrics(kpos, kp, ki, Ng, Dg, band, rise_band)
% CascadeLinearMetrics - Linear step metrics of the outer-loop cascade
% INCLUDING the inner-loop model G = Ng/Dg (a = G a_des):
%   velocity loop  V/V_cmd = Ng(kp s+ki) / (s^2 Dg + Ng(kp s+ki))
%   position loop  R/R_ref = kpos Ng(kp s+ki) /
%                            (s^3 Dg + s Ng(kp s+ki) + kpos Ng(kp s+ki))
% Output L.pos / L.vel (StepMetrics structs), L.poles_pos, L.stable,
%        L.zeta_min (lowest damping of the position-loop poles)
NC   = conv(Ng, [kp ki]);
dpos = PolyAdd(PolyAdd(conv([1 0 0 0], Dg), conv([1 0], NC)), kpos*NC);
dvel = PolyAdd(conv([1 0 0], Dg), NC);
L.poles_pos = roots(dpos);
L.stable = all(real(L.poles_pos) < 0) && all(real(roots(dvel)) < 0);
p = L.poles_pos;  p = p(abs(p) > 1e-9);
L.zeta_min = min(-real(p) ./ abs(p));
if ~L.stable
    L.pos = StepMetrics(0, 0, 0, 0);  L.vel = L.pos;  return;
end
slow = min(abs(real(p)));
t = linspace(0, 12/slow, 1500)';
L.pos = StepMetrics(t, LinearStep(kpos*NC, dpos, t), 0, 1, 1, band, rise_band);
L.vel = StepMetrics(t, LinearStep(NC, dvel, t), 0, 1, 1, band, rise_band);
end

function c = PolyAdd(a, b)
n = max(numel(a), numel(b));
c = [zeros(1, n-numel(a)) a] + [zeros(1, n-numel(b)) b];
end
