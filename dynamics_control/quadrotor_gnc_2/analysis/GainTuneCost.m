function [J, M, info] = GainTuneCost(g, design, P, cases, G0, tspan, max_os)
% GainTuneCost - Cost of one gain set for tune_gains.m, averaged over
% several test cases so the gains don't overfit one move.
%   g     = [kpos_h kp_h ki_h kpos_z kp_z ki_z] (horizontal -> x AND y)
%   cases = struct array with fields R (targets/settings) and x0 (start)
% Per case:
%   sum of 5% position settling times over the axes that step
%   + 200 * (overshoot above max_os), position AND velocity, every axis
%   + tspan_end + 100 + 10*|final error| for an axis that never settles
% J = mean over cases.  M, info returned for the LAST case.
G = G0;
G.kpx_pos = g(1); G.kpu = g(2); G.kiu = g(3);
G.kpy_pos = g(1); G.kpv = g(2); G.kiv = g(3);
G.kpz_pos = g(4); G.kpw = g(5); G.kiw = g(6);

J = 0;
for c = 1:numel(cases)
    ref = MergeFields(cases(c).R, G);
    [t, rE, VE, vcmd, info] = SimulateDesign(design, P, ref, tspan, cases(c).x0);
    M = TransientMetrics(t, rE, VE, vcmd, ref, design);
    Jc = 0;
    for k = 1:3
        A = M.axis(k);
        sigs = {A.pos, A.vel};
        for j = 1:2
            s = sigs{j};
            if ~s.valid, continue; end
            Jc = Jc + 200*max(0, s.Mp - max_os);
            if j == 1
                if s.settled
                    Jc = Jc + s.t_s;
                else
                    Jc = Jc + tspan(end) + 100 + 10*abs(rE(end,k) - s.y_final);
                end
            end
        end
    end
    J = J + Jc/numel(cases);
end
end
