function [t, rE, VE, vcmd, extra] = SimulateDesign(design, P, ref, tspan, x0)
% SimulateDesign - Run one closed-loop design with no plots, return what
% the transient metrics need. Used by tune_gains.m.
%   design: 'bodytilt' | 'thrustvec'   ('thrustvec' runs the COMMON-tilt
%           model; common and separate give the same translational
%           response whenever only a force is requested)
% Outputs: t (Nx1), rE (Nx3 position), VE (Nx3 inertial velocity),
%          vcmd (Nx3 velocity commands), extra.tilt_max_deg (max body or
%          prop tilt reached, deg)
switch design
    case 'bodytilt'
        var0 = zeros(23,1);  var0(1:12) = x0(:);
        [t, s] = ode45(@(t, v) ClosedLoopQuadrotorEOM(t, v, P, ref), tspan, var0);
        N = numel(t);  VE = zeros(N,3);  vcmd = zeros(N,3);
        for i = 1:N
            [~, ~, ~, d] = ClosedLoopController(s(i,:), P, ref);
            VE(i,:) = [d.xE_dot d.yE_dot d.zE_dot];
            vcmd(i,:) = [d.vx_cmd d.vy_cmd d.vz_cmd];
        end
        extra.tilt_max_deg = max(max(abs(rad2deg(s(:,4:5)))));
    case 'thrustvec'
        var0 = zeros(29,1);  var0(1:12) = x0(:);
        [t, s] = ode45(@(t, v) closedloopEOMthrustvec_common(t, v, P, ref), tspan, var0);
        N = numel(t);  VE = zeros(N,3);  vcmd = zeros(N,3);
        for i = 1:N
            [~, ~, ~, ~, d] = closedloopthrustvec_common(s(i,:), P, ref);
            VE(i,:) = [d.xE_dot d.yE_dot d.zE_dot];
            vcmd(i,:) = [d.vx_cmd d.vy_cmd d.vz_cmd];
        end
        extra.tilt_max_deg = max(max(abs(rad2deg(s(:,[24 27])))));
    otherwise
        error('SimulateDesign: unknown design ''%s''', design);
end
rE = s(:,1:3);
end
