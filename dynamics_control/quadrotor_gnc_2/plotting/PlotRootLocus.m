function PlotRootLocus(params, ref, tau_m, case_title)
% PlotRootLocus - Root loci of the body-tilt loops, linearized about hover
% (no Control System Toolbox needed: the closed-loop polynomial is linear
% in the swept gain, a(s) + K b(s) = 0, and is solved over a sweep of K).
%
%   1) Attitude (roll/pitch):  sweep K scaling the whole PID [kp kd ki]
%        I s^3 (tau s + 1) + K (kd s^2 + kp s + ki) = 0
%   2) x / y cascade:  sweep kpx_pos (velocity PI + attitude PID closed)
%        D(s) s^3 + Np(s)(kpu s + kiu) s + kpx_pos * Np(s)(kpu s + kiu) = 0
%        D = I s^3 (tau s+1) + kd s^2 + kp s + ki,  Np = kp s + ki
%        (the D term acts on the measured rate, so the tilt command only
%         enters the attitude loop through kp and ki)
%   3) z:  sweep kpz_pos (velocity PI closed)
%        tau s^4 + s^3 + kpw s^2 + kiw s + kpz_pos (kpw s + kiw) = 0
%
% Grey = no motor lag (the model the run_all sims use); blue = with the
% first-order motor lag tau_m. x = open-loop poles (K = 0), o = zeros,
% red square = poles at the CURRENT gain; dotted rays = zeta 0.3 / 0.7.
%
% Inputs:
%   params     - vehicle params (Ix, Iy)
%   ref        - gains (kpx_pos, kpu, kiu, kpz_pos, kpw, kiw, kp_att,
%                kd_att, ki_att -- the tuned GB.* set)
%   tau_m      - motor time constant (s) for the blue loci (0 = skip)
%   case_title - figure title (optional)

if nargin < 3 || isempty(tau_m), tau_m = 0; end
if nargin < 4, case_title = 'Root Locus - Body Tilt'; end
kp = ref.kp_att;   % tuned GB.* gains from run_all_designs.m (no fallback)
kd = ref.kd_att;
ki = ref.ki_att;
I  = max(params.Ix, params.Iy);
N  = [kd kp ki];
taus = 0;  if tau_m > 0, taus = [0 tau_m]; end

figure('Name', case_title, 'NumberTitle', 'off', 'Position', [60 80 1500 520]);
for pnl = 1:3
    subplot(1, 3, pnl); hold on; grid on;
    hs = gobjects(0);  lab = {};
    for it = 1:numel(taus)
        tau = taus(it);
        switch pnl
            case 1   % attitude, sweep PID scale K (current K = 1)
                a = conv([I 0 0 0], [tau 1]);  b = N;  K0 = 1;
                ttl = 'Attitude (roll/pitch): PID gain scale K';
            case 2   % x/y, sweep kpx_pos
                D = conv([I 0 0 0], [tau 1]);  D = Add(D, N);
                NP = conv([kp ki], [ref.kpu ref.kiu]);
                a = Add(conv(D, [1 0 0 0]), conv(NP, [1 0]));  b = NP;  K0 = ref.kpx_pos;
                ttl = sprintf('x / y: sweep k_{px,pos} (now %.3g)', K0);
            case 3   % z, sweep kpz_pos
                a = [tau 1 ref.kpw ref.kiw 0];  b = [ref.kpw ref.kiw];  K0 = ref.kpz_pos;
                ttl = sprintf('z: sweep k_{pz,pos} (now %.3g)', K0);
        end
        a = Trim(a);
        K = K0 * logspace(-3, 2, 1500);
        P = zeros(numel(a) - 1, numel(K));
        for k = 1:numel(K)
            P(:,k) = roots(Add(a, K(k)*b));
        end
        if tau == 0, col = [0.6 0.6 0.6]; else, col = [0 0.447 0.741]; end
        h = plot(real(P(:)), imag(P(:)), '.', 'Color', col, 'MarkerSize', 3);
        hs(end+1) = h;  %#ok<AGROW>
        if tau == 0, lab{end+1} = 'no motor lag'; else, lab{end+1} = sprintf('\\tau_m = %.0f ms', 1e3*tau); end %#ok<AGROW>
        p_ol = roots(a);  z = roots(Trim(b));  p0 = roots(Add(a, K0*b));
        plot(real(p_ol), imag(p_ol), 'kx', 'MarkerSize', 9, 'LineWidth', 1.5);
        if ~isempty(z), plot(real(z), imag(z), 'ko', 'MarkerSize', 8, 'LineWidth', 1.2); end
        hp = plot(real(p0), imag(p0), 's', 'Color', [0.85 0.1 0.1], 'MarkerFaceColor', ...
                  [0.85 0.1 0.1]*(tau > 0) + [1 1 1]*(tau == 0), 'MarkerSize', 7, 'LineWidth', 1.2);
        if it == numel(taus)
            hs(end+1) = hp;  lab{end+1} = 'current gain'; %#ok<AGROW>
            zmin = min(-real(p0)./abs(p0));
            ttl = {ttl, sprintf('min \\zeta at current gain = %.2f', zmin)};
            box_r = 1.6*max(abs(p0(abs(p0) < 0.7/max(tau, 1e-3) | tau == 0)));
            if isempty(box_r) || box_r == 0, box_r = 10; end
        end
    end
    % axes: frame the slow/closed-loop poles, keep the RHP visible
    xlim([-box_r, 0.35*box_r]);  ylim([-box_r, box_r]);
    plot([0 0], ylim, 'k-', 'LineWidth', 0.8);
    for zt = [0.3 0.7]   % constant-damping rays
        th = acos(zt);  r = 2*box_r;
        plot([0 -r*cos(th)], [0  r*sin(th)], 'k:', 'LineWidth', 0.8);
        plot([0 -r*cos(th)], [0 -r*sin(th)], 'k:', 'LineWidth', 0.8);
        text(-0.95*box_r*cos(th), 0.95*box_r*sin(th), sprintf('\\zeta=%.1f', zt), 'FontSize', 7);
    end
    xlabel('Re(s)  (1/s)');  ylabel('Im(s)  (rad/s)');
    title(ttl, 'FontSize', 9);
    if pnl == 1, legend(hs, lab, 'Location', 'southwest', 'FontSize', 7); end
end
if exist('sgtitle', 'file'), sgtitle(case_title); end
end

function v = Get(s, f, d)
if isfield(s, f), v = s.(f); else, v = d; end
end

function c = Add(a, b)
n = max(numel(a), numel(b));
c = [zeros(1, n - numel(a)) a] + [zeros(1, n - numel(b)) b];
end

function a = Trim(a)
i = find(a ~= 0, 1);
if isempty(i), a = 0; else, a = a(i:end); end
end
