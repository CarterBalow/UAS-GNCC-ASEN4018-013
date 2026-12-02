function [gust_ned_mps, info] = dryden_gusts(t_s, W)
%DRYDEN_GUSTS  Dryden turbulence (MIL-F-8785C, low altitude) in NED; gust only, no mean wind.
%   t_s uniformly spaced time vector | W.W20 wind at 20 ft m/s (sets intensity),
%   W.h altitude AGL m, W.V airspeed through the gusts m/s, W.to_deg heading the mean
%   wind blows toward, W.seed | gust_ned_mps Nx3 | info sigma_u/v/w m/s, L_u/v/w m
%   Shaping filters H_u = sig_u sqrt(2L_u/(pi V))/(1 + T_u s),
%   H_v,w = sig sqrt(L/(pi V))(1 + sqrt(3) T s)/(1 + T s)^2, T = L/V, driven by white
%   noise of PSD pi and discretized exactly (ZOH). Axes: u along the wind, v right, w down.

    ft_m = 0.3048;
    h_ft = max(W.h, 0.5)/ft_m;
    den = 0.177 + 0.000823*h_ft;
    L_w_m = h_ft*ft_m;
    L_u_m = h_ft/den^1.2*ft_m;
    L_v_m = L_u_m;
    sig_w_mps = 0.1*W.W20;
    sig_u_mps = sig_w_mps/den^0.4;
    sig_v_mps = sig_u_mps;
    V_mps = max(W.V, 0.5);
    dt_s = t_s(2) - t_s(1);
    N = numel(t_s);

    rng(W.seed, 'v4');                                     % generator behind the reported results
    n =sqrt(pi/dt_s)*randn(N, 3);

    uvw = zeros(N, 3);
    uvw(:, 1) = filter_axis(first_order_ss(sig_u_mps, L_u_m, V_mps), n(:, 1), dt_s);
    uvw(:, 2) = filter_axis(second_order_ss(sig_v_mps, L_v_m, V_mps), n(:, 2), dt_s);
    uvw(:, 3) = filter_axis(second_order_ss(sig_w_mps, L_w_m, V_mps), n(:, 3), dt_s);

    chi_rad = deg2rad(W.to_deg);
    R = [cos(chi_rad), -sin(chi_rad), 0;
         sin(chi_rad),  cos(chi_rad), 0;
         0,             0,            1];
    gust_ned_mps = (R*uvw.').';

    info = struct('sigma_u', sig_u_mps, 'sigma_v', sig_v_mps, 'sigma_w', sig_w_mps, ...
                  'L_u', L_u_m, 'L_v', L_v_m, 'L_w', L_w_m);
end

function sys = first_order_ss(sig, L, V)
    T = L/V;
    K = sig*sqrt(2*L/(pi*V));
    sys.A = -1/T;
    sys.B = K/T;
    sys.C = 1;
end

function sys = second_order_ss(sig, L, V)
    T = L/V;
    K = sig*sqrt(L/(pi*V));
    sys.A = [0, 1; -1/T^2, -2/T];
    sys.B = [0; 1];
    sys.C = (K/T^2)*[1, sqrt(3)*T];
end

% Exact ZOH discretization (augmented matrix exponential), then simulate.
function y = filter_axis(sys, u, dt_s)
    n = size(sys.A, 1);
    E = expm([sys.A, sys.B; zeros(1, n + 1)]*dt_s);
    Ad = E(1:n, 1:n);
    Bd = E(1:n, n+1);
    x = zeros(n, 1);
    y = zeros(numel(u), 1);

    for k = 1:numel(u)
        y(k) = sys.C*x;
        x = Ad*x + Bd*u(k);
    end
end
