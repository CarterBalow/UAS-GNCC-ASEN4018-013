function R = SimMissionFast(P, ref0, M, t, wind, noise)
% SimMissionFast - One closed-loop mission run, no estimator, no plots:
% the same fixed-step RK4 loop as main_motorf_robust.m (truth + AR(1)
% measurement noise cases), returning the tracking / actuator metrics
% tune_gains_robust.m scores.
%   wind  - Nt x 3 wind (mean + gust, NED);  noise - Nt x 12 measurement noise
% R.ok = false if the run diverged.
Nt = numel(t);  h = t(2) - t(1);
x = zeros(27, 1);
x(1:3)   = M.pos(1,:).';
x(24:27) = P.m*P.g/4;
X = zeros(Nt, 12);  Fa = zeros(Nt, 4);  Fcmd = zeros(Nt, 4);  Pref = zeros(Nt, 3);
R.ok = true;
for k = 1:Nt
    wk = wind(k,:).';  nk = noise(k,:).';
    [k1, info] = RobustClosedLoopEOM(t(k), x, P, ref0, M, wk, nk);
    X(k,:) = x(1:12).';  Fa(k,:) = info.f_act.';  Fcmd(k,:) = info.f_cmd.';  Pref(k,:) = info.p_ref.';
    if k == Nt, break; end
    k2 = RobustClosedLoopEOM(t(k) + h/2, x + h/2*k1, P, ref0, M, wk, nk);
    k3 = RobustClosedLoopEOM(t(k) + h/2, x + h/2*k2, P, ref0, M, wk, nk);
    k4 = RobustClosedLoopEOM(t(k) + h,   x + h*k3,   P, ref0, M, wk, nk);
    x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    if any(~isfinite(x)) || any(abs(x(4:5)) > deg2rad(80))
        R.ok = false;  R.t_fail = t(k);  return
    end
end
e  = X(:,1:3) - Pref;
eh = sqrt(sum(e(:,1:2).^2, 2));
R.h_rms = sqrt(mean(eh.^2));      R.h_max = max(eh);
R.z_rms = sqrt(mean(e(:,3).^2));  R.z_max = max(abs(e(:,3)));
% Actuator activity: high-frequency part (above ~2 Hz) of the collective
% thrust and of the motor-to-motor differences (what noise turns into)
nw  = max(1, round(0.5/h));                          % 0.5 s moving mean
Ft  = sum(Fa, 2);
dF  = Fa - mean(Fa, 2);
R.thr_hf = sqrt(mean((Ft - movmean(Ft, nw)).^2));    % N
R.dif_hf = sqrt(mean(mean((dF - movmean(dF, nw)).^2, 2)));   % N
R.sat_pct  = 100*mean(any(Fcmd > P.f_max | Fcmd < P.f_min, 2));
R.tilt_max = rad2deg(max(acos(cos(X(:,4)).*cos(X(:,5)))));
R.f_peak = max(Fa(:));  R.f_min = min(Fa(:));
end
