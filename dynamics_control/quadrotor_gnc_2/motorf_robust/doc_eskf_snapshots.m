function doc_eskf_snapshots(eskf_mode, use_baro, out_file)
% doc_eskf_snapshots - Same closed-loop ESKF case as main_motorf_robust.m
% (same settings, seeds and call order), but it also records the full
% filter matrices at chosen mission times for the documentation:
%   F, Phi, Qd, P- (predict) and H, nu, S, K, P+ (GPS pos, GPS vel, baro).
%   eskf_mode : 'pvt' | 'rtk'
%   use_baro  : true = 16-state (IMU+GPS+baro), false = 15-state behaviour
this_dir = fileparts(mfilename('fullpath'));
root_dir = fileparts(this_dir);
addpath(this_dir, fullfile(root_dir, 'control'), fullfile(root_dir, 'mixing'), ...
        fullfile(root_dir, 'analysis'), fullfile(fileparts(fileparts(root_dir)), 'common', 'eskf16'));   % shared ESKF (repo common/)

%% ---- SETTINGS: copied from main_motorf_robust.m ----
S0 = LoadRunAllSettings(root_dir);  P = S0.P;  GB = S0.GB;
P.f_max = 22.4;  P.f_min = 0;  P.kT = 3.27e-6;  P.tau_m = 0.04;
AERO.rho = 1.03;  AERO.Cd = 1.0;  AERO.area = 0.04;
P.r_cp = [0; 0; -0.02];
P.nu = 0.5*AERO.rho*AERO.Cd*AERO.area;
W.speed = 3;  W.to_deg = 90;  W.W20 = 5;  W.h = 1;  W.seed = 1;
EK.board = 'pixhawk6c';  EK.t_prearm = 2.0;  EK.gps_dt = 0.2;  EK.baro_dt = 0.02;
EK.use_baro = use_baro;  EK.gyro_lpf_hz = 30;  EK.yaw0_err = deg2rad(5);
EK.bg0 = deg2rad([0.15; -0.10; 0.20]);  EK.ba0 = [0.05; -0.03; 0.08];  EK.seed = 3;
SIM.dt = 0.004;  SIM.v_cap = .5;  SIM.acc_ff = true;

%% ---- Mission (identical to main_motorf_robust.m, 'acc_att') ----
mis_file = fullfile(root_dir, 'state estimation', 'mission_acceleration_attitude.csv');
D_ = dlmread(mis_file, ',', 1, 0);
M.t = D_(:,1);  A_ = D_(:,2:4);  n_ = numel(M.t);  dtm = M.t(2) - M.t(1);
V_ = zeros(n_,3);  P_ = zeros(n_,3);  airborne = false;  landed = false;  M.t_touch = NaN;
for k = 1:n_-1
    if landed, A_(k,:) = 0; end
    V_(k+1,:) = V_(k,:) + A_(k,:)*dtm;
    P_(k+1,:) = P_(k,:) + V_(k,:)*dtm + 0.5*A_(k,:)*dtm^2;
    if P_(k+1,3) < -0.05, airborne = true; end
    if airborne && ~landed && P_(k+1,3) >= 0
        A_(k,:) = -V_(k,:)/dtm;  V_(k+1,:) = 0;
        P_(k+1,:) = P_(k,:) + 0.5*V_(k,:)*dtm;  landed = true;  M.t_touch = M.t(k+1);
    end
end
if landed, A_(end,:) = 0; end
M.vel = V_;  M.acc = A_;  M.pos = P_;  M.stage = zeros(n_,1);
t_end = M.t_touch + 2;
t = (0:SIM.dt:t_end).';  Nt = numel(t);

ref0 = GB;
ref0.x_mode = 'velocity';  ref0.y_mode = 'velocity';  ref0.z_mode = 'velocity';
ref0.vx = 0; ref0.vy = 0; ref0.vz = 0; ref0.x = 0; ref0.y = 0; ref0.z = 0; ref0.psi = 0;
ref0.u_max = SIM.v_cap;  ref0.v_max = SIM.v_cap;  ref0.w_max = SIM.v_cap;  ref0.acc_ff = SIM.acc_ff;

W.V = W.speed;
gust = DrydenGusts(t, W);
chi = deg2rad(W.to_deg);
wind = W.speed*[cos(chi), sin(chi), 0] + gust;

%% ---- Snapshot times (s): ground/arm, climb, transit, search turn, return, descent, landed ----
snap_t = [0.004, 5.0, 16.0, 0.4*M.t_touch, 0.65*M.t_touch, 0.85*M.t_touch, M.t_touch + 1.0];   % spread over the mission
snap_k = round(snap_t/SIM.dt) + 1;
% move each snapshot onto a GPS step (k-1 multiple of gps_every), except the first
gps_every  = round(EK.gps_dt/SIM.dt);  baro_every = round(EK.baro_dt/SIM.dt);
for i = 2:numel(snap_k)
    snap_k(i) = gps_every*round((snap_k(i)-1)/gps_every) + 1;
end
snap_k(1) = 2;      % first predict after init

%% ---- Sensors (identical to main) ----
hover_f = P.m*P.g/4;
x = zeros(27,1);  x(1:3) = M.pos(1,:).';  x(24:27) = hover_f;
Sx = eskf16_specs(EK.board, eskf_mode);
gN = [0; 0; P.g];
randn('seed', EK.seed);  try, rng(EK.seed); catch, end
sg = Sx.sigma_g/sqrt(SIM.dt);  sa = Sx.sigma_a/sqrt(SIM.dt);
bg_t = cumsum([EK.bg0, Sx.sigma_bg*sqrt(SIM.dt)*randn(3, Nt-1)], 2);
ba_t = cumsum([EK.ba0, Sx.sigma_ba*sqrt(SIM.dt)*randn(3, Nt-1)], 2);
bb_t = cumsum([0,      Sx.sigma_bb*sqrt(SIM.dt)*randn(1, Nt-1)], 2);
n_g  = randn(3, Nt);  n_a = randn(3, Nt);
n_gp = Sx.sigma_gps_p.*randn(3, Nt);  n_gv = Sx.sigma_gps_v.*randn(3, Nt);
n_b  = Sx.sigma_baro*randn(1, Nt);
a_lpf = SIM.dt/(SIM.dt + 1/(2*pi*EK.gyro_lpf_hz));

Ns = round(EK.t_prearm/SIM.dt);
w_st  = EK.bg0 + sg*randn(3, Ns);
a_st  = [0; 0; -gN(3)] + EK.ba0 + sa*randn(3, Ns);
ng    = numel(1:gps_every:Ns);
zp_st = x(1:3) + Sx.sigma_gps_p.*randn(3, ng);
zb_st = -x(3) + Sx.sigma_baro*randn(1, numel(1:baro_every:Ns));
p0 = [mean(zp_st(1:2,:), 2); mean(zp_st(3,:))];
if EK.use_baro, p0(3) = -mean(zb_st); end
xf = eskf16_init(Sx, mean(a_st, 2), mean(w_st, 2), p0, x(6) + EK.yaw0_err, EK.use_baro);
INIT = struct('abar', mean(a_st,2), 'wbar', mean(w_st,2), 'p0', p0, 'x', xf);
w_f = zeros(3,1);

X = zeros(Nt, 12);  Xhat = zeros(Nt, 12);  Eerr = zeros(Nt, 16);  Pd = zeros(Nt, 16);
nees = zeros(Nt,1);  nis_p = nan(Nt,1);  nis_v = nan(Nt,1);  nis_b = nan(Nt,1);
Kb = nan(Nt,16);  Kp = nan(Nt,16);  Pref = zeros(Nt,3);  Fa = zeros(Nt,4);
WM = zeros(Nt,3);  AM = zeros(Nt,3);
SNAP = {};  wm_prev = [];  am_prev = [];

tic;
for k = 1:Nt
    wk = wind(k,:).';
    is_snap = any(k == snap_k);
    if is_snap, s = struct('k', k, 't', t(k), 'P_prev', xf.P, 'x_prev', xf); end
    if k > 1
        if is_snap
            [F, Phi, Qd] = predict_mats(xf, wm_prev, am_prev, SIM.dt, Sx);
            s.F = F;  s.Phi = Phi;  s.Qd = Qd;  s.wm = wm_prev;  s.am = am_prev;
        end
        xf = eskf16_predict(xf, wm_prev, am_prev, SIM.dt, Sx, gN);
        if is_snap, s.P_minus = xf.P;  s.x_minus = xf; end
    end
    Q_NB = eskf16_euler2dcm(x(4:6));  vN = Q_NB*x(7:9);
    if k > 1 && mod(k-1, gps_every) == 0
        zp = x(1:3) + n_gp(:,k);  zv = vN + n_gv(:,k);
        % same as eskf16_update_gps, unrolled so the pieces can be recorded
        Hp = [eye(3), zeros(3,13)];  Rp = diag(Sx.sigma_gps_p.^2);
        [xf, up] = upd(xf, zp - xf.p, Hp, Rp, Sx.gate3);
        Hv = [zeros(3), eye(3), zeros(3,10)];  Rv = diag(Sx.sigma_gps_v.^2);
        [xf, uv] = upd(xf, zv - xf.v, Hv, Rv, Sx.gate3);
        nis_p(k) = up.nis;  nis_v(k) = uv.nis;  if up.ok, Kp(k,:) = up.K(:,1).'; end
        if is_snap, up.z = zp; uv.z = zv; s.gps_p = up;  s.gps_v = uv; end
    end
    if EK.use_baro && k > 1 && mod(k-1, baro_every) == 0
        zb = -x(3) + bb_t(k) + n_b(k);
        Hb = [0 0 -1, zeros(1,12), 1];
        [xf, ub] = upd(xf, zb - (-xf.p(3) + xf.bb), Hb, Sx.sigma_baro^2, Sx.gate1);
        nis_b(k) = ub.nis;  if ub.ok, Kb(k,:) = ub.K.'; end
        if is_snap, ub.z = zb; s.baro = ub; end
    end
    wm_k = x(10:12) + bg_t(:,k) + sg*n_g(:,k);
    w_f  = w_f + a_lpf*((wm_k - xf.bg) - w_f);
    xhat = eskf16_to_controller(xf, w_f);
    nk   = xhat - x(1:12);  nk(4:6) = atan2(sin(nk(4:6)), cos(nk(4:6)));
    dth = eskf16_qlog(eskf16_qmult(eskf16_qconj(xf.q), eskf16_dcm2quat(Q_NB)));
    ek  = [x(1:3) - xf.p; vN - xf.v; dth; bg_t(:,k) - xf.bg; ba_t(:,k) - xf.ba; bb_t(k) - xf.bb];
    X(k,:) = x(1:12).';  Xhat(k,:) = xhat.';  Eerr(k,:) = ek.';  Pd(k,:) = diag(xf.P).';
    nees(k) = ek.'*(xf.P\ek);
    if is_snap
        s.P_plus = xf.P;  s.x_plus = xf;  s.x_true = x(1:12);  s.vN_true = vN;
        s.err = ek;  s.xhat12 = xhat;  s.bg_true = bg_t(:,k);  s.ba_true = ba_t(:,k);  s.bb_true = bb_t(k);
        SNAP{end+1} = s;
    end
    [k1, info] = RobustClosedLoopEOM(t(k), x, P, ref0, M, wk, nk);
    gB = P.g*[-sin(x(5)); cos(x(5))*sin(x(4)); cos(x(5))*cos(x(4))];
    fB = k1(7:9) + cross(x(10:12), x(7:9)) - gB;
    wm_prev = wm_k;  am_prev = fB + ba_t(:,k) + sa*n_a(:,k);
    WM(k,:) = wm_k.';  AM(k,:) = am_prev.';  Pref(k,:) = info.p_ref.';  Fa(k,:) = info.f_act.';
    if k == Nt, break; end
    h = SIM.dt;
    k2 = RobustClosedLoopEOM(t(k) + h/2, x + h/2*k1, P, ref0, M, wk, nk);
    k3 = RobustClosedLoopEOM(t(k) + h/2, x + h/2*k2, P, ref0, M, wk, nk);
    k4 = RobustClosedLoopEOM(t(k) + h,   x + h*k3,   P, ref0, M, wk, nk);
    x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    if mod(k, 5000) == 0, fprintf('%s baro=%d: t = %.1f s (%.0f s wall)\n', eskf_mode, use_baro, t(k), toc); end
end

sel = t >= 5;
SUM.rms_p = sqrt(mean(Eerr(sel,1:3).^2, 1));
SUM.rms_v = sqrt(mean(Eerr(sel,4:6).^2, 1));
SUM.rms_att = rad2deg(sqrt(mean(Eerr(sel,7:9).^2, 1)));
SUM.nees_mean = mean(nees(sel));
nm = @(v) mean(v(~isnan(v)));
SUM.nis_p = nm(nis_p(sel));  SUM.nis_v = nm(nis_v(sel));  SUM.nis_b = nm(nis_b(sel));
SUM.herr_max = max(sqrt(sum((X(:,1:2) - Pref(:,1:2)).^2, 2)));
SUM.zerr_max = max(abs(X(:,3) - Pref(:,3)));
SUM.f_peak = max(Fa(:));
disp(SUM);
Sx_out = Sx;  t_touch = M.t_touch;  Mpos = M.pos;  Mt = M.t;
save('-v7', out_file, 't', 'X', 'Xhat', 'Eerr', 'Pd', 'nees', 'nis_p', 'nis_v', 'nis_b', ...
     'Kb', 'Kp', 'Pref', 'Fa', 'SNAP', 'SUM', 'Sx_out', 'INIT', 't_touch', 'Mpos', 'Mt', 'WM', 'AM', 'wind');
end

function [F, Phi, Qd] = predict_mats(x, wm, am, dt, S)
% exactly the F, Phi, Qd built inside eskf16_predict.m
w_hat = wm - x.bg;  a_hat = am - x.ba;  Q = eskf16_q2dcm(x.q);
F = zeros(16);
F(1:3,4:6) = eye(3);  F(4:6,7:9) = -Q*eskf16_skew(a_hat);  F(4:6,13:15) = -Q;
F(7:9,7:9) = -eskf16_skew(w_hat);  F(7:9,10:12) = -eye(3);
Fd = F*dt;  Phi = eye(16) + Fd + 0.5*(Fd*Fd);
Qd = diag([zeros(1,3), S.sigma_a^2*dt*ones(1,3), S.sigma_g^2*dt*ones(1,3), ...
           S.sigma_bg^2*dt*ones(1,3), S.sigma_ba^2*dt*ones(1,3), S.sigma_bb^2*dt]);
end

function [x, u] = upd(x, nu, H, R, gate)
% exactly eskf16_update.m, plus a record of every intermediate
u.H = H;  u.R = R;  u.nu = nu;  u.P_minus = x.P;
S_ = H*x.P*H.' + R;  u.S = S_;
u.nis = nu.'*(S_\nu);  u.ok = u.nis <= gate;  u.gate = gate;
if ~u.ok, u.K = nan(16, numel(nu)); u.dx = nan(16,1); u.P_plus = x.P; return; end
K = (x.P*H.')/S_;  dx = K*nu;
IKH = eye(16) - K*H;  P = IKH*x.P*IKH.' + K*R*K.';
x.p = x.p + dx(1:3);  x.v = x.v + dx(4:6);
x.q = eskf16_qmult(x.q, eskf16_qexp(dx(7:9)));  x.q = x.q/norm(x.q);
x.bg = x.bg + dx(10:12);  x.ba = x.ba + dx(13:15);  x.bb = x.bb + dx(16);
G = eye(16);  G(7:9,7:9) = eye(3) - 0.5*eskf16_skew(dx(7:9));
x.P = G*P*G.';  x.P = 0.5*(x.P + x.P.');
u.K = K;  u.dx = dx;  u.G = G;  u.P_joseph = P;  u.P_plus = x.P;
end
