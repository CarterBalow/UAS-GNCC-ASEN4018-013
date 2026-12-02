%% Extended_Kalman_filter_quadrotor.m
% Error-state (multiplicative) EKF -- ESKF -- for the ASEN 4018 UAS quadrotor.
%
% Sensors (Pixhawk 6C + Holybro H-RTK F9P Helical), no magnetometer:
%   IMU   TDK ICM-42688-P  (6-DOF gyro + accel)  -> drives the prediction
%   Baro  TE MS5611        (pressure altitude)    -> height update, with bias state
%   GNSS  u-blox F9P       (NED position + velocity, standalone 'pvt' or 'rtk')
%
% Truth: mission_acceleration_attitude.csv (100 Hz)
%   columns  t, a_N, a_E, a_D (m/s^2, inertial NED, kinematic), roll, pitch, yaw (deg, 3-2-1)
% The truth position/velocity come from integrating a^N, the true body rates
% from consecutive attitudes, and the true accelerometer reading (specific
% force) from f^B = Q_{N/B}^T (a^N - g^N). Synthetic IMU / baro / GPS
% samples are generated from that truth and fed to the filter.
%
% -------------------------------------------------------------------------
% Nominal state  x = { p^N, v^N, q, b_g, b_a, b_b }
%   p^N, v^N  position / velocity in local NED (m, m/s), origin = takeoff point
%   q         unit quaternion [qw;qx;qy;qz] (scalar first, Hamilton), Q_{N/B}
%   b_g, b_a  gyro / accel bias (rad/s, m/s^2), body FRD
%   b_b       baro bias (m)
% Error state  dx = [dp; dv; dtheta; db_g; db_a; db_b]   (16 x 1)
%   q_true = q_hat (x) Exp(dtheta)     (dtheta: small rotation in the BODY frame)
%
% Kinematics (w_hat = w_m - b_g, a_hat = a_m - b_a):
%   p_dot = v,   v_dot = Q_{N/B} a_hat + g^N,   q_dot = 1/2 q (x) [0; w_hat]
% Error dynamics (continuous):
%   dp_dot     = dv
%   dv_dot     = -Q_{N/B} [a_hat]x dtheta - Q_{N/B} db_a - n_a
%   dtheta_dot = -[w_hat]x dtheta - db_g - n_g
%   db_g_dot = n_bg,  db_a_dot = n_ba,  db_b_dot = n_bb   (random walks)
% Discrete: Phi = I + F dt + (F dt)^2/2,  Qd = diag(0, sa^2 dt, sg^2 dt, sbg^2 dt, sba^2 dt, sbb^2 dt)
% Updates: h_gps,p = p,  h_gps,v = v,  h_baro = -p_D + b_b
%   K = P H^T (H P H^T + R)^-1,  Joseph-form covariance, chi^2 innovation gate,
%   inject dx into x, reset P with G = blkdiag(I, I, I - [dtheta/2]x, I, I, 1).
% -------------------------------------------------------------------------
%
% Cases (switch each on/off with PLOT.case_*), all on the SAME exact path:
%   1) no wind, no noise : exact sensor data -> filter must reproduce the exact path
%   2) no wind, noise    : datasheet noise, random-walk biases, 5 deg heading error
%   3) wind + noise      : as 2), and the vehicle tilts into 3 m/s wind + Dryden
%                          gusts (perfect path tracking assumed), which changes the
%                          true attitude, rates and accelerometer readings
% Figures per case (switch each with PLOT.*): flight path (exact vs. estimate),
% error in all 12 states with +/-3 sigma, normalized position error + position
% NEES, bias errors, NEES/NIS; plus one figure comparing all cases.
%
% Outputs: figures (saved to the repo's figures/6_state_estimation/), the cell array RES (one struct per case)
% in the workspace, and
% (optionally) eskf_estimate.csv in the 12-state controller format
%   [t xE yE zE phi theta psi uB vB wB p q r]  -- ready for ClosedLoopController.m
%
% All helper functions are local (bottom of this file): nothing else is needed
% on the path, and local functions can't be shadowed by toolbox functions with
% the same name (e.g. Aerospace Toolbox quat2dcm uses the opposite convention).

clear; clc; close all;
this_dir = fileparts(mfilename('fullpath'));
if isempty(this_dir), this_dir = pwd; end

% White figures regardless of the MATLAB theme (dark mode in R2025a+).
% These are session defaults: they stay set until MATLAB restarts.
try, set(groot, 'defaultFigureTheme', 'light'); catch, end
set(groot, 'defaultFigureColor', 'w', 'defaultAxesColor', 'w', ...
    'defaultAxesXColor', 'k', 'defaultAxesYColor', 'k', 'defaultAxesZColor', 'k', ...
    'defaultAxesGridColor', [0.15 0.15 0.15], 'defaultTextColor', 'k');
try, set(groot, 'defaultLegendColor', 'w', 'defaultLegendTextColor', 'k'); catch, end

%% ============================ SETTINGS =================================
SET.data_file = fullfile(this_dir, 'mission_acceleration_attitude.csv');
SET.board     = 'pixhawk6c';  % 'pixhawk6c' (default) or 'pixhawk6x' (fill in its specs below)
SET.gps_mode  = 'pvt';        % 'pvt' = standalone GNSS, 'rtk' = RTK fix (needs a base station)
SET.use_gps   = true;
SET.use_baro  = true;
SET.baro_rate = 50;           % Hz  (MS5611 at OSR 4096: ~8.2 ms per conversion, P and T alternate)
SET.gps_rate  = 5;            % Hz  (F9P helical: up to 7 Hz multi-GNSS)
SET.t_init    = 1.0;          % s   still window on the ground used to initialize (data is still until 1.02 s)
SET.psi0_err  = deg2rad(5);   % rad initial heading error (no magnetometer -> heading is a guess)
SET.bg0_true  = deg2rad([0.15; -0.10; 0.20]);   % rad/s  true gyro bias at t = 0
SET.ba0_true  = [0.05; -0.03; 0.08];            % m/s^2  true accel bias at t = 0
SET.seed      = 1;            % random seed (repeatable sensor noise)
SET.save_png  = true;
SET.write_csv = true;         % write eskf_estimate.csv (controller 12-state format)
SET.chi2_3_lo = 0.216;        % 95% two-sided bounds of chi^2 with 3 dof (position NEES)
SET.chi2_3_hi = 9.348;
SET.csv_case  = 'noise';      % case written to eskf_estimate.csv: 'ideal' | 'noise' | 'wind_noise'

%% --- Cases: each runs the filter against its own EXACT truth (same path) ---
PLOT.case_ideal      = true;  % 1) no wind, no noise: exact sensor data -> must reproduce the exact path
PLOT.case_noise      = true;  % 2) no wind, sensor noise + biases
PLOT.case_wind_noise = true;  % 3) wind + gusts, sensor noise + biases
%% --- Plot types (applied to every case switched on above) ---
PLOT.flight_path     = true;  % 3-D path, ground track, altitude: exact vs. ESKF
PLOT.state_errors    = true;  % all 12 states, estimate - exact, +/-3 sigma
PLOT.normalized_pos  = true;  % position error / sigma per axis + position NEES
PLOT.bias_errors     = true;  % gyro / accel / baro bias errors (noise cases only)
PLOT.consistency     = true;  % full NEES + NIS (noise cases only)
PLOT.case_comparison = true;  % error magnitude of every case on one figure

%% --- Wind (case 3); same intensity as motorf_robust / run_all_designs ---
WIND.speed    = 3;            % m/s mean wind
WIND.to_deg   = 90;           % deg, heading it blows TOWARD (90 = east)
WIND.sigma_u  = 0.99;         % m/s gust 1-sigma, horizontal (Dryden, W20 = 5 m/s, h = 1 m)
WIND.sigma_w  = 0.50;         % m/s gust 1-sigma, vertical
WIND.L_u      = 7.8;          % m   gust length scales -> time constants L / V
WIND.L_w      = 1.0;
WIND.alt_ramp = 0.5;          % m   wind tilt ramps in over the first 0.5 m (none on the ground)
WIND.seed     = 1;
root_dir_ = fileparts(fileparts(mfilename('fullpath')));   % quadrotor_gnc 2/
addpath(fullfile(root_dir_, 'analysis'));
S0_ = LoadRunAllSettings(root_dir_);
VEH.m  = S0_.P.m;                % kg  (read from run_all_designs.m)
clear root_dir_ S0_
VEH.nu = 0.5*1.03*1.0*0.04;      % N/(m/s)^2 drag (motorf_robust AERO)
%% =======================================================================

S = sensor_specs(SET.board, SET.gps_mode);
g = 9.80665;  gN = [0; 0; g];

%% ---------------- Truth from the mission CSV -----------------------------
D   = dlmread(SET.data_file, ',', 1, 0);
t   = D(:,1).';  N = numel(t);  dt = median(diff(t));
aN  = D(:,2:4).';                 % kinematic acceleration, NED
eul = deg2rad(D(:,5:7)).';        % [phi; theta; psi]

% CSV attitude: Euler -> quaternion, keep the sign continuous
qC = zeros(4,N);
for k = 1:N
    qC(:,k) = dcm2quat_(euler2dcm_(eul(:,k)));
    if k > 1 && qC(:,k).'*qC(:,k-1) < 0, qC(:,k) = -qC(:,k); end
end
% Position / velocity: integrate a^N (ZOH), with ground contact. The CSV
% ends the landing at ~0.026 m/s descent and never zeros it, so without this
% the vehicle would sink ~2 m below the ground by t = 200 s.
pT = zeros(3,N);  vT = zeros(3,N);  aT = aN;
airborne = false;  landed = false;  t_touch = NaN;
for k = 1:N-1
    if landed, aT(:,k) = 0; end
    vT(:,k+1) = vT(:,k) + aT(:,k)*dt;
    pT(:,k+1) = pT(:,k) + vT(:,k)*dt + 0.5*aT(:,k)*dt^2;
    if pT(3,k+1) < -0.05, airborne = true; end
    if airborne && ~landed && pT(3,k+1) >= 0          % touchdown: ground stops it
        aT(:,k)   = -vT(:,k)/dt;
        vT(:,k+1) = 0;
        pT(:,k+1) = pT(:,k) + 0.5*vT(:,k)*dt;
        landed = true;  t_touch = t(k+1);
    end
end
if landed, aT(:,N) = 0; end

% Body rates, specific force and the 12-state truth are built per case in
% build_truth_ (the attitude differs with wind; the path does not).

%% ---------------- Wind and the cases --------------------------------------
Wn = make_wind_(t, WIND);
CASES = struct( ...
  'name',  {'No wind, no noise', 'No wind, noise', 'Wind + noise'}, ...
  'tag',   {'ideal',             'noise',          'wind_noise'}, ...
  'wind',  {false,               false,            true}, ...
  'noise', {false,               true,             true}, ...
  'on',    {PLOT.case_ideal,     PLOT.case_noise,  PLOT.case_wind_noise});

gps_every  = max(1, round(1/(SET.gps_rate*dt)));
baro_every = max(1, round(1/(SET.baro_rate*dt)));
is_gps  = false(1,N);  is_gps(1:gps_every:N)   = SET.use_gps;
is_baro = false(1,N);  is_baro(1:baro_every:N) = SET.use_baro;

fig_dir = fullfile(fileparts(fileparts(fileparts(this_dir))), 'figures', '6_state_estimation');   % repo figures/
if SET.save_png && ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
fprintf('ESKF  board = %s, GPS = %s, baro = %d, IMU %.0f Hz, baro %.0f Hz, GPS %.0f Hz\n', ...
        S.board, upper(S.gps_mode), SET.use_baro, 1/dt, SET.baro_rate, SET.gps_rate);
if landed, fprintf('Truth: touchdown at t = %.2f s (ground contact applied)\n', t_touch); end

RES = {};
for c = 1:numel(CASES)
    C = CASES(c);
    if ~C.on, continue; end
    % exact truth for this case: same path; with wind the vehicle tilts into it
    W_c = [];  if C.wind, W_c = Wn; end
    TR  = build_truth_(t, pT, vT, aT, qC, gN, W_c, WIND.alt_ramp, VEH);
    SN  = make_sensors_(TR, S, SET, C.noise, eul(3,1));
    R   = run_eskf_(TR, SN, is_gps, is_baro, S, SET, gN);
    R.case = C;  R.TR = TR;  R.SN = SN;
    print_summary_(R, S, SET);
    plot_case_(R, is_gps, is_baro, S, SET, PLOT, fig_dir);
    RES{end+1} = R;
end

%% ---------------- All cases on one figure ---------------------------------
% Noise cases on linear axes; the exact-data case (round-off level) is
% reported in the title instead of drawn, so it doesn't flatten the axes.
if PLOT.case_comparison && ~isempty(RES)
    tag = sprintf('%s_%s', S.board, S.gps_mode);
    figure('Name', 'ESKF - case comparison', 'NumberTitle', 'off');
    ttl = {'|position error| [m]', '|attitude error| [deg]', '|body velocity error| [m/s]', '|body rate error| [deg/s]'};
    sc  = [1, 180/pi, 1, 180/pi];
    noisy = cellfun(@(x) x.case.noise, RES);
    note = '';
    ii = find(~noisy, 1);
    if ~isempty(ii)
        note = sprintf('  |  no wind, no noise: max |pos err| = %.1e m', max(sqrt(sum(RES{ii}.e12(1:3,:).^2, 1))));
    end
    for r = 1:4
        subplot(4,1,r); hold on; grid on;
        for c = find(noisy)
            plot(RES{c}.t, sc(r)*sqrt(sum(RES{c}.e12(3*r-2:3*r,:).^2, 1)));
        end
        ylabel(ttl{r});
        if r == 1
            legend(cellfun(@(x) x.case.name, RES(noisy), 'UniformOutput', false), 'Location', 'northeast');
            title(sprintf('Estimate - exact (%s, GPS %s)%s', S.board, upper(S.gps_mode), note));
        end
    end
    xlabel('t [s]');
    save_fig_(SET.save_png, fig_dir, ['eskf_case_comparison_' tag '.png']);
end

%% ---------------- Estimate in controller format ---------------------------
if SET.write_csv && ~isempty(RES)
    tags = cellfun(@(x) x.case.tag, RES, 'UniformOutput', false);
    ic = find(strcmp(tags, SET.csv_case), 1);  if isempty(ic), ic = 1; end
    E = RES{ic};
    csv_name = fullfile(this_dir, 'eskf_estimate.csv');
    fid = fopen(csv_name, 'w');
    fprintf(fid, 't_s,xE,yE,zE,phi,theta,psi,uB,vB,wB,p,q,r\n');
    fprintf(fid, ['%.3f' repmat(',%.6g', 1, 12) '\n'], [E.t; E.x12]);
    fclose(fid);
    fprintf('Wrote %s  (case: %s)\n', csv_name, E.case.name);
end

%% ========================================================================
%% Local functions
%% ========================================================================

function S = sensor_specs(board, gps_mode)
% sensor_specs - Noise / bias parameters for each sensor (1-sigma unless noted).
S.board = lower(board);  S.gps_mode = lower(gps_mode);
switch S.board
    case 'pixhawk6c'
        % --- IMU: TDK ICM-42688-P (datasheet DS-000347, low-noise mode) ---
        %   gyro 2.8 mdps/sqrt(Hz), accel 70 ug/sqrt(Hz) (z; 65 x/y)
        %   x10 for airframe vibration in flight (typical; tune from a flight log)
        S.sigma_g  = 10*deg2rad(2.8e-3);      % rad/s/sqrt(Hz)
        S.sigma_a  = 10*70e-6*9.80665;        % m/s^2/sqrt(Hz)
        % bias random walk: not on the datasheet -> ASSUMED until an Allan
        % variance from a stationary Pixhawk log replaces it
        S.sigma_bg = 1e-5;                    % rad/s^2/sqrt(Hz)
        S.sigma_ba = 1e-4;                    % m/s^3/sqrt(Hz)

        % --- Baro: TE MS5611-01BA03 ---
        %   resolution 0.012 mbar RMS at OSR 4096; at Boulder (rho ~1.03 kg/m^3)
        %   dh = dp/(rho g) -> 1.2 Pa / (1.03*9.81) = 0.12 m. x3 for prop wash /
        %   dynamic pressure on the board (ASSUMED).
        %   Absolute accuracy +/-1.5 mbar (~15 m) and drift (+/-1 mbar/yr, weather,
        %   self-heating) are why b_b is a state: it's zeroed at arm, then walks.
        S.sigma_baro = 3*(0.012*100)/(1.03*9.81);   % m  (~0.36 m)
        S.sigma_bb   = 0.02;                         % m/sqrt(s)  bias random walk (ASSUMED)

    case 'pixhawk6x'
        error(['sensor_specs: Pixhawk 6X specs not entered yet. Copy the pixhawk6c ', ...
               'block and replace the IMU noise densities (gyro, accel) and the baro ', ...
               'resolution with the 6X parts (check the exact board revision).']);
    otherwise
        error('sensor_specs: unknown board "%s"', board);
end

% --- GNSS: Holybro H-RTK F9P Helical (u-blox F9P) ---
%   datasheet -> 1-sigma: horizontal CEP = 1.1774 sigma, vertical R50 = 0.6745 sigma
%   PVT: 1.5 m CEP / 2.0 m R50 -> 1.27 m / 2.97 m
%   RTK: 0.01 m + 1 ppm        -> ~0.0085 m / ~0.015 m, x2 margin
%   velocity 0.05 m/s (50%); vertical velocity not given (ASSUMED 0.10)
%   NOTE: real standalone error is time-correlated (wanders over minutes);
%   white noise at these sigmas is optimistic about averaging it out.
switch S.gps_mode
    case 'rtk', S.sigma_gps_p = [0.017; 0.017; 0.03];
    case 'pvt', S.sigma_gps_p = [1.27; 1.27; 2.97];
    otherwise,  error('sensor_specs: gps_mode must be ''pvt'' or ''rtk''');
end
S.sigma_gps_v = [0.05; 0.05; 0.10];

S.gate3 = 11.34;           % chi^2, 3 dof, 99%
S.gate1 = 6.63;            % chi^2, 1 dof, 99%
S.yaw0_sigma_deg = 10;     % initial heading uncertainty (no magnetometer)
end

function Wn = make_wind_(t, W)
% make_wind_ - Mean wind + gusts in NED (m/s), 3 x N. Gusts are first-order
% Gauss-Markov with Dryden intensities and time constants L/V (the Dryden
% longitudinal filter is first order; the vertical one is approximated).
N = numel(t);  dt = t(2) - t(1);
chi = deg2rad(W.to_deg);
along = [cos(chi); sin(chi); 0];  cross_ = [-sin(chi); cos(chi); 0];
V   = max(W.speed, 1);
a_u = exp(-dt*V/W.L_u);  a_w = exp(-dt*V/W.L_w);
randn('seed', W.seed);  try, rng(W.seed); catch, end
g = zeros(3,N);  e = randn(3,N);
g(:,1) = [W.sigma_u; W.sigma_u; W.sigma_w].*e(:,1);
for k = 2:N
    g(1:2,k) = a_u*g(1:2,k-1) + sqrt(1 - a_u^2)*W.sigma_u*e(1:2,k);
    g(3,k)   = a_w*g(3,k-1)   + sqrt(1 - a_w^2)*W.sigma_w*e(3,k);
end
Wn = W.speed*along + along*g(1,:) + cross_*g(2,:) + [0;0;1]*g(3,:);
end

function TR = build_truth_(t, pT, vT, aT, qC, gN, Wn, alt_ramp, veh)
% build_truth_ - Exact truth for one case. The path (p, v, a) is the mission
% path in every case. Without wind the attitude is the CSV attitude. With wind
% the controller is assumed to track the path perfectly, so the thrust must
% also cancel drag on the air-relative velocity:
%   T^N = m (a^N - g^N) - s D^N,   D^N = -nu V_rel .* |V_rel|,   V_rel = v^N - W^N
% and the CSV attitude is tilted by the rotation taking m(a - g) onto T^N
% (s ramps 0 -> 1 over the first alt_ramp metres; no tilt on the ground).
% Body rates and specific force are then rebuilt from that attitude.
N = numel(t);  dt = t(2) - t(1);
qT = qC;
if ~isempty(Wn)
    for k = 1:N
        s = min(max(-pT(3,k)/alt_ramp, 0), 1);
        if s == 0, continue; end
        Vrel = vT(:,k) - Wn(:,k);
        Dn   = -veh.nu*Vrel.*abs(Vrel);
        T0 = veh.m*(aT(:,k) - gN);   T1 = T0 - s*Dn;
        u0 = T0/norm(T0);  u1 = T1/norm(T1);
        ax = cross(u0, u1);  sa = norm(ax);
        if sa > 1e-14
            qT(:,k) = quat_mult_(quat_exp_(ax/sa*atan2(sa, u0.'*u1)), qC(:,k));
        end
    end
end
for k = 2:N, if qT(:,k).'*qT(:,k-1) < 0, qT(:,k) = -qT(:,k); end, end

% Body rates consistent with q_{k+1} = q_k (x) Exp(w_k dt)
wT = zeros(3,N);
for k = 1:N-1
    wT(:,k) = quat_log_(quat_mult_(quat_conj_(qT(:,k)), qT(:,k+1)))/dt;
end
wT(:,N) = wT(:,N-1);
% Specific force (accelerometer), mid-step attitude like the filter
fT = zeros(3,N);
for k = 1:N
    q_mid   = quat_mult_(qT(:,k), quat_exp_(0.5*wT(:,k)*dt));
    fT(:,k) = quat2dcm_(q_mid).'*(aT(:,k) - gN);
end
% 12-state (controller) form
eulT = zeros(3,N);  vB = zeros(3,N);
for k = 1:N
    Qk = quat2dcm_(qT(:,k));
    eulT(:,k) = dcm2euler_(Qk);
    vB(:,k)   = Qk.'*vT(:,k);
end
TR.t = t;  TR.p = pT;  TR.v = vT;  TR.q = qT;  TR.w = wT;  TR.f = fT;
TR.eul = eulT;  TR.vB = vB;  TR.x12 = [pT; eulT; vB; wT];
TR.wind = Wn;
end

function SN = make_sensors_(TR, S, SET, noisy, psi_true0)
% make_sensors_ - Sensor samples from the exact truth.
%   noisy = false: exact data (no noise, no bias, exact initial heading)
%   noisy = true : datasheet noise, random-walk biases, SET.psi0_err heading error
% Same seed in every noisy case, so cases differ only by the wind.
N = numel(TR.t);  dt = TR.t(2) - TR.t(1);
if ~noisy
    SN.name = 'exact data';
    SN.bg = zeros(3,N);  SN.ba = zeros(3,N);  SN.bb = zeros(1,N);
    SN.wm = TR.w;  SN.am = TR.f;  SN.zp = TR.p;  SN.zv = TR.v;  SN.zb = -TR.p(3,:);
    SN.psi0 = psi_true0;
    return
end
randn('seed', SET.seed);  try, rng(SET.seed); catch, end
SN.name = 'datasheet noise + biases';
SN.bg = cumsum([SET.bg0_true, S.sigma_bg*sqrt(dt)*randn(3,N-1)], 2);
SN.ba = cumsum([SET.ba0_true, S.sigma_ba*sqrt(dt)*randn(3,N-1)], 2);
SN.bb = cumsum([0,            S.sigma_bb*sqrt(dt)*randn(1,N-1)], 2);   % baro zeroed at arm
SN.wm = TR.w + SN.bg + (S.sigma_g/sqrt(dt))*randn(3,N);
SN.am = TR.f + SN.ba + (S.sigma_a/sqrt(dt))*randn(3,N);
SN.zp = TR.p + S.sigma_gps_p.*randn(3,N);
SN.zv = TR.v + S.sigma_gps_v.*randn(3,N);
SN.zb = -TR.p(3,:) + SN.bb + S.sigma_baro*randn(1,N);
SN.psi0 = psi_true0 + SET.psi0_err;
end

function print_summary_(R, S, SET)
sel = R.t >= SET.t_init + 5;          % skip the first seconds of convergence
rms_ = @(r) sqrt(mean(r(:,sel).^2, 2)).';
fprintf('\n=== Case: %s  (%s) ===\n', R.case.name, R.SN.name);
fprintf('Estimate - exact, RMS for t >= %.0f s:\n', SET.t_init + 5);
fprintf('  position  N/E/D [m]      : %s\n', num2str(rms_(R.e12(1:3,:)), '%10.3g'));
fprintf('  attitude  r/p/y [deg]    : %s\n', num2str(rad2deg(rms_(R.e12(4:6,:))), '%10.3g'));
fprintf('  body vel  u/v/w [m/s]    : %s\n', num2str(rms_(R.e12(7:9,:)), '%10.3g'));
fprintf('  body rate p/q/r [deg/s]  : %s\n', num2str(rad2deg(rms_(R.e12(10:12,:))), '%10.3g'));
fprintf('  max |altitude error| [m] : %.3g\n', max(abs(R.e12(3,sel))));
if R.case.noise
    in3 = mean(abs(R.zpos(:,sel)) <= 3, 2).';
    pin = mean(R.nees_p(sel) >= SET.chi2_3_lo & R.nees_p(sel) <= SET.chi2_3_hi);
    fprintf('  normalized pos error within +/-3 sigma N/E/D: %s %%  (ideal 99.7)\n', num2str(100*in3, '%7.1f'));
    fprintf('  position NEES: mean %.2f (ideal 3), %.1f %% inside 95%% bounds\n', mean(R.nees_p(sel)), 100*pin);
    fprintf('  full NEES mean %.1f (ideal 16);  NIS gps p/v = %.2f / %.2f (ideal 3), baro = %.2f (ideal 1)\n', ...
            mean(R.nees(sel)), mean(R.nis_gp, 'omitnan'), mean(R.nis_gv, 'omitnan'), mean(R.nis_b, 'omitnan'));
    fprintf('  gated out: GPS pos %d, GPS vel %d, baro %d\n', R.n_rej.gp, R.n_rej.gv, R.n_rej.b);
else
    fprintf('  max |error| whole run: pos %.2e m, att %.2e deg (exact data -> round-off only)\n', ...
            max(max(abs(R.e12(1:3,:)))), rad2deg(max(max(abs(R.e12(4:6,:))))));
end
if ~isempty(R.TR.wind)
    fprintf('  wind: mean %.1f m/s, max |W| %.1f m/s\n', mean(sqrt(sum(R.TR.wind(1:2,:).^2, 1))), max(sqrt(sum(R.TR.wind.^2, 1))));
end
end

function plot_case_(R, is_gps, is_baro, S, SET, PLOT, fig_dir)
% plot_case_ - All figures for one case, each switched by PLOT.*
TR = R.TR;  SN = R.SN;  t = TR.t;  te = R.t;  kk = R.k0:numel(t);
tag = sprintf('%s_%s_%s', S.board, S.gps_mode, R.case.tag);
cname = sprintf('%s (GPS %s)', R.case.name, upper(S.gps_mode));
c_ex = [0 0 0];  c_es = [0 0.35 0.85];  c_sg = [0.85 0.2 0.2];
sel = te >= SET.t_init + 5;

% ---- Flight path: exact vs. ESKF ----
if PLOT.flight_path
    figure('Name', ['Flight path - ' R.case.name], 'NumberTitle', 'off');
    subplot(2,2,[1 3]); hold on; grid on;
    plot3(TR.p(2,:), TR.p(1,:), -TR.p(3,:), '-', 'Color', c_ex, 'LineWidth', 1.5);
    plot3(R.p(2,:), R.p(1,:), -R.p(3,:), '-', 'Color', c_es);
    xlabel('E [m]'); ylabel('N [m]'); zlabel('altitude [m]'); view(-35, 25);
    title(['Flight path - ' cname]);  legend('exact', 'ESKF', 'Location', 'northoutside');
    subplot(2,2,2); hold on; grid on; axis equal;
    gi = kk(is_gps(kk));
    plot(SN.zp(2,gi), SN.zp(1,gi), '.', 'Color', [0.78 0.78 0.78]);
    plot(TR.p(2,:), TR.p(1,:), '-', 'Color', c_ex, 'LineWidth', 1.5);
    plot(R.p(2,:), R.p(1,:), '-', 'Color', c_es);
    xlabel('E [m]'); ylabel('N [m]'); title('Ground track (gray: GPS)');
    subplot(2,2,4); hold on; grid on;
    if any(is_baro), bi = kk(is_baro(kk)); plot(t(bi), SN.zb(bi), '.', 'Color', [0.7 0.88 0.7]); end
    plot(t, -TR.p(3,:), '-', 'Color', c_ex, 'LineWidth', 1.5);
    plot(te, -R.p(3,:), '-', 'Color', c_es);
    xlabel('t [s]'); ylabel('altitude [m]'); title('Altitude (green: baro)');
    save_fig_(SET.save_png, fig_dir, ['eskf_flight_path_' tag '.png']);
end

% ---- Error in all 12 states: estimate - exact, +/- 3 sigma ----
if PLOT.state_errors
    figure('Name', ['State errors - ' R.case.name], 'NumberTitle', 'off');
    names = {'x_N [m]', 'y_E [m]', 'z_D [m]', '\phi [deg]', '\theta [deg]', '\psi [deg]', ...
             'u_B [m/s]', 'v_B [m/s]', 'w_B [m/s]', 'p [deg/s]', 'q [deg/s]', 'r [deg/s]'};
    rows = {'Position', 'Attitude (3-2-1 Euler)', 'Body velocity', 'Body rate'};
    scl = [1 1 1, 180/pi*[1 1 1], 1 1 1, 180/pi*[1 1 1]];
    for i = 1:12
        subplot(4,3,i); hold on; grid on;
        plot(te, scl(i)*R.e12(i,:), '-', 'Color', c_es);
        if R.case.noise
            s = 3*scl(i)*R.s12(i,:);
            plot(te, s, '--', 'Color', c_sg);  plot(te, -s, '--', 'Color', c_sg);
        end
        ylabel(['\delta ' names{i}]);
        if i == 2, title({cname, [rows{1} ' error (estimate - exact)']});
        elseif mod(i,3) == 2, title([rows{(i+1)/3} ' error (estimate - exact)']); end
        if i > 9, xlabel('t [s]'); end
    end
    save_fig_(SET.save_png, fig_dir, ['eskf_state_errors_' tag '.png']);
end

% ---- Normalized position error ----
if PLOT.normalized_pos
    figure('Name', ['Normalized position error - ' R.case.name], 'NumberTitle', 'off');
    ned_ = 'NED';
    for i = 1:3
        subplot(4,1,i); hold on; grid on;
        plot(te, R.zpos(i,:), '-', 'Color', c_es);
        plot(te([1 end]), [3 3], '--', 'Color', c_sg);  plot(te([1 end]), -[3 3], '--', 'Color', c_sg);
        plot(te([1 end]), [1 1], ':', 'Color', [0.4 0.4 0.4]);  plot(te([1 end]), -[1 1], ':', 'Color', [0.4 0.4 0.4]);
        ylabel(['\delta p_' ned_(i) ' / \sigma']);  ylim([-5 5]);
        in3 = 100*mean(abs(R.zpos(i,sel)) <= 3);
        if i == 1
            title({cname, sprintf('%s: %.1f%% within \\pm3\\sigma (ideal 99.7%%)', ned_(i), in3)});
        else
            title(sprintf('%s: %.1f%% within \\pm3\\sigma (ideal 99.7%%)', ned_(i), in3));
        end
    end
    subplot(4,1,4); hold on; grid on;
    semilogy(te, max(R.nees_p, 1e-30), '-', 'Color', c_es);
    plot(te([1 end]), SET.chi2_3_hi*[1 1], '--', 'Color', c_sg);
    plot(te([1 end]), SET.chi2_3_lo*[1 1], '--', 'Color', c_sg);
    plot(te([1 end]), [3 3], 'k:');
    set(gca, 'YScale', 'log');  ylabel('position NEES');  xlabel('t [s]');
    pin = 100*mean(R.nees_p(sel) >= SET.chi2_3_lo & R.nees_p(sel) <= SET.chi2_3_hi);
    title(sprintf('Position NEES (3 dof): mean %.2f (ideal 3), %.1f%% inside 95%% bounds', mean(R.nees_p(sel)), pin));
    save_fig_(SET.save_png, fig_dir, ['eskf_normalized_pos_err_' tag '.png']);
end

% ---- Bias errors (noise cases) ----
if PLOT.bias_errors && R.case.noise
    figure('Name', ['Bias errors - ' R.case.name], 'NumberTitle', 'off');
    ax_ = 'xyz';
    for i = 1:3
        subplot(3,3,i); hold on; grid on;
        s = rad2deg(3*sqrt(R.Pd(9+i,:)));
        plot(te, rad2deg(R.err(9+i,:)), 'b', te, s, 'r--', te, -s, 'r--');
        if i == 2, title({cname, ['gyro bias err ' ax_(i) ' [deg/s]']}); else, title(['gyro bias err ' ax_(i) ' [deg/s]']); end
        subplot(3,3,3+i); hold on; grid on;
        s = 3*sqrt(R.Pd(12+i,:));
        plot(te, R.err(12+i,:), 'b', te, s, 'r--', te, -s, 'r--');
        title(['accel bias err ' ax_(i) ' [m/s^2]']);
    end
    subplot(3,3,7:9); hold on; grid on;
    s = 3*sqrt(R.Pd(16,:));
    plot(te, R.err(16,:), 'b', te, s, 'r--', te, -s, 'r--');
    title('baro bias err [m]');  xlabel('t [s]');
    save_fig_(SET.save_png, fig_dir, ['eskf_bias_err_' tag '.png']);
end

% ---- Filter consistency (noise cases) ----
if PLOT.consistency && R.case.noise
    figure('Name', ['Consistency - ' R.case.name], 'NumberTitle', 'off');
    subplot(2,1,1);
    semilogy(te, max(R.nees, 1e-3)); hold on; grid on;
    plot(te([1 end]), [16 16], 'r--');
    ylabel('NEES'); title({cname, 'NEES, all 16 states (ideal 16)'});
    subplot(2,1,2); hold on; grid on;
    okg = ~isnan(R.nis_gp);  okb = ~isnan(R.nis_b);
    plot(te(okb), R.nis_b(okb), '.', te(okg), R.nis_gp(okg), '.', te(okg), R.nis_gv(okg), '.');
    plot(te([1 end]), [S.gate3 S.gate3], 'r--', te([1 end]), [S.gate1 S.gate1], 'm--');
    ylabel('NIS'); xlabel('t [s]'); legend('baro', 'GPS pos', 'GPS vel', '\chi^2_3 gate', '\chi^2_1 gate');
    save_fig_(SET.save_png, fig_dir, ['eskf_consistency_' tag '.png']);
end
end

function EST = run_eskf_(TR, SN, is_gps, is_baro, S, SET, gN)
% run_eskf_ - Initialize on the still window, then run the filter over the
% whole record. Logs the estimate, its errors against the exact truth TR,
% and the 1-sigma bounds.
%   TR : exact truth (t, p, v, q, w, x12)      SN : sensor set (realistic / ideal)
t = TR.t;  N = numel(t);

% --- Initialization (still on the ground) ---
k0  = find(t <= SET.t_init, 1, 'last');
win = 1:k0;
abar = mean(SN.am(:,win), 2);
phi0   = atan2(-abar(2), -abar(3));                    % tilt from gravity
theta0 = atan2( abar(1), sqrt(abar(2)^2 + abar(3)^2));
x.q  = dcm2quat_(euler2dcm_([phi0; theta0; SN.psi0])); % heading: assumed (no mag)
x.bg = mean(SN.wm(:,win), 2);                          % at rest: gyro mean = bias
x.ba = zeros(3,1);
x.bb = 0;                                              % baro is the height reference
x.v  = zeros(3,1);                                     % on the ground, not moving
gw   = win(is_gps(win));  bw = win(is_baro(win));
if SET.use_gps, x.p(1:2,1) = mean(SN.zp(1:2,gw), 2); else, x.p(1:2,1) = 0; end
if SET.use_baro, x.p(3,1) = -mean(SN.zb(bw)); elseif SET.use_gps, x.p(3,1) = mean(SN.zp(3,gw)); else, x.p(3,1) = 0; end

sig_pD0 = 0.2;  if ~SET.use_baro, sig_pD0 = S.sigma_gps_p(3); end
x.P = diag([ S.sigma_gps_p(1:2).^2; sig_pD0^2; ...
             0.05^2*ones(3,1); ...
             deg2rad([2; 2; S.yaw0_sigma_deg]).^2; ...
             deg2rad(0.1)^2*ones(3,1); ...
             0.2^2*ones(3,1); ...
             0.1^2 ]);

% --- Logs ---
L = N - k0 + 1;
EST.name = SN.name;  EST.k0 = k0;  EST.t = t(k0:N);
EST.p = nan(3,L); EST.v = nan(3,L); EST.eul = nan(3,L);
EST.bg = nan(3,L); EST.ba = nan(3,L); EST.bb = nan(1,L);
EST.Pd = nan(16,L); EST.err = nan(16,L); EST.nees = nan(1,L);
EST.nis_gp = nan(1,L); EST.nis_gv = nan(1,L); EST.nis_b = nan(1,L);
EST.x12 = nan(12,L);  EST.e12 = nan(12,L);  EST.s12 = nan(12,L);
EST.zpos = nan(3,L);  EST.nees_p = nan(1,L);
EST.n_rej = struct('gp', 0, 'gv', 0, 'b', 0);

Hp = [eye(3), zeros(3,13)];
Hv = [zeros(3), eye(3), zeros(3,10)];
Hb = [0 0 -1, zeros(1,12), 1];

for k = k0:N
    j = k - k0 + 1;
    if k > k0
        x = eskf_predict_(x, SN.wm(:,k-1), SN.am(:,k-1), t(k) - t(k-1), S, gN);
    end
    if is_gps(k) && k > k0
        [x, EST.nis_gp(j), ok] = eskf_update_(x, SN.zp(:,k) - x.p, Hp, diag(S.sigma_gps_p.^2), S.gate3);
        EST.n_rej.gp = EST.n_rej.gp + ~ok;
        [x, EST.nis_gv(j), ok] = eskf_update_(x, SN.zv(:,k) - x.v, Hv, diag(S.sigma_gps_v.^2), S.gate3);
        EST.n_rej.gv = EST.n_rej.gv + ~ok;
    end
    if is_baro(k) && k > k0
        [x, EST.nis_b(j), ok] = eskf_update_(x, SN.zb(k) - (-x.p(3) + x.bb), Hb, S.sigma_baro^2, S.gate1);
        EST.n_rej.b = EST.n_rej.b + ~ok;
    end

    % --- error-state error vs. exact truth (truth - estimate), for NEES ---
    Q   = quat2dcm_(x.q);
    dth = quat_log_(quat_mult_(quat_conj_(x.q), TR.q(:,k)));
    e   = [TR.p(:,k) - x.p; TR.v(:,k) - x.v; dth; SN.bg(:,k) - x.bg; SN.ba(:,k) - x.ba; SN.bb(k) - x.bb];
    EST.p(:,j) = x.p;  EST.v(:,j) = x.v;  EST.eul(:,j) = dcm2euler_(Q);
    EST.bg(:,j) = x.bg;  EST.ba(:,j) = x.ba;  EST.bb(j) = x.bb;
    EST.Pd(:,j) = diag(x.P);  EST.err(:,j) = e;  EST.nees(j) = e.'*(x.P\e);

    % --- 12-state (controller) estimate, its error vs. exact, and 1-sigma ---
    x12 = [x.p; EST.eul(:,j); Q.'*x.v; SN.wm(:,k) - x.bg];
    e12 = x12 - TR.x12(:,k);
    e12(4:6) = atan2(sin(e12(4:6)), cos(e12(4:6)));     % wrap Euler errors
    s_vB = sqrt(diag(Q.'*x.P(4:6,4:6)*Q));               % body-frame velocity sigma
    s_w  = sqrt(S.sigma_g^2/(t(2) - t(1)) + diag(x.P(10:12,10:12)));   % rate: noise + bias
    EST.x12(:,j) = x12;  EST.e12(:,j) = e12;
    EST.s12(:,j) = [sqrt(diag(x.P(1:3,1:3))); sqrt(diag(x.P(7:9,7:9))); s_vB; s_w];
    % (Euler sigma ~ body-frame dtheta sigma: valid for the small tilts flown here)

    % --- normalized position error ---
    ep = e(1:3);  Ppp = x.P(1:3,1:3);
    EST.zpos(:,j)  = ep./sqrt(diag(Ppp));
    EST.nees_p(j)  = ep.'*(Ppp\ep);
end
end

function x = eskf_predict_(x, wm, am, dt, S, gN)
% One IMU step: error covariance + nominal state.
w_hat = wm - x.bg;
a_hat = am - x.ba;
Q = quat2dcm_(x.q);

F = zeros(16);
F(1:3,   4:6)   =  eye(3);
F(4:6,   7:9)   = -Q*skew_(a_hat);
F(4:6,   13:15) = -Q;
F(7:9,   7:9)   = -skew_(w_hat);
F(7:9,   10:12) = -eye(3);
Fd  = F*dt;
Phi = eye(16) + Fd + 0.5*(Fd*Fd);
Qd  = diag([zeros(1,3), S.sigma_a^2*dt*ones(1,3), S.sigma_g^2*dt*ones(1,3), ...
            S.sigma_bg^2*dt*ones(1,3), S.sigma_ba^2*dt*ones(1,3), S.sigma_bb^2*dt]);
x.P = Phi*x.P*Phi.' + Qd;
x.P = 0.5*(x.P + x.P.');

q_mid = quat_mult_(x.q, quat_exp_(0.5*w_hat*dt));       % mid-step attitude
a_N   = quat2dcm_(q_mid)*a_hat + gN;
x.p   = x.p + x.v*dt + 0.5*a_N*dt^2;
x.v   = x.v + a_N*dt;
x.q   = quat_mult_(x.q, quat_exp_(w_hat*dt));
x.q   = x.q/norm(x.q);
end

function [x, nis, ok] = eskf_update_(x, nu, H, R, gate)
% Linear ESKF update: chi^2 gate, gain, Joseph form, inject, reset.
S_  = H*x.P*H.' + R;
nis = nu.'*(S_\nu);
ok  = nis <= gate;
if ~ok, return; end
K   = (x.P*H.')/S_;
dx  = K*nu;
IKH = eye(16) - K*H;
P   = IKH*x.P*IKH.' + K*R*K.';

x.p  = x.p  + dx(1:3);
x.v  = x.v  + dx(4:6);
x.q  = quat_mult_(x.q, quat_exp_(dx(7:9)));  x.q = x.q/norm(x.q);
x.bg = x.bg + dx(10:12);
x.ba = x.ba + dx(13:15);
x.bb = x.bb + dx(16);

G = eye(16);  G(7:9,7:9) = eye(3) - 0.5*skew_(dx(7:9));
x.P = G*P*G.';
x.P = 0.5*(x.P + x.P.');
end

function save_fig_(do_save, fig_dir, name)
% one subfolder per GPS mode: rtk/ or standalone_gps/ (pvt)
if ~do_save, return; end
sub = 'standalone_gps';
if contains(name, '_rtk'), sub = 'rtk'; end
d = fullfile(fig_dir, sub);
if ~exist(d, 'dir'), mkdir(d); end
saveas(gcf, fullfile(d, name));
end

function S = skew_(a)
S = [0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
end

function r = quat_mult_(q, p)
% Hamilton product, scalar first
r = [q(1)*p(1) - q(2:4).'*p(2:4);
     q(1)*p(2:4) + p(1)*q(2:4) + cross(q(2:4), p(2:4))];
end

function qc = quat_conj_(q)
qc = [q(1); -q(2:4)];
end

function q = quat_exp_(phi)
% rotation vector -> unit quaternion
n = norm(phi);
if n < 1e-8
    q = [1; 0.5*phi];  q = q/norm(q);
else
    q = [cos(n/2); (phi/n)*sin(n/2)];
end
end

function phi = quat_log_(q)
% unit quaternion -> rotation vector (shortest)
if q(1) < 0, q = -q; end
nv = norm(q(2:4));
if nv < 1e-12, phi = 2*q(2:4);
else,          phi = 2*atan2(nv, q(1))*q(2:4)/nv;
end
end

function Q = quat2dcm_(q)
% q -> Q_{N/B} (body -> NED)
qw = q(1); qv = q(2:4);
Q = (qw^2 - qv.'*qv)*eye(3) + 2*(qv*qv.') + 2*qw*skew_(qv);
end

function Q = euler2dcm_(e)
% 3-2-1 Euler [phi; theta; psi] -> Q_{N/B} (same matrix as QuadrotorEOM.m)
cph = cos(e(1)); sph = sin(e(1)); cth = cos(e(2)); sth = sin(e(2)); cps = cos(e(3)); sps = sin(e(3));
Q = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;
     cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
     -sth,    sph*cth,               cph*cth];
end

function e = dcm2euler_(Q)
% Q_{N/B} -> 3-2-1 Euler [phi; theta; psi]
e = [atan2(Q(3,2), Q(3,3)); -asin(max(min(Q(3,1), 1), -1)); atan2(Q(2,1), Q(1,1))];
end

function q = dcm2quat_(R)
% Q_{N/B} -> unit quaternion (Shepperd), consistent with quat2dcm_
tr = trace(R);
if tr > 0
    s = 2*sqrt(tr + 1);
    q = [0.25*s; (R(3,2)-R(2,3))/s; (R(1,3)-R(3,1))/s; (R(2,1)-R(1,2))/s];
elseif R(1,1) > R(2,2) && R(1,1) > R(3,3)
    s = 2*sqrt(1 + R(1,1) - R(2,2) - R(3,3));
    q = [(R(3,2)-R(2,3))/s; 0.25*s; (R(1,2)+R(2,1))/s; (R(1,3)+R(3,1))/s];
elseif R(2,2) > R(3,3)
    s = 2*sqrt(1 + R(2,2) - R(1,1) - R(3,3));
    q = [(R(1,3)-R(3,1))/s; (R(1,2)+R(2,1))/s; 0.25*s; (R(2,3)+R(3,2))/s];
else
    s = 2*sqrt(1 + R(3,3) - R(1,1) - R(2,2));
    q = [(R(2,1)-R(1,2))/s; (R(1,3)+R(3,1))/s; (R(2,3)+R(3,2))/s; 0.25*s];
end
if q(1) < 0, q = -q; end
q = q/norm(q);
end
