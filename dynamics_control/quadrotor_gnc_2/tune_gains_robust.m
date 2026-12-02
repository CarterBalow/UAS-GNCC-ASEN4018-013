%% tune_gains_robust - Tune the BODY-TILT gains for path following in wind,
%% gusts and sensor noise, with motor lag + saturation.
%%
%% Same search as tune_gains.m (pattern search in log-gain space), but the
%% gains are scored on the realistic model in motorf_robust/:
%%   mission profile -> your cascade (ClosedLoopController) -> mixer ->
%%   motor saturation + first-order lag (P.tau_m) -> EOM with wind/gust
%%   drag + CP moment, controller fed truth + AR(1) estimate noise
%% (vehicle, motors, drag, wind, noise and mission all come from the
%% SETTINGS block of motorf_robust/main_motorf_robust.m, which in turn
%% reads mass/inertia/gains from run_all_designs.m).
%%
%% Tuned (9 gains):
%%   horizontal  [kpx_pos kpu kiu]       -> x AND y
%%   vertical    [kpz_pos kpw kiw]
%%   attitude    [kp_att kd_att ki_att]  -> roll AND pitch inner PID
%%
%% Cost (mean over TUNE.seeds; each seed = its own gusts + noise):
%%   w.h_rms*RMS|e_xy| + w.h_max*max|e_xy| + w.z_rms*RMS|e_z| + w.z_max*max|e_z|
%%   + w.thr*(collective thrust above ~2 Hz, N) + w.dif*(motor-difference above ~2 Hz, N)
%%   + w.sat*(fraction of time a motor is saturated) + tilt penalty
%% i.e. follow the path as closely as possible WITHOUT turning sensor noise
%% into thrust chatter.
%%
%% Robustness guard (before every sim, ~free): linearized hover loops WITH
%% the motor lag must have damping >= TUNE.min_zeta, both
%%   z:  tau s^4 + s^3 + kpw s^2 + (kpw kpz + kiw) s + kiw kpz
%%   x/y cascade: position PI -> tilt -> attitude PID -> motor lag -> 1/(I s^2)
%% Gain sets that fail are rejected without simulating. If the STARTING
%% gains fail, they are first pulled back into the feasible region.
%%
%% Validation: tuned gains are re-scored on TUNE.val_seeds (gusts/noise
%% the tuner never saw). Then run motorf_robust/main_motorf_robust.m to see
%% the ESKF cases with the new gains.
%%
%% Output: gains written into run_all_designs.m (GB.*, backup in
%% _claude_tmp/gain_backups/) when TUNE.write_to_run_all and the cost
%% improved; also figures/tuned_gains_robust.txt.

clc; clear; close all;
this_dir = fileparts(mfilename('fullpath'));
p_ = strsplit(genpath(this_dir), pathsep);
p_ = p_(~cellfun(@isempty, p_) & cellfun(@isempty, strfind(p_, '_claude_tmp')));
addpath(strjoin(p_, pathsep));
q_ = strsplit(path, pathsep);
q_ = q_(~cellfun(@isempty, strfind(q_, '_claude_tmp')));
if ~isempty(q_), rmpath(q_{:}); end
rehash;
clear p_ q_

%% ========================= TUNING OPTIONS ==============================
TUNE.seeds      = [1 2];     % gust/noise seeds used for tuning (more = slower, less overfit)
TUNE.val_seeds  = [11 12];   % unseen seeds for the final check
TUNE.noise      = true;      % score with the AR(1) estimate noise on
TUNE.t_end      = inf;        % s, Inf = whole mission (60 = faster first pass)
TUNE.min_zeta   = 0.30;      % min damping of every linearized hover pole (with motor lag)
TUNE.max_tilt   = 25;        % deg, tilt above this is penalized
TUNE.step0      = log(2);    % first step: x2 / /2 on each gain
TUNE.step_min   = log(1.05); % stop when steps are below 5%
TUNE.max_evals  = 200;       % sim budget (each eval = numel(seeds) mission runs)
TUNE.gain_bounds = [1e-4 100];
% cost weights (errors in m, thrust activity in N)
TUNE.w.h_rms = 1.0;   TUNE.w.h_max = 0.3;
TUNE.w.z_rms = 1.0;   TUNE.w.z_max = 0.3;
TUNE.w.thr   = 0.05;  % per N of high-frequency collective thrust
TUNE.w.dif   = 0.10;  % per N of high-frequency motor-to-motor difference
TUNE.w.sat   = 2.0;   % per unit fraction of time saturated
TUNE.w.tilt  = 0.05;  % per deg above max_tilt
TUNE.write_to_run_all = true;
% Gains held FIXED (not searched). kpx_pos also sets kpy_pos.
% Remove a field to let the tuner choose it again.
% TUNE.fixed.kpx_pos = 0.99;   % example: uncomment to hold a gain fixed
%% =======================================================================

mf_dir = fullfile(this_dir, 'motorf_robust');
S  = LoadMotorfSettings(mf_dir);
P  = S.P;  GB = S.GB;  SIM = S.SIM;  Wd = S.W;  NS = S.NS;
[M, t_mis_end] = LoadMission(SIM, mf_dir);
t_end = min([SIM.t_end, TUNE.t_end, t_mis_end + 2]);
t  = (0:SIM.dt:t_end).';
Nt = numel(t);

ref0 = GB;
ref0.x_mode = 'velocity';  ref0.y_mode = 'velocity';  ref0.z_mode = 'velocity';
ref0.vx = 0;  ref0.vy = 0;  ref0.vz = 0;
ref0.x  = 0;  ref0.y  = 0;  ref0.z  = 0;
ref0.psi = 0;
ref0.u_max = SIM.v_cap;  ref0.v_max = SIM.v_cap;  ref0.w_max = SIM.v_cap;
ref0.acc_ff = SIM.acc_ff;

%% Disturbance sets: one per seed (gusts + noise), built once
DT = MakeSet(t, Wd, NS, TUNE.seeds, TUNE.noise);
DV = MakeSet(t, Wd, NS, TUNE.val_seeds, TUNE.noise);

fprintf('tune_gains_robust: mission %.1f s at dt = %.3f s, motor tau = %.3f s, v_cap = %.2f m/s\n', ...
        t_end, SIM.dt, P.tau_m, SIM.v_cap);
fprintf('Wind %.1f m/s toward %g deg + Dryden (W20 = %g), noise %s, %d tuning seed(s)\n\n', ...
        Wd.speed, Wd.to_deg, Wd.W20, mat2str(TUNE.noise), numel(TUNE.seeds));

%% Starting gains
if ~isfield(GB, 'kp_att'), error('tune_gains_robust: run_all_designs.m has no GB.kp_att / kd_att / ki_att'); end
g0 = [GB.kpx_pos GB.kpu GB.kiu GB.kpz_pos GB.kpw GB.kiw GB.kp_att GB.kd_att GB.ki_att];
gname = {'kpx_pos', 'kpu', 'kiu', 'kpz_pos', 'kpw', 'kiw', 'kp_att', 'kd_att', 'ki_att'};
is_fixed = false(1, numel(gname));
if isfield(TUNE, 'fixed')
    ff = fieldnames(TUNE.fixed);
    for i = 1:numel(ff)
        j = find(strcmp(gname, ff{i}));
        if isempty(j), error('TUNE.fixed.%s is not a tuned gain', ff{i}); end
        is_fixed(j) = true;
    end
    if any(is_fixed)
        fprintf('Fixed gains: %s\n', strjoin(cellfun(@(f) sprintf('%s = %g', f, TUNE.fixed.(f)), ff.', ...
                'UniformOutput', false), ', '));
    end
end
[zz, zx] = HoverDamping(g0, P);
fprintf('Current gains: hover damping with motor lag  z: %.3f   x/y cascade: %.3f\n', zz, zx);

% Pull the start into the feasible region if needed
gs = g0;
for j = find(is_fixed), gs(j) = TUNE.fixed.(gname{j}); end
for it = 1:40
    [zz, zx] = HoverDamping(gs, P);
    if zz >= TUNE.min_zeta && zx >= TUNE.min_zeta, break; end
    if zz < TUNE.min_zeta, iz = 4:6; iz = iz(~is_fixed(iz)); gs(iz) = gs(iz)*0.7; end   % slow the z loop
    if zx < TUNE.min_zeta, gs(7:9) = gs(7:9).*[1.2 1.2 0.8]; end   % faster attitude loop, less attitude integral
end
if any(gs ~= g0)
    fprintf('Start pulled to feasible gains: [%s]  (z %.3f, x/y %.3f)\n', sprintf('%.4g ', gs), zz, zx);
end

cost   = @(g, D) RobustCost(g, P, ref0, M, t, D, TUNE, true);
cost_ng = @(g, D) RobustCost(g, P, ref0, M, t, D, TUNE, false);   % no guard: score ANY gains in the sim

[J0, B0] = cost_ng(g0, DT);   % current gains, as they fly today
[Js, ~]  = cost(gs, DT);
fprintf('\nCost  current gains: %s\n', CostStr(J0, B0));
u = log(gs);  J = Js;  nev = 2;  step = TUNE.step0;  tic;
fprintf('Cost  start gains  : %.4f\n\nSearching (each eval = %d mission run(s))...\n', Js, numel(TUNE.seeds));
while step >= TUNE.step_min && nev < TUNE.max_evals
    improved = false;
    for k = find(~is_fixed)
        for sgn = [1 -1]
            ut = u;  ut(k) = ut(k) + sgn*step;
            gt = min(max(exp(ut), TUNE.gain_bounds(1)), TUNE.gain_bounds(2));
            Jt = cost(gt, DT);  nev = nev + 1;
            if Jt < J - 1e-4
                J = Jt;  u = log(gt);  improved = true;
                fprintf('  eval %3d (%5.0f s)  cost %.4f  (%s x%.3g)\n', nev, toc, J, ...
                        gname{k}, exp(sgn*step));
                break;
            end
        end
        if nev >= TUNE.max_evals, break; end
    end
    if ~improved, step = step/2; fprintf('  step -> x%.3f\n', exp(step)); end
end
g = exp(u);
[J1, B1] = cost(g, DT);
fprintf('\nDone: %d evals, %.0f s\n', nev, toc);

%% Report: tuning seeds and unseen validation seeds
[Jv0, V0] = cost_ng(g0, DV);
[Jv1, V1] = cost(g, DV);
[zz1, zx1] = HoverDamping(g, P);
fprintf('\n%-10s %9s %9s %9s %9s %9s %9s %7s %7s %8s\n', '', 'cost', 'rms xy', 'max xy', ...
        'rms z', 'max z', 'thr hf', 'dif hf', 'sat%', 'tilt');
fprintf('%-10s %9s %9s %9s %9s %9s %9s %7s %7s %8s\n', '', '', '[m]', '[m]', '[m]', '[m]', '[N]', '[N]', '', '[deg]');
Row('tune  old', J0, B0);  Row('tune  new', J1, B1);
Row('valid old', Jv0, V0); Row('valid new', Jv1, V1);
fprintf('Hover damping with motor lag:  z %.3f -> %.3f,  x/y %.3f -> %.3f\n', ...
        HoverDampingZ(g0, P), zz1, HoverDampingX(g0, P), zx1);

out = {sprintf('%% ---- BODY TILT (tune_gains_robust %s; wind+gusts+noise, motor tau %.3f s) ----', ...
               datestr(now, 'yyyy-mm-dd'), P.tau_m)};
out{end+1} = sprintf('GB.kpx_pos = %.4g;  GB.kpu = %.4g;  GB.kiu = %.4g;', g(1), g(2), g(3));
out{end+1} = sprintf('GB.kpy_pos = %.4g;  GB.kpv = %.4g;  GB.kiv = %.4g;', g(1), g(2), g(3));
out{end+1} = sprintf('GB.kpz_pos = %.4g;  GB.kpw = %.4g;  GB.kiw = %.4g;', g(4), g(5), g(6));
out{end+1} = sprintf('GB.kp_att = %.4g;  GB.kd_att = %.4g;  GB.ki_att = %.4g;', g(7), g(8), g(9));
fprintf('\n%s\n', out{:});
fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'gains');   % repo figures/
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
fid = fopen(fullfile(fig_dir, 'tuned_gains_robust.txt'), 'w');  fprintf(fid, '%s\n', out{:});  fclose(fid);

if TUNE.write_to_run_all
    if J1 < J0 - 1e-4 && Jv1 < Jv0
        upd.GB = struct('kpx_pos', g(1), 'kpu', g(2), 'kiu', g(3), ...
                        'kpy_pos', g(1), 'kpv', g(2), 'kiv', g(3), ...
                        'kpz_pos', g(4), 'kpw', g(5), 'kiw', g(6), ...
                        'kp_att', g(7), 'kd_att', g(8), 'ki_att', g(9));
        WriteGainsToRunAll(this_dir, upd, 'tune_gains_robust.m (wind+gusts+noise+motor lag)');
        fprintf('Now run motorf_robust/main_motorf_robust.m to check the ESKF cases.\n');
    else
        fprintf('\nNo improvement on BOTH tuning and validation seeds -- run_all_designs.m not changed.\n');
    end
end

%% ============================ local functions ==========================
function D = MakeSet(t, W, NS, seeds, use_noise)
for i = 1:numel(seeds)
    D(i) = MakeDisturbance(t, W, NS, seeds(i), use_noise); %#ok<AGROW>
end
end

function D = MakeDisturbance(t, W, NS, seed, use_noise)
Nt = numel(t);  dt = t(2) - t(1);
W.V = W.speed;  W.seed = seed;
gust = DrydenGusts(t, W);
chi = deg2rad(W.to_deg);
D.wind = W.speed*[cos(chi), sin(chi), 0] + gust;
D.noise = zeros(Nt, 12);
if use_noise
    randn('seed', 1000 + seed);  try, rng(1000 + seed); catch, end %#ok<RAND>
    sig = [NS.pos*[1 1 1], NS.att*[1 1 1], NS.vel*[1 1 1], NS.rate*[1 1 1]];
    tau = [NS.tau_pos*[1 1 1], NS.tau_att*[1 1 1], NS.tau_vel*[1 1 1], NS.tau_rate*[1 1 1]];
    a = exp(-dt./tau);  e = randn(Nt, 12);
    D.noise(1,:) = sig.*e(1,:);
    for k = 2:Nt
        D.noise(k,:) = a.*D.noise(k-1,:) + sqrt(1 - a.^2).*sig.*e(k,:);
    end
end
end

function [J, B] = RobustCost(g, P, ref0, M, t, D, TUNE, guard)
% Mean cost over the disturbance sets D; B = mean metrics (for reports)
B = struct('h_rms', NaN, 'h_max', NaN, 'z_rms', NaN, 'z_max', NaN, 'thr_hf', NaN, ...
           'dif_hf', NaN, 'sat_pct', NaN, 'tilt_max', NaN);
[zz, zx] = HoverDamping(g, P);
if guard && (zz < TUNE.min_zeta || zx < TUNE.min_zeta)
    J = 100 + 100*(max(0, TUNE.min_zeta - zz) + max(0, TUNE.min_zeta - zx));
    return
end
ref = ref0;
ref.kpx_pos = g(1); ref.kpu = g(2); ref.kiu = g(3);
ref.kpy_pos = g(1); ref.kpv = g(2); ref.kiv = g(3);
ref.kpz_pos = g(4); ref.kpw = g(5); ref.kiw = g(6);
ref.kp_att  = g(7); ref.kd_att = g(8); ref.ki_att = g(9);
w = TUNE.w;  J = 0;  f = fieldnames(B);  acc = zeros(1, numel(f));
for s = 1:numel(D)
    try
        R = SimMissionFast(P, ref, M, t, D(s).wind, D(s).noise);
    catch
        R.ok = false;
    end
    if ~R.ok, J = 50; return; end
    Jc = w.h_rms*R.h_rms + w.h_max*R.h_max + w.z_rms*R.z_rms + w.z_max*R.z_max ...
       + w.thr*R.thr_hf + w.dif*R.dif_hf + w.sat*R.sat_pct/100 ...
       + w.tilt*max(0, R.tilt_max - TUNE.max_tilt);
    J = J + Jc/numel(D);
    for k = 1:numel(f), acc(k) = acc(k) + R.(f{k})/numel(D); end
end
for k = 1:numel(f), B.(f{k}) = acc(k); end
end

function [zz, zx] = HoverDamping(g, P)
zz = HoverDampingZ(g, P);  zx = HoverDampingX(g, P);
end

function z = HoverDampingZ(g, P)
% z: position P -> velocity PI -> thrust -> motor lag -> 1/s^2
kpz = g(4); kpw = g(5); kiw = g(6);
z = MinZeta(roots([P.tau_m, 1, kpw, kpw*kpz + kiw, kiw*kpz]));
end

function z = HoverDampingX(g, P)
% x (and y): position P -> velocity PI -> tilt -> attitude PID -> motor
% lag -> 1/(I s^2) -> g*tilt -> 1/s^2   (small angles, hover)
% The attitude D term acts on the measured RATE (L = -kp e - kd p - ki xi),
% not on the error, so the tilt command only enters through (kp s + ki):
%   theta/theta_ref = (kp s + ki) / D(s),  D = I s^3 (tau s+1) + kd s^2 + kp s + ki
kph = g(1); kpu = g(2); kiu = g(3); kpa = g(7); kda = g(8); kia = g(9);
I = max(P.Ix, P.Iy);
N = [kda kpa kia];
D = conv([I 0 0 0], [P.tau_m 1]);  D(end-2:end) = D(end-2:end) + N;
C1 = conv(D, [1 0 0 0]);
C2 = conv([kpa kia], conv([kpu kiu], [1 kph]));
C  = C1;  C(end-numel(C2)+1:end) = C(end-numel(C2)+1:end) + C2;
z = MinZeta(roots(C));
end

function z = MinZeta(r)
r = r(abs(r) > 1e-9);
if isempty(r), z = 0; return; end
z = min(-real(r)./abs(r));
end

function s = CostStr(J, B)
s = sprintf('%.4f  (rms xy %.3f m, max xy %.3f m, rms z %.3f m, thr hf %.2f N, sat %.1f%%)', ...
            J, B.h_rms, B.h_max, B.z_rms, B.thr_hf, B.sat_pct);
end

function Row(name, J, B)
fprintf('%-10s %9.4f %9.3f %9.3f %9.3f %9.3f %9.3f %7.3f %7.2f %8.2f\n', name, J, B.h_rms, ...
        B.h_max, B.z_rms, B.z_max, B.thr_hf, B.dif_hf, B.sat_pct, B.tilt_max);
end
