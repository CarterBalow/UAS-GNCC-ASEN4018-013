%% tune_gains - Automatic outer-loop gain tuning for body tilt and thrust vec.
%%
%% Reads EVERYTHING (vehicle params, targets, speed caps, starting gains,
%% start state, settle band) from the SETTINGS block of run_all_designs.m,
%% so re-run this whenever the parameters change. Nothing is hardcoded here
%% except the tuning options below.
%%
%% Tuned per design (thrust vec gains are shared by common + separate):
%%   horizontal  [kpos_h kp_h ki_h]  -> applied to x AND y
%%   vertical    [kpos_z kp_z ki_z]
%% Speed caps (u_max/v_max/w_max) are NOT tuned -- they are requirements.
%%
%% Objective: fastest 5% position settling (summed over x, y, z), subject
%% to overshoot <= TUNE.max_overshoot on BOTH position and velocity,
%% averaged over a SET of test moves so the gains don't overfit one step:
%% the run_all target scaled by TUNE.move_scales, plus the full move from
%% a perturbed start (TUNE.perturb_deg roll/pitch)
%% (velocity overshoot is measured against the speed cap, so this also
%% keeps the vehicle within TUNE.max_overshoot of the cap).
%%
%% Search: pattern (compass) search in log-gain space -- each gain is
%% multiplied/divided by a step factor; the step shrinks when nothing
%% improves. Robust to the non-smooth settling-time cost.
%%
%% Output: the tuned gains are WRITTEN INTO run_all_designs.m automatically
%% (TUNE.write_to_run_all; only designs whose cost improved; backup in
%% _claude_tmp/gain_backups/), plus the same GB./GT. lines in
%% figures/tuned_gains.txt and a before/after transient table.

clc; clear; close all;
this_dir = fileparts(mfilename('fullpath'));
% Project folders on the path, EXCEPT _claude_tmp (old backups must never
% shadow the real files); also drop it if an earlier run added it, and
% refresh MATLAB's file cache so edited files are picked up.
p_ = strsplit(genpath(this_dir), pathsep);
p_ = p_(~cellfun(@isempty, p_) & cellfun(@isempty, strfind(p_, '_claude_tmp')));
addpath(strjoin(p_, pathsep));
q_ = strsplit(path, pathsep);
q_ = q_(~cellfun(@isempty, strfind(q_, '_claude_tmp')));
if ~isempty(q_), rmpath(q_{:}); end
rehash;
clear p_ q_

%% ========================= TUNING OPTIONS ==============================
TUNE.designs       = {'bodytilt', 'thrustvec'};  % which to tune
TUNE.max_overshoot = 0.10;    % max overshoot, position AND velocity (fraction)
TUNE.step0         = log(2);  % first step: x2 / /2 on each gain
TUNE.step_min      = log(1.05); % stop when steps are below 5%
TUNE.max_evals     = 300;     % sim budget per design
TUNE.gain_bounds   = [1e-3 50];   % keep every gain inside these
TUNE.move_scales   = [1 0.5 0.2]; % test moves = target * these
TUNE.perturb_deg   = 5;       % extra case: full move from +/-this roll/pitch (0 = off)
TUNE.write_to_run_all = true; % write improved gains into run_all_designs.m
                              % (false = only print / save tuned_gains.txt)
%% =======================================================================

%% Settings from run_all_designs.m (vehicle, targets, caps, start gains)
S = LoadRunAllSettings(this_dir);
P = S.P;  R = S.R;  GB = S.GB;  GT = S.GT;  tspan = S.tspan;  x0 = S.x0(:);

% Test cases: one full move from a perturbed start, then scaled copies of
% the target move. The LAST case (the plain full move) is the one shown in
% the before/after tables.
cases = struct('R', {}, 'x0', {});
if TUNE.perturb_deg > 0
    xp = x0;  xp(4) = xp(4) + deg2rad(TUNE.perturb_deg);  xp(5) = xp(5) - deg2rad(TUNE.perturb_deg);
    cases(end+1) = struct('R', R, 'x0', xp);
end
for sc = sort(TUNE.move_scales)
    Rc = R;
    Rc.x = x0(1) + sc*(R.x - x0(1));
    Rc.y = x0(2) + sc*(R.y - x0(2));
    Rc.z = x0(3) + sc*(R.z - x0(3));
    cases(end+1) = struct('R', Rc, 'x0', x0);
end

% Run long enough to see settling at the speed cap
dist = abs([R.x R.y R.z] - x0(1:3)');
caps = [GB.u_max GB.v_max GB.w_max; GT.u_max GT.v_max GT.w_max];
t_end = max(tspan(end), 1.5*max(dist ./ min(caps, [], 1)) + 15);
tspan_tune = [0 t_end];

if strcmpi(R.z_mode, 'position') && R.z > x0(3)
    warning(['R.z = %.2f is BELOW the start (NED, + down). For a climb use ' ...
             'a negative R.z.'], R.z);
end

fprintf('Tuning over %d test moves, tspan = [0 %.1f] s, overshoot limit %.0f%%\n\n', ...
        numel(cases), t_end, 100*TUNE.max_overshoot);

results = struct();
for d = 1:numel(TUNE.designs)
    design = TUNE.designs{d};
    if strcmp(design, 'bodytilt'), G0 = GB; else, G0 = GT; end
    g0 = [G0.kpx_pos G0.kpu G0.kiu G0.kpz_pos G0.kpw G0.kiw];
    cost = @(g) GainTuneCost(g, design, P, cases, G0, tspan_tune, TUNE.max_overshoot);

    % --- pattern search in log space ---
    u = log(g0);  step = TUNE.step0;
    [J, M0] = cost(g0);  J0 = J;  nev = 1;
    fprintf('== %s ==  start cost %.2f\n', upper(design), J0);
    while step >= TUNE.step_min && nev < TUNE.max_evals
        improved = false;
        for k = 1:numel(u)
            for sgn = [1 -1]
                ut = u;  ut(k) = ut(k) + sgn*step;
                gt = min(max(exp(ut), TUNE.gain_bounds(1)), TUNE.gain_bounds(2));
                Jt = cost(gt);  nev = nev + 1;
                if Jt < J - 1e-3
                    J = Jt;  u = log(gt);  improved = true;
                    fprintf('  eval %3d  cost %7.2f  gains [%s]\n', nev, J, ...
                            sprintf('%.3g ', gt));
                    break;
                end
            end
        end
        if ~improved, step = step/2; end
    end
    g = exp(u);
    [J, M1] = cost(g);
    fprintf('  done: %d sims, cost %.2f -> %.2f\n\n', nev, J0, J);
    results.(design) = struct('g0', g0, 'g', g, 'M0', M0, 'M1', M1, 'J0', J0, 'J', J);
end

%% Report
names = struct('bodytilt', {{'GB', 'BODY TILT'}}, 'thrustvec', {{'GT', 'THRUST VEC'}});
out = {};
for d = 1:numel(TUNE.designs)
    design = TUNE.designs{d};  r = results.(design);  nm = names.(design);
    g = r.g;
    out{end+1} = sprintf('%% ---- %s (tuned %s) ----', nm{2}, datestr(now, 'yyyy-mm-dd'));
    out{end+1} = sprintf('%s.kpx_pos = %.4g;  %s.kpu = %.4g;  %s.kiu = %.4g;', nm{1}, g(1), nm{1}, g(2), nm{1}, g(3));
    out{end+1} = sprintf('%s.kpy_pos = %.4g;  %s.kpv = %.4g;  %s.kiv = %.4g;', nm{1}, g(1), nm{1}, g(2), nm{1}, g(3));
    out{end+1} = sprintf('%s.kpz_pos = %.4g;  %s.kpw = %.4g;  %s.kiw = %.4g;', nm{1}, g(4), nm{1}, g(5), nm{1}, g(6));
    r.M0.design = [nm{2} ' -- BEFORE'];  r.M1.design = [nm{2} ' -- TUNED'];
    PrintTransientTable({r.M0, r.M1});
end
fprintf('\n===== Tuned gains (GB./GT. lines) =====\n');
fprintf('%s\n', out{:});
fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'gains');   % repo figures/
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
fid = fopen(fullfile(fig_dir, 'tuned_gains.txt'), 'w');
fprintf(fid, '%s\n', out{:});  fclose(fid);

%% Write the tuned gains into run_all_designs.m
if TUNE.write_to_run_all
    upd = struct();
    for d = 1:numel(TUNE.designs)
        design = TUNE.designs{d};  r = results.(design);  nm = names.(design);
        if r.J < r.J0 - 1e-3
            g = r.g;
            upd.(nm{1}) = struct('kpx_pos', g(1), 'kpu', g(2), 'kiu', g(3), ...
                                 'kpy_pos', g(1), 'kpv', g(2), 'kiv', g(3), ...
                                 'kpz_pos', g(4), 'kpw', g(5), 'kiw', g(6));
        else
            fprintf('%s: no improvement (cost %.2f) -- keeping the gains in run_all_designs.m\n', ...
                    nm{2}, r.J0);
        end
    end
    if ~isempty(fieldnames(upd))
        fprintf('\n');
        WriteGainsToRunAll(this_dir, upd, ...
            sprintf('tune_gains.m (max overshoot %.0f%%)', 100*TUNE.max_overshoot));
        fprintf('run_all_designs.m now uses these gains -- just run it.\n');
    end
else
    fprintf('\n(TUNE.write_to_run_all = false: run_all_designs.m not changed)\n');
end
