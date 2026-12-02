%% monte_carlo - Robustness check of the gains on RANDOM cases.
%%
%% Everything (vehicle, targets, caps, gains, start state) comes from the
%% SETTINGS block of run_all_designs.m; this file only sets how much to
%% randomize. Each run draws, around those settings:
%%   - target: random horizontal direction, distance = U(MC.dist_frac) x
%%             the run_all horizontal distance; climb = U(MC.dist_frac) x
%%             the run_all climb
%%   - start : roll/pitch U(+/-MC.att_deg), body rates U(+/-MC.rate_dps)
%%   - vehicle: m, I scaled by 1 + U(+/-MC.param_frac); nu, mu by
%%             1 + U(+/-MC.drag_frac). (Plant AND controller see the same
%%             values -- this tests different vehicle builds/payloads, not
%%             model error.)
%% The SAME random cases are used for every design and gain set, so the
%% comparison is fair.
%%
%% Gain sets (MC.gain_sets): 'run_all' = gains in run_all_designs.m, or a
%% text file in figures/ with GB./GT. lines (designed_gains.txt from
%% design_gains.m, tuned_gains.txt from tune_gains.m).
%%
%% Pass = settles AND position overshoot <= MC.max_overshoot (or <=
%% MC.max_overshoot_m in meters) AND no axis speed exceeds its cap by more
%% than MC.max_overshoot.
%% Max horizontal speed is |[vx vy]| -- note the caps are PER AXIS, so a
%% diagonal move can exceed a single-axis cap by up to sqrt(2).
%%
%% Output: summary table (pass rate, overshoot / settling statistics, max
%% speed, max tilt), histograms, and figures/monte_carlo_runs.csv.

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

%% ============================ MC OPTIONS ===============================
MC.N             = 100;          % random cases
MC.seed          = 1;           % fixed seed -> repeatable
MC.designs       = {'bodytilt', 'thrustvec'};
MC.gain_sets     = {'run_all'}; % e.g. {'run_all', 'designed_gains.txt', 'tuned_gains.txt'}
MC.dist_frac     = [0.1 1];     % move size, fraction of the run_all move
MC.att_deg       = 5;           % initial roll/pitch spread (deg)
MC.rate_dps      = 10;          % initial body-rate spread (deg/s)
MC.param_frac    = 0.10;        % mass / inertia spread (+/- fraction)
MC.drag_frac     = 0.50;        % nu / mu spread (+/- fraction)
MC.max_overshoot = 0.10;        % pass/fail spec (position AND velocity)
MC.max_overshoot_m = 0.05;      % ...or position overshoot <= this (m): small moves aren't
                                % failed for a few cm (RFP accuracy is 30 cm)
MC.speed_limit   = 0.5;         % RFP max speed (m/s) -- reported, flagged
MC.show_plots    = true;
%% =======================================================================

S = LoadRunAllSettings(this_dir);
P0 = S.P;  R0 = S.R;  x00 = S.x0(:);
rand('seed', MC.seed);  randn('seed', MC.seed);   % works in MATLAB and Octave
try, rng(MC.seed); catch, end

% ---- draw the random cases once ----
dh = norm([R0.x R0.y] - x00(1:2)');   dz = R0.z - x00(3);
cases = struct('R', {}, 'x0', {}, 'P', {});
for n = 1:MC.N
    f  = MC.dist_frac(1) + diff(MC.dist_frac)*rand;
    fz = MC.dist_frac(1) + diff(MC.dist_frac)*rand;
    th = 2*pi*rand;
    R = R0;
    R.x = x00(1) + f*dh*cos(th);   R.y = x00(2) + f*dh*sin(th);   R.z = x00(3) + fz*dz;
    x0 = x00;
    x0(4:5)   = x00(4:5) + deg2rad(MC.att_deg)*(2*rand(2,1) - 1);
    x0(10:12) = x00(10:12) + deg2rad(MC.rate_dps)*(2*rand(3,1) - 1);
    P = P0;
    P.m  = P0.m  * (1 + MC.param_frac*(2*rand - 1));
    sI   = 1 + MC.param_frac*(2*rand - 1);
    P.Ix = P0.Ix*sI;  P.Iy = P0.Iy*sI;  P.Iz = P0.Iz*sI;  P.I = diag([P.Ix; P.Iy; P.Iz]);
    P.nu = P0.nu * (1 + MC.drag_frac*(2*rand - 1));
    P.mu = P0.mu * (1 + MC.drag_frac*(2*rand - 1));
    cases(n) = struct('R', R, 'x0', x0, 'P', P);
end
caps = [S.GB.u_max S.GB.v_max S.GB.w_max; S.GT.u_max S.GT.v_max S.GT.w_max];
t_end = max(S.tspan(end), 1.5*max(abs([dh dh dz]) ./ min(caps, [], 1)) + 15);

% ---- run ----
rows = {};  summary = {};  allres = struct();
for gs = 1:numel(MC.gain_sets)
    [GB, GT, set_name] = LoadGainSet(MC.gain_sets{gs}, S, this_dir);
    for d = 1:numel(MC.designs)
        design = MC.designs{d};
        if strcmp(design, 'bodytilt'), G = GB; else, G = GT; end
        res = zeros(MC.N, 7);  % [OS_pos OS_vel OS_pos_m ts speed tilt pass]
        fprintf('%-20s %-9s ', set_name, design);
        for n = 1:MC.N
            ref = MergeFields(cases(n).R, G);
            [t, rE, VE, vcmd, info] = SimulateDesign(design, cases(n).P, ref, [0 t_end], cases(n).x0);
            M = TransientMetrics(t, rE, VE, vcmd, ref, design);
            osp = 0; osv = 0; osm = 0; ts = 0; settled = true;
            for k = 1:3
                A = M.axis(k);
                if A.pos.valid
                    osp = max(osp, A.pos.Mp);  osm = max(osm, A.pos.Mp*abs(A.pos.y_ref - A.pos.y0));
                    if A.pos.settled, ts = max(ts, A.pos.t_s); else, settled = false; ts = Inf; end
                end
            end
            % velocity: overshoot ABOVE THE SPEED CAP on each axis (the %
            % of a small move's commanded peak is meaningless when the
            % start is perturbed)
            capk = [ref.u_max ref.v_max ref.w_max];
            osv = max(0, max(max(abs(VE), [], 1) ./ capk) - 1);
            spd = max(sqrt(sum(VE(:,1:2).^2, 2)));
            pass = settled && (osp <= MC.max_overshoot || osm <= MC.max_overshoot_m) && osv <= MC.max_overshoot;
            res(n,:) = [osp osv osm ts spd info.tilt_max_deg pass];
            rows{end+1} = sprintf('%s,%s,%d,%.4f,%.4f,%.4f,%.4f,%.3f,%.4f,%.2f,%d', set_name, design, n, ...
                ref.x, ref.y, ref.z, 100*osp, 100*osv, osm, ts, spd, info.tilt_max_deg, pass);  %#ok<*SAGROW>
            if mod(n, 10) == 0, fprintf('.'); end
        end
        fprintf('\n');
        allres.(Field(set_name, design)) = res;
        tsf = res(isfinite(res(:,4)), 4);
        summary{end+1} = sprintf(['%-20s %-9s | pass %3.0f%% | pos OS mean %5.1f%% p95 %5.1f%% max %5.1f%% (%.3f m) | ' ...
            'over cap max %5.1f%% | ts mean %5.2f p95 %5.2f max %5.2f s | unsettled %d | max speed %.3f m/s%s | max tilt %4.1f deg'], ...
            set_name, design, 100*mean(res(:,7)), 100*mean(res(:,1)), 100*Pct(res(:,1), 95), 100*max(res(:,1)), ...
            max(res(:,3)), 100*max(res(:,2)), mean(tsf), Pct(tsf, 95), max(tsf), sum(~isfinite(res(:,4))), ...
            max(res(:,5)), Flag(max(res(:,5)) > MC.speed_limit*1.001), max(res(:,6)));
    end
end

fprintf('\n=========== MONTE CARLO: %d cases | pass = settled, pos OS <= %.0f%% or <= %.0f cm, axis speed <= cap + %.0f%% ===========\n', ...
        MC.N, 100*MC.max_overshoot, 100*MC.max_overshoot_m, 100*MC.max_overshoot);
fprintf('%s\n', summary{:});

fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'monte_carlo');   % repo figures/
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
fid = fopen(fullfile(fig_dir, 'monte_carlo_runs.csv'), 'w');
fprintf(fid, 'gain_set,design,run,x_ref,y_ref,z_ref,pos_OS_pct,speed_over_cap_pct,pos_OS_m,t_settle_s,max_speed_mps,max_tilt_deg,pass\n');
fprintf(fid, '%s\n', rows{:});  fclose(fid);
fid = fopen(fullfile(fig_dir, 'monte_carlo_summary.txt'), 'w');
fprintf(fid, '%s\n', summary{:});  fclose(fid);

if MC.show_plots
    PlotMonteCarlo(allres, MC);
    SaveCurrentFigure(fig_dir, 'monte_carlo.png');
end
