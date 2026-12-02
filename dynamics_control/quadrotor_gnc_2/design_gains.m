%% design_gains - Outer-loop gains by POLE PLACEMENT on a linear model
%% (no nonlinear sims -> runs in seconds), for body tilt and thrust vec.
%%
%% Model per axis: position -> v_cmd -> PI velocity loop -> inner loop G(s)
%%   R/R_ref = kpos Ng(kp s+ki) / (s^3 Dg + s Ng(kp s+ki) + kpos Ng(kp s+ki))
%% where G = Ng/Dg is the inner loop, built from the poles ALREADY in the
%% controller files (read automatically -- change them there):
%%   body tilt  horizontal : attitude PID   (T1,T2,T3 in ClosedLoopController.m)
%%   thrust vec horizontal : prop-tilt servo (Tg1,Tg2,Tg3 in TiltServo.m)
%%   vertical (both)       : thrust, with an assumed motor lag DG.motor_tau
%%
%% Gains are parameterized by the response you want:
%%   kp   = 2 zeta wn          (velocity-loop P)
%%   kpos = wn / (2 zeta)      (position -> velocity command)
%%   ki   = kp wn / beta       (integral: slow, for steady disturbances)
%% (with ki = 0 this is exactly s^2 + 2 zeta wn s + wn^2). A grid search
%% then a local refinement over (zeta, wn, beta) picks the FASTEST 5%
%% settling whose position AND velocity-loop overshoot stay below
%% DG.max_overshoot * DG.margin on the linear model (the margin leaves
%% room for saturation / nonlinear effects -- check with monte_carlo.m).
%%
%% Vehicle mass/inertia/drag do not enter: the inner loops are pole-placed
%% (their gains scale with I), so the outer loop sees G(s) regardless.
%% Speed caps are requirements, not tuned; large moves are rate-limited by
%% them and the linear design governs the approach/braking.
%%
%% Output: paste-ready GB./GT. lines (figures/designed_gains.txt), the
%% predicted linear metrics, and, if DG.write_to_run_all = true, the gains
%% written straight into run_all_designs.m.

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

%% =========================== DESIGN SPECS ==============================
DG.designs        = {'bodytilt', 'thrustvec'};
DG.max_overshoot  = 0.10;    % spec: max overshoot, position AND velocity
DG.margin         = 0.7;     % design to margin*spec on the linear model
DG.min_separation = 2;       % inner-loop bandwidth >= this x velocity-loop kp
DG.motor_tau      = 0.05;    % ASSUMED motor/thrust lag for z (s) -- replace when known
DG.zeta_grid      = 0.5:0.05:1.2;
DG.beta_grid      = [3 5 8 12 20 40];
DG.gain_bounds    = [1e-3 50];
DG.write_to_run_all = false; % true -> overwrite the GB./GT. gains in run_all_designs.m
%% =======================================================================

S = LoadRunAllSettings(this_dir);
band = 0.05;  if isfield(S.R, 'settle_band'), band = S.R.settle_band; end
rise_band = [0.1 0.9];  if isfield(S.R, 'rise_band'), rise_band = S.R.rise_band; end
os_lim = DG.max_overshoot * DG.margin;

out = {};  report = {};
for d = 1:numel(DG.designs)
    design = DG.designs{d};
    T = ReadInnerLoopPoles(this_dir, design);
    g = zeros(1, 6);
    groups = {'horizontal', 'vertical'};
    for a = 1:2
        [Ng, Dg] = InnerLoopTF(design, groups{a}, T, DG.motor_tau);
        w_bw = InnerBandwidth(Ng, Dg);
        wn_max = w_bw / DG.min_separation;          % kp = 2 zeta wn <= w_bw/sep
        wn_grid = logspace(log10(wn_max/200), log10(wn_max), 40);

        % --- grid search ---
        best = struct('J', Inf);
        for z = DG.zeta_grid
            for wn = wn_grid
                if 2*z*wn > w_bw/DG.min_separation, continue; end
                for b = DG.beta_grid
                    [J, gg, Lm] = DesignScore(z, wn, b, Ng, Dg, band, rise_band, os_lim, DG.gain_bounds);
                    if J < best.J, best = struct('J', J, 'x', [z wn b], 'g', gg, 'L', Lm); end
                end
            end
        end
        % --- local refinement (pattern search in log space) ---
        x = log(best.x);  step = log(1.5);
        while step > log(1.01)
            improved = false;
            for k = 1:3
                for sgn = [1 -1]
                    xt = x;  xt(k) = xt(k) + sgn*step;
                    zt = exp(xt);
                    if 2*zt(1)*zt(2) > w_bw/DG.min_separation, continue; end
                    [J, gg, Lm] = DesignScore(zt(1), zt(2), zt(3), Ng, Dg, band, rise_band, os_lim, DG.gain_bounds);
                    if J < best.J - 1e-6
                        best = struct('J', J, 'x', zt, 'g', gg, 'L', Lm);  x = xt;  improved = true;
                    end
                end
            end
            if ~improved, step = step/2; end
        end
        if ~isfinite(best.J) || best.J >= 1e3
            warning('%s %s: no gains met the overshoot spec on the linear model', design, groups{a});
        end
        g(3*a-2:3*a) = best.g;
        L = best.L;
        report{end+1} = sprintf(['%-9s %-10s | zeta %.2f wn %.3f beta %4.1f | kpos %.3g kp %.3g ki %.3g | ' ...
            'pos: Mp %4.1f%% ts %5.2f s | vel: Mp %4.1f%% ts %5.2f s | inner bw %.2f rad/s, sep %.1fx'], ...
            design, groups{a}, best.x(1), best.x(2), best.x(3), best.g, 100*L.pos.Mp, L.pos.t_s, ...
            100*L.vel.Mp, L.vel.t_s, w_bw, w_bw/best.g(2));
    end
    if strcmp(design, 'bodytilt'), p = 'GB'; else, p = 'GT'; end
    out{end+1} = sprintf('%% ---- %s (pole placement %s) ----', upper(design), datestr(now, 'yyyy-mm-dd'));
    out{end+1} = sprintf('%s.kpx_pos = %.4g;  %s.kpu = %.4g;  %s.kiu = %.4g;', p, g(1), p, g(2), p, g(3));
    out{end+1} = sprintf('%s.kpy_pos = %.4g;  %s.kpv = %.4g;  %s.kiv = %.4g;', p, g(1), p, g(2), p, g(3));
    out{end+1} = sprintf('%s.kpz_pos = %.4g;  %s.kpw = %.4g;  %s.kiw = %.4g;', p, g(4), p, g(5), p, g(6));
    G.(p) = g;
end

fprintf('Linear-model design (overshoot target %.1f%% = %.0f%% spec x %.1f margin)\n', ...
        100*os_lim, 100*DG.max_overshoot, DG.margin);
fprintf('%s\n', report{:});
fprintf('\n===== Designed gains =====\n');
fprintf('%s\n', out{:});
fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'gains');   % repo figures/
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end
fid = fopen(fullfile(fig_dir, 'designed_gains.txt'), 'w');
fprintf(fid, '%s\n', report{:});  fprintf(fid, '%s\n', out{:});  fclose(fid);

if DG.write_to_run_all
    f = fullfile(this_dir, 'run_all_designs.m');
    src = fileread(f);
    flds = {'kpx_pos','kpu','kiu','kpy_pos','kpv','kiv','kpz_pos','kpw','kiw'};
    idx  = [1 2 3 1 2 3 4 5 6];
    for pp = fieldnames(G)'
        for k = 1:numel(flds)
            src = regexprep(src, ['(' pp{1} '\.' flds{k} '\s*=\s*)[^;]+;'], ...
                            ['${1}' sprintf('%.4g', G.(pp{1})(idx(k))) ';'], 'once');
        end
    end
    fid = fopen(f, 'w');  fprintf(fid, '%s', src);  fclose(fid);
    fprintf('\nWrote the designed gains into run_all_designs.m\n');
end

