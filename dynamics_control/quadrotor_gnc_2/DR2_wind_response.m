%% DR2_wind_response - Body-tilt stability under a CONSTANT (step) wind.
%%
%% The vehicle starts in trimmed hover holding position at DR.h m AGL. At
%% t = t_step a steady wind of W_step m/s switches on instantly and STAYS
%% on (no turbulence). Drag acts on the air-relative velocity,
%% V_rel^B = V^B - Q_{B/E} W^E, F_aero = -nu V_rel .* |V_rel| at the center
%% of pressure, so the vehicle must find a NEW trim: it leans into the wind
%% (phi, theta settle to a new constant), the rates go back to 0, and the
%% position loop's integrator brings x, y, z back to the hold point.
%%
%% Figure 1 (attitude): phi, theta, psi (left) and p, q, r (right)
%% Figure 2 (position): x, y, z deviation from the hold point
%% Every panel shows
%%   --  trimmed response y_trim (new trim for the angles, 0 for rates and
%%       position errors),  :  +/-DR.band (10%) bound about it,
%%   o   rise-time points,  ^  overshoot point,  |  settling time t_s
%%
%% Definitions (all times from wind onset):
%%   Channel that settles to a NEW value (|y_trim - y0| clearly > 0, e.g.
%%   the lean angles) -- classical step metrics on the change D = y_trim - y0:
%%     bound  = +/- band*|D| about y_trim
%%     t_r    = 10% -> 90% of D
%%     M_p    = max excursion past y_trim (in the direction of D) / |D|
%%   Channel that RETURNS to its pre-wind value (rates, position, yaw):
%%     bound  = +/- band*|peak deviation| about y_trim
%%     t_r    = 10% -> 90% of the first peak
%%     M_p    = largest swing to the other side after the largest peak / that peak
%%   t_s = last exit from the bound;  y_trim = mean of the last DR.trim_win s.
%%
%% Vehicle params come from run_all_designs.m (LoadRunAllSettings); the
%% gains are the ones main_motorf_robust.m flies (LoadMotorfSettings).
%% Edit only the DR2 SETTINGS below.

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

%% ============================ DR2 SETTINGS =============================
DR.W_step  = 3;          % m/s, constant wind speed (switches on at t_step, stays on)
DR.to_deg  = 45;         % deg, heading the wind blows TOWARD (0 = +x, 90 = +y)
                         %   45 -> roll AND pitch; 0 -> pitch only; 90 -> roll only
DR.W_vert  = 0;          % m/s, vertical wind component (NED, + down)
DR.t_step  = 1;          % s, time the wind switches on
DR.tspan   = [0 30];     % s  (long enough for the slowest mode to reach its new trim)
DR.h       = 2;          % m AGL hover altitude (z = -h in NED)
DR.band    = 0.10;       % +/-10% bound about the trimmed response
DR.rise_band = [0.1 0.9]; % rise time 10% -> 90%
DR.trim_win  = 1;        % s, trimmed value = mean of the last trim_win seconds
DR.new_trim_frac = 0.05; % a channel "moves to a new trim" if |y_trim - y0| > this * |peak dev|
% Smallest bound allowed (only matters for a channel that barely moves, e.g. yaw)
DR.floor_ang  = 1e-3;    % deg
DR.floor_rate = 1e-3;    % deg/s
DR.floor_pos  = 1e-4;    % m
DR.max_step   = 0.005;   % s, ode45 MaxStep (resolves the step cleanly)
% --- Attitude step: ONE step command applied to pitch AND roll together (still air) ---
DR.att_step      = true;     % run the attitude step test (own figure + CSV)
DR.att_step_deg  = 5;        % deg, step size (same for pitch and roll)
DR.att_step_t0   = 1;        % s, step time (same for both)
DR.att_step_tspan = [0 6];   % s (the vehicle accelerates while tilted, so keep it short)
%% =======================================================================

S  = LoadRunAllSettings(this_dir);                              % vehicle params
SM = LoadMotorfSettings(fullfile(this_dir, 'motorf_robust'));   % gains: exactly what main_motorf_robust flies
P = S.P;
if isfield(S, 'WIND') && isfield(S.WIND, 'r_cp'), P.r_cp = S.WIND.r_cp;
else, P.r_cp = [0; 0; -0.02]; end

% Step wind on a fine grid (WindAtTime interpolates linearly, so the rise
% takes one 1 ms grid step -- effectively an ideal step), then constant
dtw = 1e-3;
tw  = (DR.tspan(1):dtw:DR.tspan(2) + dtw).';
chi = deg2rad(DR.to_deg);
Wdir = [DR.W_step*cos(chi), DR.W_step*sin(chi), DR.W_vert];
P.wind = struct('t', tw, 'W', double(tw >= DR.t_step) * Wdir);

% Regulation case: hold the starting hover point
R = S.R;
R.x_mode = 'position';  R.x = 0;
R.y_mode = 'position';  R.y = 0;
R.z_mode = 'position';  R.z = -DR.h;
R.psi = 0;
x0 = zeros(12,1);  x0(3) = -DR.h;
ref = MergeFields(R, SM.GB);

%% Simulate (body tilt)
opts = odeset('MaxStep', DR.max_step, 'RelTol', 1e-6, 'AbsTol', 1e-8);
v0 = zeros(23,1);  v0(1:12) = x0;
[t, s] = ode45(@(t, v) ClosedLoopQuadrotorEOM(t, v, P, ref), DR.tspan, v0, opts);

%% Signals: attitude (fig 1) and position deviation from the hold point (fig 2)
r2d = 180/pi;
SIG = struct( ...
  'name',  {'\phi', '\theta', '\psi', 'p', 'q', 'r', 'x - x_{hold}', 'y - y_{hold}', 'z - z_{hold}'}, ...
  'plain', {'phi', 'theta', 'psi', 'p', 'q', 'r', 'x', 'y', 'z'}, ...
  'title', {'Roll Angle', 'Pitch Angle', 'Yaw Angle', 'Roll Rate', 'Pitch Rate', 'Yaw Rate', ...
            'North Position (x)', 'East Position (y)', 'Down Position (z, NED)'}, ...
  'unit',  {'deg', 'deg', 'deg', 'deg/s', 'deg/s', 'deg/s', 'm', 'm', 'm'}, ...
  'col',   {4, 5, 6, 10, 11, 12, 1, 2, 3}, ...
  'scale', {r2d, r2d, r2d, r2d, r2d, r2d, 1, 1, 1}, ...
  'fig',   {1, 1, 1, 1, 1, 1, 2, 2, 2}, ...
  'panel', {1, 3, 5, 2, 4, 6, 1, 2, 3});
floors = [DR.floor_ang*[1 1 1], DR.floor_rate*[1 1 1], DR.floor_pos*[1 1 1]];

base = sprintf('%.1f m/s Constant Wind toward %g deg from t = %.1f s', DR.W_step, DR.to_deg, DR.t_step);
fig_titles = {['DR2 - Body Tilt Attitude Response to ' base], ...
              ['DR2 - Body Tilt Position Response (return to hold point) to ' base]};
fh(1) = figure('Name', 'DR2 Wind - Attitude', 'NumberTitle', 'off', 'Position', [40 40 1450 1150]);
fh(2) = figure('Name', 'DR2 Wind - Position', 'NumberTitle', 'off', 'Position', [70 40 1000 1150]);
rows = cell(numel(SIG), 11);

for j = 1:numel(SIG)
    Sg = SIG(j);
    y  = s(:, Sg.col) * Sg.scale;
    if Sg.fig == 2, y = y - x0(Sg.col); end          % deviation from the hold point
    M  = DisturbanceMetrics(t, y, DR, floors(j));
    figure(fh(Sg.fig));
    if Sg.fig == 1, subplot(3, 2, Sg.panel); else, subplot(3, 1, Sg.panel); end
    PlotChannel(t, y, M, DR, Sg, [], (Sg.fig == 1 && Sg.panel >= 5) || (Sg.fig == 2 && Sg.panel == 3));
    rows(j,:) = {Sg.plain, Sg.unit, M.y0, M.y_trim, M.peak_dev, M.t_peak, M.t_r, M.Mp, M.t_s, ...
                 M.tol, M.in_bound};
end
fig_dir = fullfile(fileparts(fileparts(this_dir)), 'figures', '3_requirement_tests', 'DR2');   % repo figures/
for f = 1:2
    figure(fh(f));
    if exist('sgtitle', 'file'), sgtitle(fig_titles{f}, 'FontSize', 11); end
end
figure(fh(1));  SaveCurrentFigure(fig_dir, 'DR2_wind_response.png');
figure(fh(2));  SaveCurrentFigure(fig_dir, 'DR2_wind_response_position.png');

%% Console + CSV
PrintMetrics(base, 'wind onset', DR.band, rows, fullfile(fig_dir, 'DR2_wind_response_metrics.csv'));
fprintf(['Saved figures/3_requirement_tests/DR2/DR2_wind_response.png, figures/3_requirement_tests/DR2/DR2_wind_response_position.png ' ...
         'and figures/3_requirement_tests/DR2/DR2_wind_response_metrics.csv\n']);

%% ================= Attitude step: pitch and roll together =================
%% Still air, hovering at the hold point. At att_step_t0 the SAME step,
%% att_step_deg, is commanded to pitch and roll at once and held. It
%% replaces the outer x / y loops' commands; yaw and altitude stay closed.
%% theta and phi should rise to the step (classical step metrics, +/-band
%% bound about it); q and p return to 0.
if DR.att_step
    th_cmd = deg2rad(DR.att_step_deg);  t0s = DR.att_step_t0;
    v0 = zeros(23,1);  v0(1:12) = x0;
    [tq, sq] = ode45(@(tt, v) ClosedLoopQuadrotorEOM(tt, v, rmfield(P, 'wind'), ...
                     StepRef(ref, tt, t0s, th_cmd)), DR.att_step_tspan, v0, opts);
    DRp = DR;  DRp.t_step = t0s;
    cmd = DR.att_step_deg * (tq >= t0s);
    % 2x2: angles in the left column, rates in the right; pitch on top, roll below
    LAY = {'theta', 1, true;  'q', 2, false;  'phi', 3, true;  'p', 4, false};
    fh(end+1) = figure('Name', 'DR2 Attitude Step', 'NumberTitle', 'off', 'Position', [100 60 1400 950]);
    rows_p = cell(size(LAY, 1), 11);
    for k = 1:size(LAY, 1)
        jj = find(strcmp({SIG(1:6).plain}, LAY{k,1}));
        Sg = SIG(jj);
        y  = sq(:, Sg.col) * Sg.scale;
        M  = DisturbanceMetrics(tq, y, DRp, floors(jj));
        subplot(2, 2, LAY{k,2});
        c = [];  if LAY{k,3}, c = cmd; end
        PlotChannel(tq, y, M, DRp, Sg, c, LAY{k,2} >= 3);
        rows_p(k,:) = {Sg.plain, Sg.unit, M.y0, M.y_trim, M.peak_dev, M.t_peak, M.t_r, M.Mp, M.t_s, ...
                       M.tol, M.in_bound};
    end
    base_p = sprintf('%.1f deg Step Commanded to Pitch and Roll at t = %.1f s (still air)', DR.att_step_deg, t0s);
    if exist('sgtitle', 'file')
        sgtitle({['DR2 - Body Tilt Attitude Response to a ' base_p], ...
                 sprintf('dotted = \\pm%g%% bound,  \\circ = rise points (10/90%%),  \\Delta = overshoot,  | = settling time', ...
                         100*DR.band)}, 'FontSize', 11);
    end
    SaveCurrentFigure(fig_dir, 'DR2_attitude_step.png');
    fprintf('\n');
    PrintMetrics(base_p, 'the step', DR.band, rows_p, fullfile(fig_dir, 'DR2_attitude_step_metrics.csv'));
    fprintf('Saved figures/3_requirement_tests/DR2/DR2_attitude_step.png and figures/3_requirement_tests/DR2/DR2_attitude_step_metrics.csv\n');
end

%% ============================ local functions ==========================
function M = DisturbanceMetrics(t, y, DR, floor_tol)
% Metrics of one channel's response to the wind step at DR.t_step (times
% in M are from the step unless named *_abs).
t0 = DR.t_step;
i0 = find(t <= t0, 1, 'last');  if isempty(i0), i0 = 1; end
M.y0 = y(i0);
post = t > t0;  tp = t(post);  yp = y(post);
tail = t >= t(end) - DR.trim_win;
M.y_trim = mean(y(tail));                    % trimmed (steady) response in the wind

% Largest deviation from the pre-wind value
[~, ip] = max(abs(yp - M.y0));
M.peak_dev = yp(ip) - M.y0;
M.t_peak   = tp(ip) - t0;

D = M.y_trim - M.y0;                          % change in trim
M.new_trim = abs(D) > DR.new_trim_frac*abs(M.peak_dev) && abs(D) > floor_tol;
if M.new_trim, ref_size = abs(D); else, ref_size = abs(M.peak_dev); M.y_trim = M.y0; end
M.tol = max(DR.band*ref_size, floor_tol);

% Rise time
M.t_r = NaN;  M.t_rise_abs = [NaN NaN];  M.y_rise = [NaN NaN];
if M.new_trim
    d = sign(D)*(yp - M.y0);  dref = abs(D);  kend = numel(d);
else
    i1 = find(abs(yp - M.y0) > floor_tol, 1);
    if isempty(i1)
        d = [];
    else
        d = sign(yp(i1) - M.y0)*(yp - M.y0);  kend = numel(d);
        for k = i1:numel(d) - 1
            if d(k+1) < d(k), kend = k; break; end    % first peak
        end
        dref = d(kend);
    end
end
if ~isempty(d)
    ia = find(d(1:kend) >= DR.rise_band(1)*dref, 1);
    ib = find(d(1:kend) >= DR.rise_band(2)*dref, 1);
    if ~isempty(ia) && ~isempty(ib)
        M.t_r = tp(ib) - tp(ia);
        M.t_rise_abs = tp([ia ib]).';  M.y_rise = yp([ia ib]).';
    end
end

% Overshoot
M.Mp = 0;  M.t_os_abs = tp(ip);  M.y_os = yp(ip);
if abs(M.peak_dev) > floor_tol
    if M.new_trim
        past = sign(D)*(yp - M.y_trim);          % beyond the new trim
        [mx, io] = max(past);
        if mx > 0, M.Mp = 100*mx/abs(D);  M.t_os_abs = tp(io);  M.y_os = yp(io); end
    else
        d1 = yp(ip) - M.y_trim;
        opp = -sign(d1)*(yp - M.y_trim);
        opp(1:ip) = -Inf;                        % only after the largest peak
        [mx, io] = max(opp);
        if isfinite(mx) && mx > 0, M.Mp = 100*mx/abs(d1);  M.t_os_abs = tp(io);  M.y_os = yp(io); end
    end
end

% Settling time into the bound, and whether the run ends inside it
iout = find(abs(yp - M.y_trim) > M.tol, 1, 'last');
if isempty(iout),          M.t_s = 0;
elseif iout >= numel(tp),  M.t_s = NaN;
else,                      M.t_s = tp(iout + 1) - t0;
end
M.in_bound = all(abs(y(tail) - M.y_trim) <= M.tol);
end

function PlotChannel(t, y, M, DR, Sg, cmd, show_xlabel)
% One panel: response, trimmed response, +/-band bound, rise points,
% overshoot marker, step line, settling line, 3-line title.
% cmd (optional, same length as t) = command trace drawn as a red dash.
hold on; grid on;
h1 = plot(t, y, 'Color', [0 0.447 0.741], 'LineWidth', 1.5);
h2 = plot(t, M.y_trim*ones(size(t)), 'k--', 'LineWidth', 1);
h3 = plot(t, M.y_trim + M.tol*ones(size(t)), 'k:', 'LineWidth', 0.9);
plot(t, M.y_trim - M.tol*ones(size(t)), 'k:', 'LineWidth', 0.9);
hs = [h1 h2 h3];
lab = {'response', 'trimmed response', sprintf('\\pm%g%% bound', 100*DR.band)};
if ~isempty(cmd)
    hs(end+1) = plot(t, cmd, 'r--', 'LineWidth', 1.1);
    lab{end+1} = 'command';
end
if ~isnan(M.t_r)
    plot(M.t_rise_abs, M.y_rise, 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 5);
end
if M.Mp > 0
    plot(M.t_os_abs, M.y_os, 'r^', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
    if M.y_os >= M.y_trim, va = 'bottom'; else, va = 'top'; end
    text(M.t_os_abs, M.y_os, sprintf('  M_p = %s', PctStr(M.Mp)), 'Color', 'r', ...
         'FontSize', 8, 'VerticalAlignment', va);
end
% y-limits: data + bound (+ command), padded so markers/labels stay off the title
yy = [y; M.y_trim - M.tol; M.y_trim + M.tol; cmd(:)];
lo = min(yy);  hi = max(yy);
rg = hi - lo;  if rg <= 0, rg = max(abs(hi), 1); end
yl = [lo - 0.12*rg, hi + 0.20*rg];
plot([DR.t_step DR.t_step], yl, 'Color', [0.5 0.5 0.5], 'LineStyle', '-.', 'LineWidth', 1);
if ~isnan(M.t_s)
    plot(DR.t_step + M.t_s*[1 1], yl, 'm-', 'LineWidth', 1.1);
end
ylim(yl);
try, ax = gca; ax.YAxis.Exponent = 0; catch, end   % no 'x10^-3' label over the title
u = Sg.unit;
ylabel(sprintf('%s (%s)', Sg.name, u));
if M.new_trim, kind = sprintf('new trim %.3g %s', M.y_trim, u); else, kind = 'returns to trim'; end
title({['\bf' Sg.title], ...
       sprintf('\\rm%s,  peak %.3g %s', kind, M.peak_dev, u), ...
       sprintf('\\rmt_r = %s,   M_p = %s,   t_s = %s', TrStr(M.t_r), PctStr(M.Mp), TsStr(M.t_s))}, ...
      'FontSize', 8.5);
if show_xlabel, xlabel('Time (s)'); end
if Sg.panel == 1 || ~isempty(cmd)
    legend(hs, lab, 'Location', 'best', 'FontSize', 7);
end
end

function PrintMetrics(case_name, t0_name, band, rows, csv_file)
fprintf('%s\n', case_name);
fprintf(['Times from %s. Bound: +/-%g%% about the trimmed response ' ...
         '(of the change for a new trim, of the peak for a return to trim).\n\n'], t0_name, 100*band);
fprintf('%-6s %-6s %10s %10s %10s %8s %9s %8s %9s %10s %6s\n', 'Signal', 'Unit', 'Before', ...
        'Trim', 'Peak dev', 't_pk', 't_r', 'M_p', 't_s', 'Bound +/-', 'In?');
for j = 1:size(rows, 1)
    fprintf('%-6s %-6s %10.4g %10.4g %10.4g %8.2f %9s %8s %9s %10.3g %6s\n', rows{j,1}, rows{j,2}, ...
            rows{j,3}, rows{j,4}, rows{j,5}, rows{j,6}, TrStr(rows{j,7}), PctStr(rows{j,8}), ...
            TsStr(rows{j,9}), rows{j,10}, YesNo(rows{j,11}));
end
T = cell2table(rows, 'VariableNames', {'Signal', 'Unit', 'ValueBefore', 'TrimmedValue', ...
               'PeakDeviation', 'TimeToPeak_s', 'RiseTime_s', 'Overshoot_pct', ...
               'SettlingTime_s', 'Bound', 'EndsInsideBound'});
d = fileparts(csv_file);  if ~exist(d, 'dir'), mkdir(d); end
writetable(T, csv_file);
end

function r = StepRef(ref, t, t0, ang)
% Attitude step: pitch AND roll commands both 0 before t0 and ang (rad)
% after. They replace the outer x / y loops' commands inside
% ClosedLoopController (theta_ref_override / phi_ref_override).
r = ref;
r.theta_ref_override = ang * (t >= t0);
r.phi_ref_override   = ang * (t >= t0);
end

function s = PctStr(x)
s = sprintf('%.1f%%', x);
end

function s = TsStr(x)
if isnan(x), s = '> t_end'; else, s = sprintf('%.2f s', x); end
end

function s = TrStr(x)
if isnan(x), s = 'n/a'; else, s = sprintf('%.3f s', x); end
end

function s = YesNo(b)
if b, s = 'yes'; else, s = 'NO'; end
end
