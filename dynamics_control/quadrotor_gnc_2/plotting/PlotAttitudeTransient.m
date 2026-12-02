function PlotAttitudeTransient(t, eul, rates, eul_ref, case_title, band)
% PlotAttitudeTransient - Transient response of the Euler angles (left)
% and body angular rates (right), with metrics labeled on each panel:
%   --  reference (commanded attitude; 0 for the rates)
%   ^   peak |error| from the reference, labeled with its value
%   :   settling band (+/- band * peak |error|),  |  settling time t_s
% Numbers in each title: peak |e|, t_peak, t_s, RMS error.
%
% Inputs:
%   t          - Nx1 time (s)
%   eul        - Nx3 Euler angles [phi theta psi] (rad)
%   rates      - Nx3 body rates [p q r] (rad/s)
%   eul_ref    - Nx3 commanded angles [phi_ref theta_ref psi_ref] (rad)
%                (thrust-vec designs: level hold, so [0 0 psi_ref])
%   case_title - figure title (optional)
%   band       - settling band as a fraction of peak |error| (default 0.05)

if nargin < 5 || isempty(case_title), case_title = 'Attitude Transient Response'; end
if nargin < 6 || isempty(band), band = 0.05; end
if size(eul_ref, 1) == 1, eul_ref = repmat(eul_ref, numel(t), 1); end

r2d = 180/pi;
ang_names  = {'\phi', '\theta', '\psi'};
ang_labels = {'Roll', 'Pitch', 'Yaw'};
rate_names = {'p', 'q', 'r'};
bp = round(100*band);

figure('Name', case_title, 'NumberTitle', 'off', 'Position', [60 60 1300 900]);
for k = 1:3
    % ---------------- angle ----------------
    subplot(3, 2, 2*k - 1);
    y  = eul(:,k)*r2d;
    yr = eul_ref(:,k)*r2d;
    if k == 3   % wrap yaw error to +/-180 deg
        e = mod(y - yr + 180, 360) - 180;
    else
        e = y - yr;
    end
    [h, mtxt] = Panel(t, y, yr, e, 'deg', bp, band);
    legend(h, {ang_names{k}, [ang_names{k} '_{ref}'], sprintf('\\pm%d%% band', bp)}, ...
           'Location', 'best', 'FontSize', 7);
    ylabel(sprintf('%s (deg)', ang_names{k}));
    title({sprintf('%s Angle', ang_labels{k}), mtxt}, 'FontSize', 9); grid on;
    if k == 3, xlabel('Time (s)'); end

    % ---------------- rate ----------------
    subplot(3, 2, 2*k);
    w = rates(:,k)*r2d;
    [h, mtxt] = Panel(t, w, zeros(size(t)), w, 'deg/s', bp, band);
    legend(h, {rate_names{k}, 'ref = 0', sprintf('\\pm%d%% band', bp)}, ...
           'Location', 'best', 'FontSize', 7);
    ylabel(sprintf('%s (deg/s)', rate_names{k}));
    title({sprintf('%s Rate', ang_labels{k}), mtxt}, 'FontSize', 9); grid on;
    if k == 3, xlabel('Time (s)'); end
end
if exist('sgtitle', 'file'), sgtitle(case_title); end
end

function [h, mtxt] = Panel(t, y, yr, e, unit, bp, band)
% Signal, reference, settling band about the reference, peak marker and
% settling-time line. Settling: last time |e| leaves band*max|e|.
h(1) = plot(t, y,  'b',   'LineWidth', 1.5); hold on;
h(2) = plot(t, yr, 'k--', 'LineWidth', 1.1);

ae = abs(e);
[emax, ip] = max(ae);
if emax < 1e-9
    h(3) = plot(nan, nan, 'k:');
    mtxt = 'no excursion';
    return
end
tol = band*emax;
h(3) = plot(t, yr + tol, 'k:', 'LineWidth', 0.8);
plot(t, yr - tol, 'k:', 'LineWidth', 0.8);

plot(t(ip), y(ip), 'r^', 'MarkerFaceColor', 'r', 'MarkerSize', 6);
text(t(ip), y(ip), sprintf('  %.3g %s', e(ip), unit), 'FontSize', 7, ...
     'VerticalAlignment', 'bottom', 'Color', 'r');

iout = find(ae > tol, 1, 'last');
if isempty(iout) || iout >= numel(t)
    ts = NaN;   % never settles inside the window
else
    ts = t(iout + 1);
    xline_compat(ts);
end
erms = sqrt(trapz(t, e.^2) / max(t(end) - t(1), eps));

if isnan(ts), tstxt = 't_s > t_{end}'; else, tstxt = sprintf('t_s = %.2f s', ts); end
mtxt = sprintf('|e|_{max} = %.3g %s @ %.2f s,  %s (%d%%),  e_{RMS} = %.3g %s', ...
               emax, unit, t(ip), tstxt, bp, erms, unit);
end

function xline_compat(x)
yl = ylim;
plot([x x], yl, 'm-', 'LineWidth', 1.0);
ylim(yl);
end
