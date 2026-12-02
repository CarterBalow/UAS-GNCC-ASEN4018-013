function PlotEskfInLoop(R, fig_dir, save_png)
% PlotEskfInLoop - Estimation error with +/-3 sigma bounds for one ESKF case
% of main_motorf_robust (R.eskf from the run loop):
%   1) position / velocity error (N, E, D)
%   2) attitude error (body frame) and NEES
%
% Inputs:
%   R        - one element of results (needs R.t, R.eskf)
%   fig_dir  - folder for PNGs
%   save_png - true to save each figure with SaveCurrentFigure

E = R.eskf;  t = R.t;
tag = lower(regexprep(R.name, '[^A-Za-z0-9]+', '_'));
lbl = {'N', 'E', 'D'};

%% 1) Position + velocity error
figure('Name', ['ESKF pos/vel error - ' R.name], 'NumberTitle', 'off');
for i = 1:3
    subplot(3,2,2*i-1); hold on; grid on;
    s = 3*sqrt(E.Pd(:,i));
    plot(t, E.err(:,i), 'b', t, s, 'r--', t, -s, 'r--');
    ylabel(['\delta p_' lbl{i} ' [m]']);
    if i == 1, title(sprintf('Position error (+/-3\\sigma) - %s', upper(E.mode))); end
    subplot(3,2,2*i); hold on; grid on;
    s = 3*sqrt(E.Pd(:,3+i));
    plot(t, E.err(:,3+i), 'b', t, s, 'r--', t, -s, 'r--');
    ylabel(['\delta v_' lbl{i} ' [m/s]']);
    if i == 1, title('Velocity error (+/-3\sigma)'); end
end
subplot(3,2,5); xlabel('t [s]');  subplot(3,2,6); xlabel('t [s]');
if save_png, SaveCurrentFigure(fig_dir, ['eskf_posvel_' tag '.png']); end

%% 2) Attitude error + NEES
figure('Name', ['ESKF attitude error - ' R.name], 'NumberTitle', 'off');
alb = {'roll', 'pitch', 'yaw'};
for i = 1:3
    subplot(4,1,i); hold on; grid on;
    s = rad2deg(3*sqrt(E.Pd(:,6+i)));
    plot(t, rad2deg(E.err(:,6+i)), 'b', t, s, 'r--', t, -s, 'r--');
    ylabel(['\delta\theta_{' alb{i} '} [deg]']);
    if i == 1, title(sprintf('Attitude error, body frame (+/-3\\sigma) - %s', R.name)); end
end
subplot(4,1,4);
semilogy(t, max(E.nees, 1e-3)); hold on; grid on;
plot(t([1 end]), size(E.err,2)*[1 1], 'r--');
ylabel('NEES'); xlabel('t [s]'); legend('NEES', sprintf('ideal (%d)', size(E.err,2)), 'Location', 'best');
if save_png, SaveCurrentFigure(fig_dir, ['eskf_attitude_' tag '.png']); end
end
