function PlotPitchRateError(t_bt, q_err_bt, t_tv, q_err_tv, case_title)
% PlotPitchRateError - Plots pitch-rate tracking error (q - q_cmd) over
% time for both closed-loop designs overlaid, so the inner-loop
% disturbance-rejection response can be compared directly.
%
% Inputs:
%   t_bt, q_err_bt - time vector and pitch-rate error (rad/s), body tilt
%   t_tv, q_err_tv - time vector and pitch-rate error (rad/s), thrust vec
%   case_title     - string label for the figure title (optional)

if nargin < 5
    case_title = 'Pitch Rate Tracking Error';
end

figure('Name', case_title, 'NumberTitle', 'off');

plot(t_bt, q_err_bt, 'b', 'LineWidth', 1.5); hold on;
plot(t_tv, q_err_tv, 'r', 'LineWidth', 1.5); hold off;
xlabel('Time (s)'); ylabel('q - q_{cmd} (rad/s)');
title(case_title);
legend('Body Tilt', 'Thrust Vectoring', 'Location', 'best');
grid on;

end
