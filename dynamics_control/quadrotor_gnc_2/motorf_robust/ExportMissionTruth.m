function ExportMissionTruth(R, csv_file, rate_hz, still_s)
% ExportMissionTruth - Write one SimulateMission run as the truth file for the
% standalone ESKF analysis (state estimation/Extended_Kalman_filter_quadrotor.m):
%   Time_s, AccelNorth_mps2, AccelEast_mps2, AccelDown_mps2, Roll_deg, Pitch_deg, Yaw_deg
% (same columns as the file the integrated Simulink model's gn_main exports).
%   R        - one results(c) from SimulateMission (uses t, accN, X(:,4:6))
%   csv_file - output path
%   rate_hz  - output rate (default 100 Hz)
%   still_s  - seconds of rest on the ground prepended before takeoff (default 2), which
%              the ESKF script uses to initialize (SET.t_init)
% Acceleration is the true inertial NED acceleration from the EOM (not a numerical
% derivative); attitude is the true 3-2-1 Euler angles, wrapped to [-180, 180) deg.

if nargin < 3 || isempty(rate_hz), rate_hz = 100; end
if nargin < 4 || isempty(still_s), still_s = 2; end
tm  = (0:1/rate_hz:R.t(end)).';                   % mission time
acc = interp1(R.t, R.accN, tm, 'linear');
eul = unwrap(R.X(:, 4:6), [], 1);                 % [phi theta psi], no jumps at +/-pi
eul = interp1(R.t, eul, tm, 'linear');
ns  = round(still_s*rate_hz);                     % still on the ground at the start attitude
acc = [zeros(ns, 3); acc];
eul = [repmat(eul(1, :), ns, 1); eul];
t   = (0:numel(tm) + ns - 1).'/rate_hz;
att = mod(rad2deg(eul) + 180, 360) - 180;

fid = fopen(csv_file, 'w');
if fid < 0, error('ExportMissionTruth: cannot write %s', csv_file); end
fprintf(fid, 'Time_s,AccelNorth_mps2,AccelEast_mps2,AccelDown_mps2,Roll_deg,Pitch_deg,Yaw_deg\n');
fprintf(fid, '%.4f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n', [t, acc, att].');
fclose(fid);
fprintf('Wrote %s (%s, %.1f s at %g Hz)\n', csv_file, R.name, t(end), rate_hz);
end
