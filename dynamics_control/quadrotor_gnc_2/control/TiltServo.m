function s_dot = TiltServo(s, ang_ref)
% TiltServo - One propeller-tilt servo axis, used by BOTH thrust-
% vectoring designs (2 servos for common tilt, 8 for separate tilt).
%
% Model: normalized (unit-inertia) 2nd-order servo, I-PD control:
%   ang_ddot = -kp*ang - kd*ang_dot - ki*int(ang - ang_ref)
% P and D act on the measured angle, only the integral sees the error, so
%   ang/ang_ref = ki / (s^3 + kd s^2 + kp s + ki)
% has NO zeros -> no overshoot on a step command (a plain PID overshot a
% 30 deg command to ~37 deg in testing).
% Poles at -1/Tg (Tg = 0.1, 0.05, 0.2 s) are ASSUMED placeholders --
% replace with the real tilt mechanism's bandwidth when known.
%
% Input:  s = [ang; ang_dot; ang_int], ang_ref (rad, already saturated)
% Output: s_dot = [ang_dot; ang_ddot; ang - ang_ref]

Tg1 = .1; Tg2 = .05; Tg3 = .2;
g1 = -1/Tg1; g2 = -1/Tg2; g3 = -1/Tg3;
kp_s = (g1*g2 + g1*g3 + g2*g3);
kd_s = -(g1 + g2 + g3);
ki_s = -g1*g2*g3;

ang = s(1); ang_dot = s(2); ang_int = s(3);
ang_ddot = -kp_s*ang - kd_s*ang_dot - ki_s*ang_int;
s_dot = [ang_dot; ang_ddot; ang - ang_ref];
end
