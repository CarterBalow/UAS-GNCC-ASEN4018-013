function [Fc, Gc] = InnerLoopFeedback(var, P)
% P - vehicle params struct from run_all_designs.m (P.m, P.g, P.Ix, P.Iy)


T1 = .5; %constraint
T2 = .05;
Ix = P.Ix;
Iy = P.Iy;

lambda1 = -1/T1;
lambda2 = -1/T2;

kp_roll = Ix*(-lambda1 * lambda2);
kd_roll = Ix*(lambda1 * lambda2);

kp_pitch = Iy*(-lambda1 * lambda2);
kd_pitch = Iy*(lambda1 * lambda2);
k_yaw = -P.m*P.g*1e-4;





Gc = [kp_roll*var(4) - kd_roll*var(10); kp_pitch*var(5) - kd_pitch*var(11); k_yaw * var(12)];
Fc = [0; 0; P.m*P.g];



end