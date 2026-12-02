%% ----- Vehicles Parameters
% Shared vehicle definition: common/vehicle_params.m (edit it there, not here)
addpath(fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'common'));
V_ = vehicle_params();
P.g  = V_.g;
P.m  = V_.m;
P.Ix = V_.Ix;
P.Iy = V_.Iy;
P.Iz = V_.Iz;
P.I  = diag([P.Ix; P.Iy; P.Iz]);
P.d  = V_.d;                % arm length (m)
P.km = V_.km;               % motor torque constant
P.nu = V_.nu;               % 1/2*rho*Cd*A
P.mu = V_.mu;               % rotational drag
clear V_
P.tilt_max = deg2rad(30);   % prop tilt limit, both axes (thrust vec only)

%% ----- Gains parameters
% ---- BODY TILT (thrust input) ----
GB.u_max   = .5;        % x speed cap (m/s) -- RFP test limit 0.5 m/s
GB.kpx_pos = 0.635;        % x position -> velocity command gain (1/s)
GB.kpu = 1.153;  GB.kiu = 0.05969; % x velocity-loop PI gains
GB.v_max   = .5;        % y
GB.kpy_pos = 0.635;
GB.kpv = 1.153;  GB.kiv = 0.05969;
GB.w_max   = .5;        % z
GB.kpz_pos = 4.441;
GB.kpw = 9.992;  GB.kiw = 2.064;
