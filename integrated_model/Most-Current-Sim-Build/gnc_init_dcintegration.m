% Paths are relative to this file, so it runs from any Current Folder.
gnInitFolder = fileparts(mfilename('fullpath'));
gnRepoRoot = fileparts(fileparts(gnInitFolder));
addpath(gnInitFolder);
addpath(fullfile(gnRepoRoot,'guidance_navigation'), fullfile(gnRepoRoot,'guidance_navigation','gn'));

% Mission, AOI, camera, flight profile and guidance settings: G&N's
% mission_params.m, so this model flies the same mission definition as the
% G&N power sim and the D&C robust mission sim. The mission planner
% (gn_build_mission) is the G&N code in guidance_navigation/gn.
% mission_params also sets cfg.mass and cfg.g from common/vehicle_params.m.
cfg = mission_params();

% Simulink-specific settings for this model
cfg.stopTime = 200;
cfg.lla0 = [40.0,-105.0,1600]; % Arbitrary WGS84 origin, not a survey.
cfg.useGPS = false;
cfg.gpsPosSigma = 0;  % Start zero-noise for coordinate tests.
cfg.gpsVelSigma = 0;

% ---- D&C additions: dynamics from common/vehicle_params.m ----
gnVehicle = vehicle_params();
cfg.Ix = gnVehicle.Ix;  cfg.Iy = gnVehicle.Iy;  cfg.Iz = gnVehicle.Iz;   % kg*m^2
cfg.d  = gnVehicle.d;              % m, arm length
cfg.km = gnVehicle.km;             % m, yaw moment per motor force
cfg.nu = gnVehicle.nu;             % translational drag coeff
cfg.mu = gnVehicle.mu;             % rotational drag coeff
cfg.f_max = gnVehicle.f_max;       % N per motor
clear gnVehicle
% ---- D&C velocity-loop gains: D&C's tuned body-tilt gains (GB block of
% dynamics_control/quadrotor_gnc_2/run_all_designs.m), the same ones the D&C
% robust sim and the G&N power sim fly. The attitude loop inside the
% DCController block still uses its own built-in pole placement.
gnDCDir = fullfile(gnRepoRoot,'dynamics_control','quadrotor_gnc_2');
addpath(fullfile(gnDCDir,'analysis'));
gnDC = LoadRunAllSettings(gnDCDir);
cfg.kpu = gnDC.GB.kpu;  cfg.kiu = gnDC.GB.kiu;   % x velocity PI
cfg.kpv = gnDC.GB.kpv;  cfg.kiv = gnDC.GB.kiv;   % y velocity PI
cfg.kpw = gnDC.GB.kpw;  cfg.kiw = gnDC.GB.kiw;   % z velocity PI
clear gnDCDir gnDC

assert(cfg.altitude>0 && cfg.altitude<=cfg.hMax);
assert(cfg.vNom>0 && cfg.vNom<=cfg.vMax);
assert(cfg.landSpeed>0 && cfg.landSpeed<=cfg.vMax);
assert(all(cfg.aoiSize>0) && cfg.laneSpacing>0);
assert(abs(cfg.navTs/cfg.ctrlTs-round(cfg.navTs/cfg.ctrlTs))<1e-9);

% [searchW,homeAir,entryPoint,lastPoint] = gn_buildSearch(cfg);

% New polygon-compatible boustrophedon mission planner
[searchW,homeAir,entryPoint,lastPoint,mission,plan] = gn_build_mission(cfg);

home = cfg.home;
C = [cfg.kPos;cfg.vNom;cfg.vMax;cfg.landSpeed;cfg.aMax; ...
     cfg.mass;cfg.g;cfg.tiltMax;cfg.wpTol;cfg.homeTol; ...
     cfg.arrivalSpeed; ...
     cfg.Ix;cfg.Iy;cfg.Iz;cfg.d;cfg.km;cfg.nu;cfg.mu;cfg.f_max; ...
     cfg.kpu;cfg.kiu;cfg.kpv;cfg.kiv;cfg.kpw;cfg.kiw];   % C(12:25) = D&C


%% New mission integration checks

assert(isequal(size(C),[25 1]), ...
    'D&C parameter vector must remain 25x1.');

assert(plan.info.status == 0, ...
    'Boustrophedon planner failed.');

assert(size(searchW,2) == 3 && size(searchW,1) >= 2, ...
    'Invalid search waypoint dimensions.');

assert(all(isfinite(searchW(:))), ...
    'Search waypoints contain invalid values.');

assert(all(-searchW(:,3) <= cfg.hMax), ...
    'Search waypoint exceeds altitude limit.');

assert(norm(entryPoint-searchW(1,:).') < 1e-9, ...
    'Search entry point does not match first waypoint.');

assert(norm(lastPoint-searchW(end,:).') < 1e-9, ...
    'Last search point does not match final waypoint.');

fprintf('\nNew mission successfully generated.\n');
fprintf('Search waypoints: %d\n',size(searchW,1));
fprintf('Search length: %.2f m\n',plan.info.path_len_m);
fprintf('Smoothed search duration: %.2f s\n',mission.search.T);



ctrlNames = {'Roll','Pitch','YawRate','Thrust'};
for j=1:4
    ce(j) = Simulink.BusElement;
    ce(j).Name = ctrlNames{j};
    ce(j).Dimensions = 1;
    ce(j).DataType = 'double';
end
GNControlBus = Simulink.Bus;
GNControlBus.Elements = ce;
ge = Simulink.BusElement;
ge.Name='Gravity'; ge.Dimensions=1; ge.DataType='double';
GNEnvironmentBus = Simulink.Bus;
GNEnvironmentBus.Elements = ge;

nativeModel = multirotor;
disp(nativeModel.Configuration);
Rcheck=angle2dcm(pi/2,0,0,'ZYX');
assert(norm(Rcheck*[1;0;0]-[0;-1;0])<1e-9);
disp(table(searchW(:,1),searchW(:,2),-searchW(:,3), 'VariableNames',{'North_m','East_m','Altitude_m'}));

% mission top down plot
% figure;
% plot(searchW(:,2),searchW(:,1),'o-'); hold on;
% rectangle('Position',[cfg.aoiCorner(2),cfg.aoiCorner(1), cfg.aoiSize(2),cfg.aoiSize(1)],'EdgeColor','r');
% plot(home(2),home(1),'ks','MarkerFaceColor','k');
% axis equal; grid on; xlabel('East (m)'); ylabel('North (m)');
% title('Search geometry and home');
