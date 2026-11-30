%GN_INIT  Load cfg, plan the mission and define the workspace variables the Simulink model reads.
%   Run before gncc_uav_toolbox.slx. Works from any folder.

gn_dir = fileparts(mfilename('fullpath'));
addpath(gn_dir, fullfile(fileparts(gn_dir), 'power'), fileparts(gn_dir));

cfg = mission_params();
[searchW, homeAir, entryPoint, lastPoint, mission, plan] = gn_build_mission(cfg);
home = cfg.home;
C = [cfg.kPos; cfg.vNom; cfg.vMax; cfg.landSpeed; cfg.aMax; ...
     cfg.mass; cfg.g; cfg.tiltMax; cfg.wpTol; cfg.homeTol; cfg.arrivalSpeed];

GNControlBus = make_bus({'Roll', 'Pitch', 'YawRate', 'Thrust'});
GNEnvironmentBus = make_bus({'Gravity'});

% Simulink bus of scalar double elements.
function bus = make_bus(names)
    els = cell(1, numel(names));
    for j = 1:numel(names)
        e = Simulink.BusElement;
        e.Name = names{j};
        e.Dimensions = 1;
        e.DataType = 'double';
        els{j} = e;
    end

    bus = Simulink.Bus;
    bus.Elements = [els{:}];
end
