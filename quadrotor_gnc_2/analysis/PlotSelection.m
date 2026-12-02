function show = PlotSelection(cfg, design_key)
% PlotSelection - Which plots a main script should draw.
%   show.<type> = cfg.<design_key> && cfg.<type>
% Any switch missing from cfg counts as true, so a main run on its own
% (cfg = struct()) draws everything. Switches are set in the PLOT block
% of run_all_designs.m.
%
% design_key: 'bodytilt' | 'thrustvec_common' | 'thrustvec_separate'

types = {'all_states', 'motor_forces', 'tracking_error', 'velocity_tracking', ...
         'yz_response', 'propeller_tilt', 'velocity_error_pitch', ...
         'transient_response', 'attitude_transient', 'transient_table', 'trajectory_3d', 'path_error', 'root_locus'};
design_on = Get(cfg, design_key);
for i = 1:numel(types)
    show.(types{i}) = design_on && Get(cfg, types{i});
end
% 3D animation is OFF unless asked for (it takes real time to play)
show.animate_3d = show.trajectory_3d && isfield(cfg, 'animate_3d') && logical(cfg.animate_3d);
show.animation_speed = 2;
% motor time constant for the root-locus overlay (0 = no-lag locus only)
show.root_locus_tau = 0.04;
if isfield(cfg, 'root_locus_tau'), show.root_locus_tau = cfg.root_locus_tau; end
if isfield(cfg, 'animation_speed'), show.animation_speed = cfg.animation_speed; end
end

function v = Get(cfg, f)
v = ~isfield(cfg, f) || logical(cfg.(f));
end
