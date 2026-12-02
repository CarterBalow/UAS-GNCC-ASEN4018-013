function o = TrajOpts3D(show, params, state, state_still)
% TrajOpts3D - Options for PlotTrajectory3D from a main script: animation
% switches, and -- when run_all_designs.m turned the wind on -- the wind
% field and the same design's still-air path, so the 3D figure shows the
% vehicle flying in the wind next to where it would have gone.
o = struct('animate', show.animate_3d, 'speed', show.animation_speed);
if isfield(params, 'wind') && ~isempty(params.wind)
    o.wind = params.wind;
    if ~isequal(size(state_still), size(state)) || any(state_still(:) ~= state(:))
        o.still_path = state_still(:,1:3);
    end
end
end
