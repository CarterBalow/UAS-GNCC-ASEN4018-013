function PE = PathError(t, r, t_ref, r_ref, r_start, r_target, modes, params, name)
% PathError - Path-following error in wind, same idea as the perr metrics
% in motorf_robust/main_motorf_robust.m:
%
%   e(t) = r(t) - r_ref(t)
%
% where r_ref(t) is the path the SAME design flies with the SAME targets
% and gains in still air (the "Ideal" case). So e(t) is exactly how far
% the wind/gusts pushed the vehicle off its intended path at each instant.
%
% Also reported: cross-track distance from the straight line start ->
% target (timing-independent "how far off the line"), for both the wind
% run and the still-air run, so you can tell how much of it is the wind
% and how much is the cascade's own per-axis speed caps (dog-leg path).
% Only computed when all three axes are in 'position' mode.
%
% Inputs:
%   t, r         - wind run: Nx1 time (s), Nx3 position [xE yE zE] (m, NED)
%   t_ref, r_ref - still-air run of the same design (any time grid)
%   r_start      - 1x3 start position (m)
%   r_target     - 1x3 target position (m)
%   modes        - 1x3 cell {x_mode, y_mode, z_mode}
%   params       - params struct (for the wind history, via WindAtTime)
%   name         - design name for printing
%
% Output PE (struct):
%   t, e (Nx3), e_h (horizontal |e|), r, r_ref (resampled onto t), wind (Nx3)
%   herr_max, herr_rms, zerr_max, zerr_rms, err3_max   (m)
%   xtrack (Nx1), xtrack_max, xtrack_rms, xtrack_ideal_max   (m, NaN if n/a)
%   final_err (1x3, wind run minus target, position axes only), name

t = t(:);
r_ref_t = zeros(numel(t), 3);
for k = 1:3
    r_ref_t(:,k) = interp1(t_ref(:), r_ref(:,k), t, 'linear', 'extrap');
end
e   = r - r_ref_t;
e_h = sqrt(e(:,1).^2 + e(:,2).^2);

PE.name = name;
PE.t = t;  PE.r = r;  PE.r_ref = r_ref_t;  PE.e = e;  PE.e_h = e_h;
PE.herr_max = max(e_h);
PE.herr_rms = sqrt(mean(e_h.^2));
PE.zerr_max = max(abs(e(:,3)));
PE.zerr_rms = sqrt(mean(e(:,3).^2));
PE.err3_max = max(sqrt(sum(e.^2, 2)));

% Wind history along the run (zeros in still air)
PE.wind = zeros(numel(t), 3);
for i = 1:numel(t)
    PE.wind(i,:) = WindAtTime(params, t(i)).';
end

% Cross-track from the straight start -> target line
all_pos = all(strcmpi(modes, 'position'));
d = r_target(:).' - r_start(:).';
if all_pos && norm(d) > 1e-9
    PE.xtrack       = CrossTrack(r, r_start, d);
    PE.xtrack_max   = max(PE.xtrack);
    PE.xtrack_rms   = sqrt(mean(PE.xtrack.^2));
    PE.xtrack_ideal = CrossTrack(r_ref_t, r_start, d);
    PE.xtrack_ideal_max = max(PE.xtrack_ideal);
else
    PE.xtrack = nan(numel(t), 1);  PE.xtrack_ideal = PE.xtrack;
    PE.xtrack_max = NaN;  PE.xtrack_rms = NaN;  PE.xtrack_ideal_max = NaN;
end

PE.final_err = nan(1, 3);
for k = 1:3
    if strcmpi(modes{k}, 'position')
        PE.final_err(k) = r(end,k) - r_target(k);
    end
end
end

function xt = CrossTrack(r, r0, d)
% Perpendicular distance of each row of r from the line r0 + s*d
dhat  = d/norm(d);
rel   = r - r0(:).';
along = rel*dhat.';
perp  = rel - along*dhat;
xt    = sqrt(sum(perp.^2, 2));
end
