function cov = coverage_check(aoi_ne_m, path_ne_m, half_width_m, half_length_m, lane_heading_rad, res_m)
%COVERAGE_CHECK  How well a flown/planned ground track covers the AOI.
%   aoi_ne_m 2xN [N;E] polygon | path_ne_m 2xK ground track (search stage)
%   half_width_m, half_length_m camera footprint half-sizes across and along the lanes
%   lane_heading_rad footprint heading (yaw is held here) | res_m grid resolution (default 0.05 m)
%   cov.pct % of the AOI under the footprint at some track point
%   cov.margin_m how far inside the footprint edge the hardest AOI point gets, i.e. the
%   tracking error tolerated before a gap opens (< 0: gap) | cov.worst_ne_m that point

    if nargin < 6
        res_m = 0.05;
    end

    lo = min(aoi_ne_m, [], 2);
    hi = max(aoi_ne_m, [], 2);
    gN = lo(1):res_m:hi(1);
    gE = lo(2):res_m:hi(2);
    [GN, GE] = ndgrid(gN, gE);
    in = inpolygon(GN, GE, aoi_ne_m(1, :), aoi_ne_m(2, :));
    u = [cos(lane_heading_rad); sin(lane_heading_rad)];     % along the lanes

    % Resample the track to ~res_m spacing; record each cell's deepest footprint depth.
    seg = vecnorm(diff(path_ne_m, 1, 2));
    s = [0, cumsum(seg)];
    [s, iu] = unique(s);
    pth = interp1(s, path_ne_m(:, iu).', 0:res_m:s(end)).';
    D = -inf(size(GN));
    nw = ceil((hypot(half_width_m, half_length_m) + 3*res_m)/res_m);

    for k = 1:size(pth, 2)
        i0 = round((pth(1, k) - lo(1))/res_m) + 1;
        j0 = round((pth(2, k) - lo(2))/res_m) + 1;
        ii = max(1, i0 - nw):min(numel(gN), i0 + nw);
        jj = max(1, j0 - nw):min(numel(gE), j0 + nw);

        if isempty(ii) || isempty(jj)
            continue
        end

        dN = GN(ii, jj) - pth(1, k);
        dE = GE(ii, jj) - pth(2, k);
        along = abs(u(1)*dN + u(2)*dE);
        across = abs(-u(2)*dN + u(1)*dE);
        D(ii, jj) = max(D(ii, jj), min(half_length_m - along, half_width_m - across));
    end

    Din = D(in);
    cov.pct = 100*mean(Din >= 0);
    [cov.margin_m, w] = min(Din);
    pts = [GN(in), GE(in)];
    cov.worst_ne_m = pts(w, :).';
end
