function poly_out = buffer_aoi(poly_ne_m, buffer_m, lane_heading_rad)
%BUFFER_AOI  Grow the AOI so the search covers its border with tracking error.
%   poly_ne_m 2xN [N;E] m simple polygon | buffer_m >= 0 (0 returns the input)
%   No heading: grow by buffer_m in every direction, with square (mitered) corners.
%   lane_heading_rad (from North toward East): grow only across the lanes, by sweeping
%   the AOI buffer_m to each side. Lane ends are left to the lane overrun.

    if buffer_m <= 0
        poly_out = poly_ne_m;
        return
    end

    ps = polyshape(poly_ne_m(1, :), poly_ne_m(2, :), 'Simplify', true);
    if nargin < 3
        pb = polybuffer(ps, buffer_m, 'JointType', 'miter', 'MiterLimit', 2);
    else
        c = buffer_m*[-sin(lane_heading_rad); cos(lane_heading_rad)];    % across the lanes
        pb = union(translate(ps, c.'), translate(ps, -c.'));
        V = ps.Vertices.';

        for i = 1:size(V, 2)
            a = V(:, i);
            b = V(:, mod(i, size(V, 2)) + 1);

            if abs(det([b - a, c])) > 1e-9                   % edge along c sweeps no area
                q = [a + c, b + c, b - c, a - c];
                pb = union(pb, polyshape(q(1, :), q(2, :), 'Simplify', true));
            end
        end

        pb = rmholes(pb);
    end

    if pb.NumRegions ~= 1 || pb.NumHoles ~= 0
        error('buffer_aoi:shape', 'Buffered AOI is not a single simple polygon');
    end

    poly_out = pb.Vertices.';
end
