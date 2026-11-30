function marker_ne_m = random_marker(poly_ne_m)
%RANDOM_MARKER  Uniformly random point [N; E] inside a polygon (rejection sampling).

    lo = min(poly_ne_m, [], 2);
    hi = max(poly_ne_m, [], 2);

    while true
        marker_ne_m = lo + rand(2, 1).*(hi - lo);
        if inpolygon(marker_ne_m(1), marker_ne_m(2), poly_ne_m(1, :), poly_ne_m(2, :))
            return
        end
    end
end
