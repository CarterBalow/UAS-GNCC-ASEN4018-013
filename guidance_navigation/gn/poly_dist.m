function d_m = poly_dist(p_ne_m, poly_ne_m)
%POLY_DIST  Shortest distance from point p_ne_m to the boundary of polygon poly_ne_m.

    A = poly_ne_m;
    AB = poly_ne_m(:, [2:end 1]) - A;
    s = max(0, min(1, sum((p_ne_m - A).*AB, 1)./sum(AB.^2, 1)));
    d_m = min(vecnorm(p_ne_m - (A + AB.*s)));
end
