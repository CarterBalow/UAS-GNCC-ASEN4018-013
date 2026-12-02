function [cfg, area_lo_m] = random_aoi(cfg)
%RANDOM_AOI  Random polygon AOI placed relative to home; sets cfg.aoiPoly.
%   Star-shaped polygon, 4-12 vertices, about cfg.run.random_aoi_size, inside a
%   cfg.run.area_m square test area with home cfg.run.start_dist_m from its boundary.
%   Redrawn until it plans cfg.run.min_lanes lanes. area_lo_m: test-area corner [N; E].

    area_m = cfg.run.area_m;
    while true
        nv = randi([4 12]);
        ang = (0:nv-1)/nv*2*pi + rand(1, nv)*2*pi/nv*0.8;
        r = 0.35 + 0.65*rand(1, nv);
        xy = [r.*cos(ang); r.*sin(ang)];
        xy = xy./(max(xy, [], 2) - min(xy, [], 2)).*cfg.run.random_aoi_size.*(0.9 + 0.2*rand(2, 1));
        xy = xy - min(xy, [], 2);
        poly_m = xy + rand(2, 1).*(area_m - max(xy, [], 2));

        while true
            start_m = area_m*rand(2, 1);
            d_m = poly_dist(start_m, poly_m);

            if d_m >= cfg.run.start_dist_m(1) && d_m <= cfg.run.start_dist_m(2) && ...
                    ~inpolygon(start_m(1), start_m(2), poly_m(1, :), poly_m(2, :))
                break
            end
        end

        ct = cfg;
        ct.aoiPoly = poly_m + cfg.home(1:2) - start_m;
        ct.run.marker = false;
        [~, ~, ~, ~, ~, plan] = gn_build_mission(ct);

        if plan.info.n_lanes >= cfg.run.min_lanes
            break
        end
    end

    cfg.aoiPoly = ct.aoiPoly;
    area_lo_m = cfg.home(1:2) - start_m;
end
