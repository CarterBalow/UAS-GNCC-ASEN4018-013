function pc = plot_colors(case_names)
%PLOT_COLORS  Shared slide palette for the power / long-flight figures.
%   pc.case    Nx3 line colors for the given case names (same case = same color in every plot)
%   pc.stage   5x3 shading colors for takeoff, transit, search, return, landing
%   pc.alpha   stage shading transparency
%   pc.motor   4x3 per-motor colors (distinct from the case colors)

    hex = @(h) sscanf(h(2:end), '%2x%2x%2x', [1 3])/255;
    ideal = hex('#2a78d6');   % blue
    wind  = hex('#1baf7a');   % aqua
    gps   = hex('#eb6834');   % orange
    rtk   = hex('#6250d6');   % violet

    if nargin < 1
        case_names = {};
    end

    case_names = cellstr(case_names);
    pc.case = repmat(hex('#52514e'), numel(case_names), 1);   % gray for anything unknown

    for k = 1:numel(case_names)
        n = case_names{k};
        if contains(n, 'RTK')
            pc.case(k, :) = rtk;
        elseif contains(n, 'GPS')
            pc.case(k, :) = gps;
        elseif contains(n, 'Wind')
            pc.case(k, :) = wind;
        elseif contains(n, 'Ideal')
            pc.case(k, :) = ideal;
        end
    end

    pc.stage = [hex('#8c8c8c');      % takeoff
                hex('#c98500');      % transit (amber)
                hex('#2a78d6');      % search
                hex('#e87ba4');      % return
                hex('#52514e')];     % landing
    pc.alpha = 0.10;
    pc.motor = [hex('#0b0b0b'); hex('#8c8c8c'); hex('#e34948'); hex('#008300')];
end
