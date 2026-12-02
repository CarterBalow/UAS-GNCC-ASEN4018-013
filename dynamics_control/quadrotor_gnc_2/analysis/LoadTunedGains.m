function G = LoadTunedGains(root_dir, design)
% LoadTunedGains - The tuned controller gains AND speed caps from run_all_designs.m.
%   root_dir - the quadrotor_gnc 2 folder (holds run_all_designs.m)
%   design   - 'bodytilt'  -> GB.*   (body tilt / thrust input)
%              'thrustvec' -> GT.*   (thrust vec, common AND separate tilt)
% Returns ONLY the gain fields (names starting with 'k': kpx_pos, kpu, kiu,
% ..., kp_att, kd_att, ki_att) and the speed caps (u_max, v_max, w_max),
% so a calling script keeps its own targets. Use as:  ref = MergeFields(ref, LoadTunedGains(dir, 'bodytilt'));
S = LoadRunAllSettings(root_dir);
switch lower(design)
    case 'bodytilt',  src = S.GB;
    case 'thrustvec', src = S.GT;
    otherwise, error('LoadTunedGains: design must be ''bodytilt'' or ''thrustvec''');
end
G = struct();
f = fieldnames(src);
for i = 1:numel(f)
    if strncmp(f{i}, 'k', 1) || any(strcmp(f{i}, {'u_max', 'v_max', 'w_max'}))
        G.(f{i}) = src.(f{i});
    end
end
end
