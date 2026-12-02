function S = LoadRunAllSettings(this_dir)
% LoadRunAllSettings - Run ONLY the SETTINGS block of run_all_designs.m
% (between the '= SETTINGS =' line and the next '%% =====' line) and
% return its variables, so tune_gains / design_gains / monte_carlo use
% exactly what run_all_designs uses. Nothing is duplicated.
% Returns S.P, S.R, S.GB, S.GT, S.tspan, S.x0 (and S.PLOT).
src = fileread(fullfile(this_dir, 'run_all_designs.m'));
i0 = strfind(src, '= SETTINGS =');
if isempty(i0), error('LoadRunAllSettings: no SETTINGS block in run_all_designs.m'); end
lines = regexp(src(i0(1):end), '\n', 'split');
block = {};
for k = 2:numel(lines)
    if ~isempty(regexp(lines{k}, '^%% =====', 'once')), break; end
    block{end+1} = lines{k};
end
eval(strjoin(block, sprintf('\n')));
S.P = P;  S.R = R;  S.GB = GB;  S.GT = GT;  S.tspan = tspan;  S.x0 = x0;
if exist('PLOT', 'var'), S.PLOT = PLOT; end
if exist('WIND', 'var'), S.WIND = WIND; end
end
