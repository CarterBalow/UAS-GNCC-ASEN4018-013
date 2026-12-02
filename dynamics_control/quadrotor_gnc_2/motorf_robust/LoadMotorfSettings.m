function S = LoadMotorfSettings(this_dir)
% LoadMotorfSettings - Run ONLY the SETTINGS block of main_motorf_robust.m
% and return its variables (P, GB, AERO, W, NS, EK, CASES, SIM, ...), so
% tune_gains_robust.m flies exactly the same vehicle, motors, drag, wind
% and noise as main_motorf_robust. Nothing is duplicated.
%   this_dir - the motorf_robust folder
root_dir = fileparts(this_dir); %#ok<NASGU>  (used inside the block)
src = fileread(fullfile(this_dir, 'main_motorf_robust.m'));
i0 = strfind(src, '= SETTINGS =');
if isempty(i0), error('LoadMotorfSettings: no SETTINGS block in main_motorf_robust.m'); end
lines = regexp(src(i0(1):end), '\n', 'split');
block = {};
for k = 2:numel(lines)
    if ~isempty(regexp(lines{k}, '^%% =====', 'once')), break; end
    block{end+1} = lines{k}; %#ok<AGROW>
end
eval(strjoin(block, sprintf('\n')));
vars = {'P', 'GB', 'AERO', 'W', 'NS', 'EK', 'CASES', 'SIM'};
for k = 1:numel(vars)
    if exist(vars{k}, 'var'), S.(vars{k}) = eval(vars{k}); end
end
end
