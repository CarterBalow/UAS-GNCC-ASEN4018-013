function [GB, GT, name] = LoadGainSet(spec, S, this_dir)
% LoadGainSet - Gains for monte_carlo.m. 'run_all' -> the GB/GT in
% run_all_designs.m; otherwise a text file in the repo's figures/2_control_design/gains/ whose GB./GT. lines
% (as written by design_gains.m / tune_gains.m) override them.
GB = S.GB;  GT = S.GT;  name = spec;
if strcmpi(spec, 'run_all'), return; end
f = fullfile(fileparts(fileparts(this_dir)), 'figures', '2_control_design', 'gains', spec);
if ~exist(f, 'file'), error('LoadGainSet: %s not found (run its script first)', f); end
L = regexp(fileread(f), '\n', 'split');
for k = 1:numel(L)
    if ~isempty(regexp(L{k}, '^\s*G[BT]\.', 'once')), eval(L{k}); end
end
[~, name] = fileparts(spec);
end
