function PrintTransientTable(M_list, fid)
% PrintTransientTable - Print the transient-metric table(s) to the
% command window (fid = 1, default) or an open file.
if nargin < 2, fid = 1; end
if ~iscell(M_list), M_list = {M_list}; end
for i = 1:numel(M_list)
    lines = FormatTransientTable(M_list{i});
    fprintf(fid, '%s\n', lines{:});
    fprintf(fid, '\n');
end
end
