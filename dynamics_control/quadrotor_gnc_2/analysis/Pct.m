function v = Pct(x, p)
% Pct - p-th percentile without toolboxes (nearest rank)
x = sort(x(:));
if isempty(x), v = NaN; return; end
v = x(max(1, ceil(p/100*numel(x))));
end
