function out = MergeFields(base, add)
% MergeFields - copy every field of struct add into struct base (add wins).
% Used by run_all_designs to combine shared targets with per-design gains.
out = base;
f = fieldnames(add);
for i = 1:numel(f)
    out.(f{i}) = add.(f{i});
end
end
