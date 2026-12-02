function changed = WriteGainsToRunAll(this_dir, updates, source_tag)
% WriteGainsToRunAll - Write new outer-loop gains straight into the
% SETTINGS block of run_all_designs.m, so every main (and anything that
% uses LoadRunAllSettings: monte_carlo, motorf_robust, ...) picks them up.
%
% Only the NUMBER after each "GB.kpu = " / "GT.kiw = " etc. is replaced;
% comments, layout and every other line are left exactly as they are.
% Speed caps (u_max/v_max/w_max) are never touched.
%
% Safety:
%   - each gain must appear exactly once as an assignment in the SETTINGS
%     block, otherwise nothing is written (error)
%   - the old file is copied to _claude_tmp/gain_backups/ first
%   - after writing, the SETTINGS block is re-read with LoadRunAllSettings
%     and every value is checked; on any mismatch the backup is restored
%   - a "% Last gain update: ..." line under the gain-block heading
%     records when and from where the gains came
%
% Inputs:
%   this_dir   - folder containing run_all_designs.m
%   updates    - struct, e.g. updates.GB = struct('kpx_pos', 0.61, 'kpu', 1.2, ...)
%                          updates.GT = struct(...)
%                (only the fields given are changed)
%   source_tag - text for the "Last gain update" line, e.g. 'tune_gains.m'
% Output:
%   changed    - cell array of 'GB.kpu: 1.153 -> 1.2' strings

allowed = {'kpx_pos', 'kpu', 'kiu', 'kpy_pos', 'kpv', 'kiv', 'kpz_pos', 'kpw', 'kiw', ...
           'kp_att', 'kd_att', 'ki_att'};
file = fullfile(this_dir, 'run_all_designs.m');
src  = fileread(file);

% Limit edits to the SETTINGS block
i0 = strfind(src, '= SETTINGS =');
if isempty(i0), error('WriteGainsToRunAll: no SETTINGS block in %s', file); end
i0 = i0(1);
rest = src(i0:end);
i1 = regexp(rest, '\n%% =====', 'once');
if isempty(i1), error('WriteGainsToRunAll: no end of SETTINGS block in %s', file); end
pre = src(1:i0-1);  blk = rest(1:i1-1);  post = rest(i1:end);

changed = {};
sets = fieldnames(updates);
for s = 1:numel(sets)
    G = sets{s};                                   % 'GB' or 'GT'
    if ~any(strcmp(G, {'GB', 'GT'}))
        error('WriteGainsToRunAll: unknown gain set %s (use GB or GT)', G);
    end
    f = fieldnames(updates.(G));
    for k = 1:numel(f)
        name = f{k};
        if ~any(strcmp(name, allowed))
            error('WriteGainsToRunAll: %s.%s is not a tunable gain', G, name);
        end
        val = updates.(G).(name);
        if ~isscalar(val) || ~isfinite(val) || val <= 0
            error('WriteGainsToRunAll: %s.%s = %g is not a positive finite number', G, name, val);
        end
        % "GB.kpu = 1.153;" -- value up to the semicolon, anywhere on a line
        pat = ['(' G '\.' name '\s*=\s*)([^;\n]+)(;)'];
        [tok, starts] = regexp(blk, pat, 'tokens', 'start');
        if numel(starts) ~= 1
            error(['WriteGainsToRunAll: found %d assignments of %s.%s in the SETTINGS ' ...
                   'block (need exactly 1) -- nothing written'], numel(starts), G, name);
        end
        old = strtrim(tok{1}{2});
        new = sprintf('%.4g', val);
        blk = regexprep(blk, pat, ['$1' new '$3'], 'once');
        if ~strcmp(old, new)
            changed{end+1} = sprintf('%s.%s: %s -> %s', G, name, old, new);
        end
    end
end

% "Last gain update" line right under the gain-block heading
stamp = sprintf('%% Last gain update: %s, %s', datestr(now, 'yyyy-mm-dd HH:MM'), source_tag);
if ~isempty(regexp(blk, '% Last gain update:[^\n]*', 'once'))
    blk = regexprep(blk, '% Last gain update:[^\n]*', stamp, 'once');
else
    hdr = regexp(blk, '%% --- Outer-loop gains[^\n]*\n', 'end', 'once');
    if ~isempty(hdr)
        blk = [blk(1:hdr) stamp sprintf('\n') blk(hdr+1:end)];
    end
end

if isempty(changed)
    fprintf('WriteGainsToRunAll: gains already match -- run_all_designs.m not changed\n');
    return
end

% Back up, write, verify
bdir = fullfile(this_dir, '_claude_tmp', 'gain_backups');
if ~exist(bdir, 'dir'), mkdir(bdir); end
bfile = fullfile(bdir, sprintf('run_all_designs_%s.m', datestr(now, 'yyyymmdd_HHMMSS')));
copyfile(file, bfile);

fid = fopen(file, 'w');
if fid < 0, error('WriteGainsToRunAll: cannot write %s', file); end
fwrite(fid, [pre blk post]);
fclose(fid);

ok = true;  msg = '';
try
    S = LoadRunAllSettings(this_dir);
    for s = 1:numel(sets)
        G = sets{s};  f = fieldnames(updates.(G));
        for k = 1:numel(f)
            got  = S.(G).(f{k});
            want = str2double(sprintf('%.4g', updates.(G).(f{k})));
            if abs(got - want) > 1e-12*max(1, abs(want))
                ok = false;  msg = sprintf('%s.%s reads back as %g, expected %g', G, f{k}, got, want);
            end
        end
    end
catch err
    ok = false;  msg = err.message;
end
if ~ok
    copyfile(bfile, file);
    error('WriteGainsToRunAll: check failed (%s) -- run_all_designs.m restored from %s', msg, bfile);
end

fprintf('Updated run_all_designs.m (backup: %s):\n', bfile);
fprintf('  %s\n', changed{:});
rehash;
end
