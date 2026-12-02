function PrintPathErrorTable(PEs, csv_file)
% PrintPathErrorTable - One row per design: path error in wind relative
% to that design's still-air path (see PathError.m). Optionally writes the
% same table to csv_file.
%
% Inputs:
%   PEs      - cell array of PathError structs (or a single struct)
%   csv_file - (optional) CSV path

if isstruct(PEs), PEs = {PEs}; end
fprintf('%-24s %9s %9s %9s %9s %9s %10s %10s\n', 'Design', 'max xy e', 'rms xy e', ...
        'max z e', 'rms z e', 'max 3D e', 'max xtrack', 'xtrack 0');
fprintf('%-24s %9s %9s %9s %9s %9s %10s %10s\n', '', '[m]', '[m]', '[m]', '[m]', '[m]', ...
        '[m]', '[m]');
for i = 1:numel(PEs)
    P = PEs{i};
    fprintf('%-24s %9.3f %9.3f %9.3f %9.3f %9.3f %10.3f %10.3f\n', P.name, P.herr_max, ...
            P.herr_rms, P.zerr_max, P.zerr_rms, P.err3_max, P.xtrack_max, P.xtrack_ideal_max);
end
fprintf('(e = wind run minus the same design in still air; xtrack = distance off the\n');
fprintf(' straight start->target line, wind run; xtrack 0 = same, still air)\n');

if nargin > 1 && ~isempty(csv_file)
    d = fileparts(csv_file);
    if ~isempty(d) && ~exist(d, 'dir'), mkdir(d); end
    fid = fopen(csv_file, 'w');
    if fid < 0
        warning('PrintPathErrorTable: could not open %s', csv_file);
        return
    end
    fprintf(fid, 'design,herr_max_m,herr_rms_m,zerr_max_m,zerr_rms_m,err3_max_m,xtrack_max_m,xtrack_still_air_max_m,final_ex_m,final_ey_m,final_ez_m\n');
    for i = 1:numel(PEs)
        P = PEs{i};
        fprintf(fid, '%s,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f,%.5f\n', P.name, ...
                P.herr_max, P.herr_rms, P.zerr_max, P.zerr_rms, P.err3_max, P.xtrack_max, ...
                P.xtrack_ideal_max, P.final_err);
    end
    fclose(fid);
end
end
