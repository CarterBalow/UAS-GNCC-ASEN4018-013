function WriteTransientCSV(M_list, filename)
% WriteTransientCSV - All designs' transient metrics into one CSV
% (one row per design / axis / signal) for spreadsheets or reports.
if ~iscell(M_list), M_list = {M_list}; end
fid = fopen(filename, 'w');
if fid < 0, warning('WriteTransientCSV: could not open %s', filename); return; end
fprintf(fid, ['design,axis,signal,mode,t_rise_s,t_peak_s,overshoot_pct,t_settle_s,' ...
              'zeta_sim,zeta_lin,tau_sim_s,tau_lin_s,max_err_after_settle,settle_band\n']);
for i = 1:numel(M_list)
    M = M_list{i};
    for k = 1:numel(M.axis)
        A = M.axis(k);
        sigs = {'pos', 'vel'};
        for j = 1:2
            s = A.(sigs{j}); an = A.an.(sigs{j});
            if j == 1, e = A.pos_err_max; else, e = A.vel_err_max; end
            if ~s.valid, continue; end
            if s.overdamped, z = '>=1'; elseif isnan(s.zeta), z = 'OS>100%'; else, z = sprintf('%.4f', s.zeta); end
            fprintf(fid, '%s,%s,%s,%s,%.4f,%.4f,%.3f,%.4f,%s,%.4f,%.4f,%.4f,%.5f,%.3f\n', ...
                    M.design, A.name, sigs{j}, A.mode, s.t_r, s.t_p, 100*s.Mp, s.t_s, ...
                    z, an.zeta_min, s.tau, an.tau, e, M.band);
        end
    end
end
fclose(fid);
end
