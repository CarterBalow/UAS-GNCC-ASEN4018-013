function M = TransientMetrics(t, rE, VE, vcmd, ref, design_name)
% TransientMetrics - Position and velocity transient metrics for x, y, z
% of one simulated run, plus the analytic zeta/tau from the gains in ref.
% Everything is recomputed from the inputs each run.
%
% Settings read from ref (defaults if missing):
%   ref.settle_band  - settling band fraction        (0.05 -> 5%)
%   ref.rise_band    - rise-time fractions [lo hi]   ([0.1 0.9])
%
% Position (axis in 'position' mode): step from rE(1) to ref.<axis>.
% Velocity:
%   'position' mode -> pulse: rises to the commanded cruise velocity
%                      (largest |v_cmd| in the run, i.e. the cap if it
%                      saturates), settles back to the final v_cmd (0)
%   'velocity' mode -> step from VE(1) to the commanded velocity
% Max error = largest |error| AFTER that signal's 5% settling time:
%   position: |r_E - r_ref|,   velocity: |r_E_dot - v_cmd|
%
% Output M: M.design, M.band, M.axis(k) with fields
%   name, mode, pos (StepMetrics), vel (StepMetrics),
%   pos_err_max, vel_err_max, an (CascadeAnalyticPoles)

if nargin < 6, design_name = ''; end
band = 0.05;        if isfield(ref, 'settle_band'), band = ref.settle_band; end
rise_band = [0.1 0.9]; if isfield(ref, 'rise_band'), rise_band = ref.rise_band; end

names  = 'xyz';
modes  = {ref.x_mode, ref.y_mode, ref.z_mode};
gains  = [ref.kpx_pos, ref.kpu, ref.kiu;
          ref.kpy_pos, ref.kpv, ref.kiv;
          ref.kpz_pos, ref.kpw, ref.kiw];

M.design = design_name;
M.band = band;
M.rise_band = rise_band;
for k = 1:3
    A.name = names(k);
    A.mode = lower(modes{k});
    A.an   = CascadeAnalyticPoles(gains(k,1), gains(k,2), gains(k,3));
    verr   = VE(:,k) - vcmd(:,k);

    if strcmp(A.mode, 'position')
        r_ref = ref.(names(k));
        A.pos = StepMetrics(t, rE(:,k), rE(1,k), r_ref, r_ref, band, rise_band);
        [~, ipk] = max(abs(vcmd(:,k)));
        A.vel = StepMetrics(t, VE(:,k), VE(1,k), vcmd(ipk,k), vcmd(end,k), band, rise_band);
        if ~A.pos.valid
            % axis held in place (no position step): its velocity is only
            % coupling noise, so overshoot vs. a ~0 command is meaningless
            A.vel = StepMetrics(t, VE(:,k), 0, 0, 0, band, rise_band);
        end
        A.pos_err_max = MaxAfter(t, rE(:,k) - r_ref, A.pos);
    else
        A.pos = StepMetrics(t, rE(:,k), 0, 0, 0, band, rise_band);   % invalid by design
        A.vel = StepMetrics(t, VE(:,k), VE(1,k), vcmd(end,k), vcmd(end,k), band, rise_band);
        A.pos_err_max = NaN;
    end
    A.vel_err_max = MaxAfter(t, verr, A.vel);
    M.axis(k) = A;
end
end

function e = MaxAfter(t, err, s)
if s.valid && s.settled
    e = max(abs(err(t >= s.t_s)));
else
    e = NaN;
end
end
