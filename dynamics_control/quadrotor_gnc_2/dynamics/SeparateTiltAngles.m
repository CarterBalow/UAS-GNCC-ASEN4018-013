function [gam, eta] = SeparateTiltAngles(var, params)
% SeparateTiltAngles - Pull the four rotors' ACTUAL tilt angles out of the
% THRUST VEC (SEPARATE TILT) 47-element state, applying the +/-tilt_max
% mechanical stop. Rotor i's servo block starts at index 24 + 6(i-1):
%   [gam_i; gam_i_dot; gam_i_int; eta_i; eta_i_dot; eta_i_int]
% Works on a single state vector (returns 4x1) or an N x 47 history
% (returns N x 4).
if ~isfield(params, 'tilt_max'), params.tilt_max = deg2rad(30); end
lim = params.tilt_max;
gi = 24 + 6*(0:3);   % gam_i indices
ei = gi + 3;         % eta_i indices
if isvector(var)
    gam = var(gi); gam = gam(:);
    eta = var(ei); eta = eta(:);
else
    gam = var(:, gi);
    eta = var(:, ei);
end
gam = max(min(gam, lim), -lim);
eta = max(min(eta, lim), -lim);
end
