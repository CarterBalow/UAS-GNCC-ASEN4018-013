function w_NED = WindAtTime(params, t)
% WindAtTime - Wind velocity W^E (inertial NED, m/s) at time t.
%
% run_all_designs.m builds params.wind (mean wind + Dryden gusts, sampled
% on a uniform grid by DrydenGusts.m from motorf_robust/). The gusts are
% linearly interpolated here so ode45 can ask for any t. With no
% params.wind field (or an empty one) the air is still and this returns
% zeros, so every script that doesn't set up wind runs exactly as before.
%
% Inputs:
%   params - struct; params.wind.t (Nx1, uniform, s), params.wind.W (Nx3, m/s)
%   t      - time (s); held at the end values outside the grid
% Output:
%   w_NED  - 3x1 wind velocity (m/s), NED

if ~isfield(params, 'wind') || isempty(params.wind)
    w_NED = zeros(3,1);
    return
end

tw = params.wind.t;
W  = params.wind.W;
dt = tw(2) - tw(1);
u  = (t - tw(1))/dt;
k  = floor(u) + 1;
if k < 1
    w_NED = W(1,:).';
elseif k >= numel(tw)
    w_NED = W(end,:).';
else
    a = u - (k - 1);
    w_NED = ((1 - a)*W(k,:) + a*W(k+1,:)).';
end
end
