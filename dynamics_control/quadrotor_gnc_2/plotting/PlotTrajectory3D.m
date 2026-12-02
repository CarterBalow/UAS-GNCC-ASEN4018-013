function PlotTrajectory3D(t, state, params, ref, case_title, opts)
% PlotTrajectory3D - 3D view of the quadrotor's flight: path, start,
% target, ground track, and the vehicle drawn (X-frame arms + rotors) at
% its true attitude at several snapshots. Optionally animates the flight.
%
% Display frame: East-North-Up so altitude points UP on screen
%   X = yE (East),  Y = xE (North),  Z = -zE (altitude)
% The body is drawn from Q_{E/B} (3-2-1 Euler), so roll/pitch/yaw are real.
% Motor layout matches QuadrotorEOM / ComputeMotorForces:
%   motor 1 (+d/sqrt2, +d/sqrt2), 2 (-,+), 3 (-,-), 4 (+,-)  in body x/y.
% The two FRONT arms (motors 1, 4) are drawn red so heading is visible.
%
% Inputs:
%   t, state   - sim output (uses state(:,1:6))
%   params     - uses params.d (arm length)
%   ref        - targets (ref.x/y/z used for any axis in 'position' mode)
%   case_title - figure title
%   opts (optional struct):
%     .snapshots  - number of vehicle snapshots, spaced along the path (8)
%     .body_scale - draw scale for the vehicle; 'auto' (default) enlarges
%                   it to ~6% of the flight span (never smaller than true size)
%     .animate    - true -> also play an animation in a second figure (false)
%     .speed      - animation speed, x real time (2)
%     .fps        - animation frame rate (30)
%     .video_file - '' (default) or a path ending .mp4/.avi to record
%                   the animation (MATLAB VideoWriter)
%     .view_az    - camera azimuth (deg); 'auto' (default) looks across the
%                   horizontal direction of travel, 30 deg off square
%     .wind       - (optional) params.wind struct (fields t, W [Nx3 NED]):
%                   draws the mean-wind field as arrows and the local wind
%                   (mean + gust) at each vehicle snapshot
%     .still_path - (optional) Nx3 NED path of the same design in still
%                   air, drawn dashed for comparison

if nargin < 5 || isempty(case_title), case_title = 'Quadrotor Trajectory'; end
if nargin < 6, opts = struct(); end
opts = Default(opts, 'snapshots', 8);
opts = Default(opts, 'body_scale', 'auto');
opts = Default(opts, 'animate', false);
opts = Default(opts, 'speed', 2);
opts = Default(opts, 'fps', 30);
opts = Default(opts, 'video_file', '');
opts = Default(opts, 'view_az', 'auto');
opts = Default(opts, 'wind', []);
opts = Default(opts, 'still_path', []);

t = t(:);
P = ToENU(state(:,1:3));                       % N x 3, display frame
span = max(max(P,[],1) - min(P,[],1));  span = max(span, 4*params.d);
if ischar(opts.body_scale)
    sc = max(1, 0.06*span / params.d);
else
    sc = opts.body_scale;
end
[arms, rotor] = BodyGeometry(params.d * sc);

% ---------------- static figure ----------------
figure('Name', case_title, 'NumberTitle', 'off', 'Position', [80 80 1000 760]);
hold on; grid on; axis equal; view(AutoView(P, opts), 25);
zg = min(0, min(P(:,3)));                       % ground level for the track
plot3(P(:,1), P(:,2), zg*ones(size(P,1),1), '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 1);
hw = [];  hg = [];  hq = [];
if ~isempty(opts.still_path)
    Ps = ToENU(opts.still_path);
    hq = plot3(Ps(:,1), Ps(:,2), Ps(:,3), '--', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.3);
end
hp = plot3(P(:,1), P(:,2), P(:,3), 'b-', 'LineWidth', 1.6);
hs = plot3(P(1,1), P(1,2), P(1,3), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 9);
tgt = TargetENU(ref, state);
ht = plot3(tgt(1), tgt(2), tgt(3), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 14);

% snapshots evenly spaced ALONG THE PATH (evenly in time they pile up at
% the hover point), always including the start and the final state
ns = max(2, opts.snapshots);
sarc = [0; cumsum(sqrt(sum(diff(P).^2, 2)))];
if sarc(end) < 1e-6
    idx = round(linspace(1, numel(t), ns));
else
    idx = zeros(1, ns);
    for j = 1:ns
        [~, idx(j)] = min(abs(sarc - (j-1)/(ns-1)*sarc(end)));
    end
    idx(end) = numel(t);
    idx = unique(idx);
end
% wind: mean-wind arrow field + the local wind at each snapshot
if ~isempty(opts.wind)
    [hw, hg] = DrawWind(opts.wind, t, P, idx, span, zg);
end
for k = idx
    DrawBody(state(k,:), arms, rotor);
    text(P(k,1), P(k,2), P(k,3) + 0.06*span, sprintf('%.1fs', t(k)), ...
         'FontSize', 8, 'HorizontalAlignment', 'center');
end
pad = 0.15*span;
lo = min([P; tgt],[],1) - pad;  hi = max([P; tgt],[],1) + pad;  lo(3) = zg;
axis([lo(1) hi(1) lo(2) hi(2) lo(3) hi(3)]);
xlabel('East  y_E (m)'); ylabel('North  x_E (m)'); zlabel('Altitude  -z_E (m)');
hl = [hp hs ht];  ll = {'path', 'start', 'target'};
if ~isempty(hq), hl = [hl hq];  ll = [ll, {'path in still air'}]; end
if ~isempty(hw), hl = [hl hw];  ll = [ll, {'mean wind'}]; end
if ~isempty(hg), hl = [hl hg];  ll = [ll, {'local wind (mean + gust)'}]; end
legend(hl, ll, 'Location', 'northeast');
sub = {};
if sc > 1.01, sub{end+1} = sprintf('vehicle drawn %.1fx true size', sc); end
if ~isempty(opts.wind)
    Wm = mean(opts.wind.W, 1);
    sub{end+1} = sprintf('mean wind %.1f m/s toward %.0f deg (N = 0, E = 90)', ...
                         norm(Wm(1:2)), mod(atan2(Wm(2), Wm(1))*180/pi, 360));
end
if isempty(sub), title(case_title); else, title([{case_title}, {strjoin(sub, ',  ')}]); end

% ---------------- animation ----------------
if opts.animate
    Animate(t, state, P, tgt, arms, rotor, span, opts, case_title);
end
end

% ========================================================================
function Animate(t, state, P, tgt, arms, rotor, span, opts, case_title)
fig = figure('Name', [case_title ' - animation'], 'NumberTitle', 'off', ...
             'Position', [120 60 1000 760]);
hold on; grid on; axis equal; view(AutoView(P, opts), 25);
pad = 0.15*span;
lo = min([P; tgt],[],1) - pad;  hi = max([P; tgt],[],1) + pad;
lo(3) = min(min(P(:,3)), 0);
axis([lo(1) hi(1) lo(2) hi(2) lo(3) hi(3)]);
xlabel('East  y_E (m)'); ylabel('North  x_E (m)'); zlabel('Altitude  -z_E (m)');
plot3(tgt(1), tgt(2), tgt(3), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 14);
plot3(P(1,1), P(1,2), P(1,3), 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 9);
trail = plot3(P(1,1), P(1,2), P(1,3), 'b-', 'LineWidth', 1.6);
ttl = title(sprintf('%s   t = %.2f s', case_title, t(1)));

vw = [];
if ~isempty(opts.video_file)
    try
        vw = VideoWriter(opts.video_file);  vw.FrameRate = opts.fps;  open(vw);
    catch
        warning('PlotTrajectory3D: VideoWriter unavailable -- not recording');  vw = [];
    end
end

tf = t(1):(opts.speed/opts.fps):t(end);
X  = interp1(t, state(:,1:6), tf);
hb = [];
for k = 1:numel(tf)
    if ~ishandle(fig), break; end              % window closed -> stop
    delete(hb);
    hb = DrawBody(X(k,:), arms, rotor);
    n = find(t <= tf(k), 1, 'last');
    set(trail, 'XData', P(1:n,1), 'YData', P(1:n,2), 'ZData', P(1:n,3));
    set(ttl, 'String', sprintf('%s   t = %.2f s', case_title, tf(k)));
    drawnow;
    if ~isempty(vw), writeVideo(vw, getframe(fig)); else, pause(1/opts.fps); end
end
if ~isempty(vw), close(vw); end
end

function [hw, hg] = DrawWind(wind, t, P, idx, span, zg)
% Mean-wind arrow field over the flight volume, plus the local wind
% (mean + gust) interpolated at each snapshot time, drawn at the vehicle.
% Arrow length: span/8 per (mean wind speed), same scale for both sets.
W_ENU = [wind.W(:,2), wind.W(:,1), -wind.W(:,3)];
Wm = mean(W_ENU, 1);
spd = max(norm(Wm), 0.1);
k_len = (span/8)/spd;                           % m of arrow per m/s
lo = min(P, [], 1);  hi = max(P, [], 1);
pad = 0.1*span;
ge = linspace(lo(1) - pad, hi(1) + pad, 5);
gn = linspace(lo(2) - pad, hi(2) + pad, 5);
gz = unique([zg + 0.35*(hi(3) - zg), hi(3)]);
[GE, GN, GZ] = meshgrid(ge, gn, gz);
U = Wm(1)*k_len*ones(size(GE));  V = Wm(2)*k_len*ones(size(GE));  Z = Wm(3)*k_len*ones(size(GE));
hw = Arrows3([GE(:), GN(:), GZ(:)], [U(:), V(:), Z(:)], [0.35 0.75 0.95], 1);
% local wind at the snapshots (shows the gusts)
Wl = zeros(numel(idx), 3);
for j = 1:numel(idx)
    for c = 1:3
        Wl(j,c) = interp1(wind.t, W_ENU(:,c), t(idx(j)), 'linear', 'extrap');
    end
end
Pk = P(idx,:);
% arrow ends at the vehicle: "this is the air hitting it right now"
hg = Arrows3(Pk - Wl*k_len, Wl*k_len, [0.95 0.5 0.1], 2);
end

function h = Arrows3(P0, D, col, lw)
% Arrows from rows of P0 along rows of D, as ONE line object (NaN-separated)
% with a two-stroke arrowhead -- works the same in MATLAB and Octave.
X = [];  Y = [];  Z = [];
for i = 1:size(P0, 1)
    p0 = P0(i,:);  d = D(i,:);  L = norm(d);
    if L < 1e-9, continue; end
    p1 = p0 + d;  u = d/L;
    sd = cross(u, [0 0 1]);
    if norm(sd) < 1e-6, sd = cross(u, [1 0 0]); end
    sd = sd/norm(sd);
    hl = 0.25*L;
    a1 = p1 - hl*u + 0.5*hl*sd;  a2 = p1 - hl*u - 0.5*hl*sd;
    X = [X, p0(1), p1(1), NaN, a1(1), p1(1), a2(1), NaN];
    Y = [Y, p0(2), p1(2), NaN, a1(2), p1(2), a2(2), NaN];
    Z = [Z, p0(3), p1(3), NaN, a1(3), p1(3), a2(3), NaN];
end
h = plot3(X, Y, Z, '-', 'Color', col, 'LineWidth', lw);
end

function az = AutoView(P, opts)
% camera azimuth looking across the horizontal travel direction
if ~ischar(opts.view_az), az = opts.view_az; return; end
dE = P(end,1) - P(1,1);  dN = P(end,2) - P(1,2);
if hypot(dE, dN) < 1e-3
    az = -37.5;                               % (nearly) vertical move
else
    az = atan2(dN, dE)*180/pi - 30;           % MATLAB az 0 = looking along +y
end
end

function h = DrawBody(s, arms, rotor)
% draw the X-frame at state s (row: xE yE zE phi theta psi); returns handles
r = s(1:3)';  Q = Q_EB(s(4), s(5), s(6));
h = [];
cols = {'r', 'k', 'k', 'r'};                   % motors 1 & 4 = front
for i = 1:4
    a = ToENU((repmat(r, 1, 2) + Q*arms{i})');
    h(end+1) = plot3(a(:,1), a(:,2), a(:,3), '-', 'Color', cols{i}, 'LineWidth', 2.5);
    c = ToENU((repmat(r, 1, size(rotor{i},2)) + Q*rotor{i})');
    h(end+1) = plot3(c(:,1), c(:,2), c(:,3), '-', 'Color', [0.2 0.4 0.9], 'LineWidth', 1.2);
end
end

function [arms, rotor] = BodyGeometry(d)
% arms: hub -> motor; rotor: circle of radius ~0.45 d around each motor
m = d/sqrt(2) * [1 -1 -1 1; 1 1 -1 -1];      % body x / y of motors 1..4
th = linspace(0, 2*pi, 25);
for i = 1:4
    arms{i}  = [0 m(1,i); 0 m(2,i); 0 0];
    rotor{i} = [m(1,i) + 0.45*d*cos(th); m(2,i) + 0.45*d*sin(th); zeros(size(th))];
end
end

function Q = Q_EB(phi, theta, psi)
% Q_{E/B}: body -> inertial (3-2-1 Euler)
cph = cos(phi); sph = sin(phi); cth = cos(theta); sth = sin(theta);
cps = cos(psi); sps = sin(psi);
Q = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;
     cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
     -sth,    sph*cth,               cph*cth];
end

function P = ToENU(rNED)
% rows [xE yE zE] (NED) -> rows [East North Up]
P = [rNED(:,2), rNED(:,1), -rNED(:,3)];
end

function g = TargetENU(ref, state)
% target point; axes not in 'position' mode use the final state
r = state(end,1:3);
ax = 'xyz';  md = {'x_mode', 'y_mode', 'z_mode'};
for k = 1:3
    if ~isfield(ref, md{k}) || strcmpi(ref.(md{k}), 'position'), r(k) = ref.(ax(k)); end
end
g = ToENU(r);
end

function o = Default(o, f, v)
if ~isfield(o, f), o.(f) = v; end
end
