function T = make_trajectory(name, P, feed)
%MAKE_TRAJECTORY  Time-parameterised reference for one test path.
%   T = make_trajectory(name, P)        uses P.traj.feed
%   T = make_trajectory(name, P, feed)  overrides the path speed [m/s]
%
%   Each segment gets a trapezoidal speed profile along its arc length
%   (accel P.traj.accel, cruise at feed, or a triangle if the segment is
%   too short to reach feed). Speed is zero at segment boundaries, so the
%   square stops at each corner. A hold of P.traj.settle is appended.
%   If P.traj.jerk_T > 0 the arc-length profile is passed through a moving
%   average of that length, which limits jerk to about accel/jerk_T (an
%   S-curve). The path geometry is unchanged; each segment takes jerk_T
%   longer.
%
%   Output fields:
%     t       1xN time [s]
%     pr,vr,ar 3xN reference position, velocity, acceleration
%     geo.pts 3xM dense polyline of the geometric path (for contour error)
%     geo.s   1xM arc length along geo.pts [m]
%     t_move  time at which the reference stops moving [s]
%     feed_cmd commanded feed, feed_pk highest speed actually reached [m/s]
if nargin < 3, feed = P.traj.feed; end
if P.traj.corner_speed ~= 0
    error('make_trajectory:corner', 'Only corner_speed = 0 is implemented.');
end
segs = path_segments(name, P);
Ts   = P.Ts;
acc  = P.traj.accel;

p_all = [];  geo = [];  vpk = 0;
for i = 1:numel(segs)
    f = segs{i};
    % Arc-length table: lam -> s, at roughly P.traj.ds spacing
    pts  = f(linspace(0, 1, 2001));
    Lest = sum(sqrt(sum(diff(pts, 1, 2).^2, 1)));
    n    = max(2001, ceil(Lest/P.traj.ds) + 1);
    lam  = linspace(0, 1, n);
    pts  = f(lam);
    stab = [0, cumsum(sqrt(sum(diff(pts, 1, 2).^2, 1)))];
    L    = stab(end);

    s   = trap_profile(L, feed, acc, Ts);
    s   = jerk_smooth(s, L, P.traj.jerk_T, Ts);
    vpk = max(vpk, max(diff(s))/Ts);
    p   = f(interp1(stab, lam, s));

    if i == 1
        p_all = p;            geo = pts;
    else                      % drop duplicated junction samples
        p_all = [p_all, p(:,2:end)];  geo = [geo, pts(:,2:end)];
    end
end

t_move = (size(p_all,2) - 1)*Ts;
nhold  = round(P.traj.settle/Ts);
p_all  = [p_all, repmat(p_all(:,end), 1, nhold)];

N   = size(p_all, 2);
T.t  = (0:N-1)*Ts;
T.pr = p_all;
T.vr = deriv(p_all, Ts);
T.ar = deriv(T.vr, Ts);
T.geo.pts = geo;
T.geo.s   = [0, cumsum(sqrt(sum(diff(geo, 1, 2).^2, 1)))];
T.geo.closed = norm(geo(:,end) - geo(:,1)) < 1e-9;   % circle, square, fig8
T.t_move  = t_move;
T.feed_cmd = feed;
T.feed_pk  = vpk;
T.name     = name;
end

function s = trap_profile(L, v, a, Ts)
% Arc length s(t) sampled every Ts for a trapezoid (or triangle) of length L.
ta = v/a;
if a*ta^2 >= L                  % too short to reach v: triangle
    ta = sqrt(L/a);  v = a*ta;  tc = 0;
else
    tc = (L - a*ta^2)/v;
end
Tend = 2*ta + tc;
t = min((0:ceil(Tend/Ts))*Ts, Tend);
s = zeros(size(t));
i1 = t <= ta;
i2 = t > ta & t <= ta + tc;
i3 = t > ta + tc;
s(i1) = 0.5*a*t(i1).^2;
s(i2) = 0.5*a*ta^2 + v*(t(i2) - ta);
s(i3) = L - 0.5*a*(Tend - t(i3)).^2;
s(end) = L;
end

function s = jerk_smooth(s, L, Tj, Ts)
% Moving average of the arc-length samples over Tj (keeps s(1)=0, s(end)=L).
n = round(Tj/Ts);
if n <= 1, return; end
sp = [zeros(1, n-1), s, L*ones(1, n-1)];
c  = cumsum([0, sp]);
s  = (c(n+1:end) - c(1:end-n))/n;
s(1) = 0;  s(end) = L;         % window 1 is all zeros, the last all L
end

function d = deriv(x, Ts)
% Central difference along time (columns), one-sided at the ends.
d = zeros(size(x));
d(:,2:end-1) = (x(:,3:end) - x(:,1:end-2))/(2*Ts);
d(:,1)       = (x(:,2) - x(:,1))/Ts;
d(:,end)     = (x(:,end) - x(:,end-1))/Ts;
end
