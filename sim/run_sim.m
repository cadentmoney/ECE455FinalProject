function R = run_sim(P, ctrl, T)
%RUN_SIM  Closed-loop simulation of one controller on one trajectory.
%   R = run_sim(P, ctrl, T)
%   ctrl : 'ff'  feedforward only (open loop, nominal model)
%          'pid' independent per-axis PID   (+ feedforward if P.ctrl.ff_on)
%          'ccc' PID + cross-coupled contour term (+ ff if P.ctrl.ff_on)
%   T    : trajectory struct from make_trajectory
%
%   Loop, every Ts:
%     1. sense   y = quantised true position (+ optional noise)
%     2. compute u from y and the reference
%     3. saturate to +-Fmax, back-calculation anti-windup on the integrator
%     4. apply (with P.ctrl.delay samples of computation delay), ZOH
%     5. integrate the true plant over Ts with RK4 sub-steps
%   Contour error for the metrics is computed from the TRUE position.
Ts  = P.Ts;
N   = numel(T.t);
G   = design_gains(P);
Pt  = true_plant(P);
Fmx = P.lim.Fmax;
q   = P.sensor.q;
win = max(10, round(P.cerr.win/P.traj.ds));
use_fb  = any(strcmp(ctrl, {'pid','ccc'}));
use_ccc = strcmp(ctrl, 'ccc');
if ~any(strcmp(ctrl, {'ff','pid','ccc'}))
    error('run_sim:ctrl', 'Unknown controller "%s".', ctrl);
end
if P.sensor.noise_std > 0, rand('seed', P.sim.seed); randn('seed', P.sim.seed); end

% Feedforward for the whole run (nominal model)
uff = ctrl_ff(T.vr, T.ar, P);
add_ff = strcmp(ctrl, 'ff') || P.ctrl.ff_on;

% Controller state
st.I = zeros(3,1);  st.d = zeros(3,1);  st.ep = zeros(3,1);  st.first = true;
st.cd = zeros(3,1); st.ecp = zeros(3,1); st.cfirst = true;
if use_fb && P.ctrl.gravity_preload && ~P.ctrl.ff_on
    st.I(3) = P.m_nom(3)*P.g;          % integrator already holding Z
end

% Plant starts at rest on the first reference point
x = [T.pr(:,1); zeros(3,1)];
u_prev = zeros(3,1);
if use_fb && ~P.ctrl.ff_on, u_prev(3) = st.I(3); else, u_prev = uff(:,1); end

% Logs
L.p  = zeros(3,N);  L.y = zeros(3,N);  L.u = zeros(3,N);  L.ucmd = zeros(3,N);
L.ec = zeros(3,N);  L.sat = false(3,N);
idx_t = 1;  idx_m = 1;

for k = 1:N
    % 1. sense
    y = round(x(1:3)./q).*q;
    if P.sensor.noise_std > 0, y = y + P.sensor.noise_std*randn(3,1); end
    e = T.pr(:,k) - y;

    % 2. control law
    switch ctrl
        case 'ff'
            u = zeros(3,1);
        case 'pid'
            [u, st] = ctrl_pid(st, e, G, Ts);
        case 'ccc'
            [ecm, idx_m] = contour_error(y, T.geo, idx_m, win);
            [u, st] = ctrl_ccc(st, e, ecm, G, Ts);
    end
    if add_ff, u = u + uff(:,k); end

    % 3. saturate + anti-windup
    us = min(max(u, -Fmx), Fmx);
    if use_fb
        st.I = st.I + (Ts/G.Tt)*(us - u);
    end

    % 4. computation delay
    if P.ctrl.delay >= 1
        ua = u_prev;  u_prev = us;
    else
        ua = us;
    end

    % log (state at sample k, force applied over [k, k+1))
    [ect, idx_t] = contour_error(x(1:3), T.geo, idx_t, win);
    L.p(:,k) = x(1:3);  L.y(:,k) = y;  L.u(:,k) = ua;  L.ucmd(:,k) = u;
    L.ec(:,k) = ect;    L.sat(:,k) = abs(u) > Fmx;

    % 5. plant
    x = plant_step(x, ua, Pt, Ts, P.nsub);
end

R.ctrl = ctrl;  R.traj = T.name;  R.feed = T.feed_cmd;  R.feed_pk = T.feed_pk;
R.t = T.t;  R.pr = T.pr;  R.geo = T.geo;  R.t_move = T.t_move;
R.p = L.p;  R.y = L.y;  R.u = L.u;  R.ucmd = L.ucmd;  R.ec = L.ec;  R.sat = L.sat;
R.G = G;
R.M = compute_metrics(R, P);
end
