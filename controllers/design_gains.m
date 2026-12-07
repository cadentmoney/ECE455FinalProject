function G = design_gains(P)
%DESIGN_GAINS  PID gains by pole placement on the nominal mass-damper model.
%   Plant:  m*xdd + b*xd = u.   PID: Kp + Ki/s + Kd*s.
%   Closed-loop characteristic polynomial is set to m*(s+wc)^3, giving
%       Kp = 3*m*wc^2,  Ki = m*wc^3,  Kd = 3*m*wc - b.
wc = 2*pi*P.ctrl.fbw_hz;
m  = P.m_nom;
b  = P.b_nom;

G.Kp = 3*m.*wc.^2;
G.Ki = m.*wc.^3;
G.Kd = max(3*m.*wc - b, 0);
G.Tf = P.ctrl.Tf;
G.Tt = P.ctrl.Tt;

% Contour controller (same scalar gain on all axes so the correction force
% acts along the contour-error direction)
G.cKp = P.ctrl.ccc.kp_ratio * mean(G.Kp(1:2));
G.cKd = P.ctrl.ccc.kd_ratio * mean(G.Kd(1:2));
end
