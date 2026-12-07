function uff = ctrl_ff(vr, ar, P)
%CTRL_FF  Model-based feedforward from the NOMINAL model (no feedback).
%   vr, ar : 3xN reference velocity [m/s] and acceleration [m/s^2]
%   Used alone as the open-loop baseline, and optionally added to PID/CCC
%   when P.ctrl.ff_on is true. Because it uses the nominal model, any
%   mismatch in the true plant shows up directly as tracking error.
grav = [0; 0; P.m_nom(3)*P.g];
uff  = P.m_nom.*ar + P.b_nom.*vr + P.Fc_nom.*tanh(vr/P.plant.vs) + grav;
end
