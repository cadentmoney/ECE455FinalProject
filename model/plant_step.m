function x = plant_step(x, u, Pt, dt, nsub)
%PLANT_STEP  Integrate the true 3-axis plant over one control period (RK4).
%   x  : 6x1 state [pos; vel] [m; m/s]
%   u  : 3x1 actuator force, already saturated, held constant (ZOH) [N]
%   Pt : true plant struct with fields m, b, Fc, vs, g (see true_plant.m)
%   Each axis:  m*xdd = u - b*xd - Fc*tanh(xd/vs) - [0;0;m_z*g]
h = dt/nsub;
for i = 1:nsub
    k1 = rhs(x,          u, Pt);
    k2 = rhs(x + h/2*k1, u, Pt);
    k3 = rhs(x + h/2*k2, u, Pt);
    k4 = rhs(x + h*k3,   u, Pt);
    x  = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
end
end

function dx = rhs(x, u, Pt)
v  = x(4:6);
a  = (u - Pt.b.*v - Pt.Fc.*tanh(v/Pt.vs) - Pt.grav) ./ Pt.m;
dx = [v; a];
end
