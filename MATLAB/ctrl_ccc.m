function [u, st] = ctrl_ccc(st, e, ec, G, Ts)
%CTRL_CCC  Cross-coupled control: per-axis PID plus a contour PD term.
%   e  : 3x1 axis tracking error [m]
%   ec : 3x1 contour error vector, from measured position to nearest
%        path point, perpendicular to the path tangent [m]
%   The contour term uses one scalar gain on all axes, so the correction
%   force is split across the axes by the direction of ec (i.e. the
%   direction cosines of the path normal), as in classic cross-coupled
%   control.
[u, st] = ctrl_pid(st, e, G, Ts);

if st.cfirst
    st.ecp = ec;
    st.cfirst = false;
end
st.cd = (G.Tf/(G.Tf+Ts))*st.cd + (G.cKd/(G.Tf+Ts))*(ec - st.ecp);
st.ecp = ec;

u = u + G.cKp*ec + st.cd;
end
