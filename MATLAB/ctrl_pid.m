function [u, st] = ctrl_pid(st, e, G, Ts)
%CTRL_PID  Independent per-axis discrete PID with filtered derivative.
%   Returns the UNSATURATED command; the caller saturates and applies
%   back-calculation anti-windup to st.I.
%   e : 3x1 axis tracking error (ref - measured) [m]
if st.first
    st.ep = e;
    st.first = false;
end
st.d = (G.Tf/(G.Tf+Ts))*st.d + (G.Kd/(G.Tf+Ts)).*(e - st.ep);
u    = G.Kp.*e + st.I + st.d;
st.I  = st.I + Ts*G.Ki.*e;
st.ep = e;
end
