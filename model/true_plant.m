function Pt = true_plant(P)
%TRUE_PLANT  The "real machine": nominal parameters times mismatch scales.
Pt.m    = P.m_nom  .* P.plant.m_scale;
Pt.b    = P.b_nom  .* P.plant.b_scale;
Pt.Fc   = P.Fc_nom .* P.plant.Fc_scale;
Pt.vs   = P.plant.vs;
Pt.grav = [0; 0; Pt.m(3)*P.g];      % gravity load on Z [N]
end
