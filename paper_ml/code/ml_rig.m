function Pt = ml_rig(Pn, i)
%ML_RIG Rig i of the study. Rig 0 is the fixed reference rig of ml_setup; the
%   others draw the uncertain quantities uniformly (deterministic in i).
Pt = Pn; Pt.name = sprintf('rig-%d', i);
if i == 0
    f = [0.75 1.4 0.9 0.85 1.10 0.85];
else
    r = 0.5 + 0.5 * erf(qc_randn(6, 7000 + i) / sqrt(2));          % uniform(0,1)
    lo = [0.70 0.70 0.90 0.80 0.90 0.80]; hi = [1.30 1.50 1.05 1.10 1.20 1.20];
    f = lo + (hi - lo) .* r(:)';
end
Pt.act.Kv = f(1) * Pn.act.Kv; Pt.act.tau = f(2) * Pn.act.tau; Pt.act.Ps = f(3) * Pn.act.Ps;
Pt.act.alpha = f(4) * Pn.act.alpha; Pt.mech.ms = f(5) * Pn.mech.ms; Pt.mech.bs = f(6) * Pn.mech.bs;
Pt.fac = f;
end
