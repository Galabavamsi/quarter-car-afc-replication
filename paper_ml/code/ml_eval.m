function d = ml_eval(th, Pt, Pn, C0, set, est, seed)
%ML_EVAL Closed-loop indices of the gain setting th = [sigma, s1, s2] (scales
%   on k3 = 216, k1 = 25.5, k2 = 12) on one rig under output feedback.
%   set = 'tune' (calibration roads, short) or 'test' (the three paper roads).
C = C0; C.k = [25.5 * th(2); 12 * th(3); 216 * th(1)];
if strcmp(set, 'tune')
    Rb = qc_road('bump', 0.04, 2.5, 25 / 3.6, 2); Tb = 6; t0 = 4.5;
    Rh = qc_road('case', 8); Th = 10; Rr = qc_road('iso8608', 'C', 12, 12); Tr = 10;
else
    Rb = qc_road('bump', 0.05, 2.5, 20 / 3.6, 3); Tb = 8; t0 = 6;
    Rh = qc_road('case', 10); Th = 20; Rr = qc_road('iso8608', 'C', 15, 1); Tr = 20;
end
rb = ml_sim(Pt, Pn, Rb, C, struct('T', Tb, 'est', est, 'seed', seed));
rh = ml_sim(Pt, Pn, Rh, C, struct('T', Th, 'est', est, 'seed', seed + 1));
rr = ml_sim(Pt, Pn, Rr, C, struct('T', Tr, 'est', est, 'seed', seed + 2));
tail = rb.t > t0;                                  % road is flat again
d.osc = sqrt(mean(rb.u(tail) .^ 2));               % residual command (limit-cycle test)
d.acc = rr.metrics.acc_rms; d.peak = rb.metrics.peak; d.iae = rh.metrics.IAE;
d.accb = rb.metrics.acc_rms; d.kept_h = rh.metrics.kept; d.tire = rr.metrics.tire;
d.sat = max([rb.metrics.sat, rr.metrics.sat]); d.zt = max([rb.metrics.zt_max, rh.metrics.zt_max, rr.metrics.zt_max]);
d.div = rb.diverged || rh.diverged || rr.diverged;
d.rb = rb;
if strcmp(set, 'tune')
    % gain-margin test: a larger bump with the inner gain raised by 40 %
    Cm = C; Cm.k(3) = 1.4 * C.k(3);
    rm = ml_sim(Pt, Pn, qc_road('bump', 0.06, 2.5, 20 / 3.6, 2), Cm, struct('T', 8, 'est', est, 'seed', seed + 3));
    d.oscm = sqrt(mean(rm.u(rm.t > 5) .^ 2)); d.div = d.div || rm.diverged;
    % second, larger calibration bump so that the bump sizes bracket operation
    r2 = ml_sim(Pt, Pn, qc_road('bump', 0.06, 2.5, 20 / 3.6, 2), C, struct('T', 6, 'est', est, 'seed', seed + 4));
    d.peak2 = r2.metrics.peak; d.div = d.div || r2.diverged;
end
end
