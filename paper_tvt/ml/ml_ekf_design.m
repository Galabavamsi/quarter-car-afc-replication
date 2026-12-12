function E = ml_ekf_design(P, sig)
%ML_EKF_DESIGN Constant gain for the EKF: steady-state Kalman gain of the
%   nominal model linearised at the origin, augmented with the road as a
%   random walk. Measurements: z_s, a_s, suspension deflection.
Lin = qc_lin_cont(P); n = Lin.n; Ts = P.sim.Ts;
Ac = [Lin.A, Lin.E; zeros(1, n + 1)];
Ad = expm(Ac * Ts);
C = [Lin.Cz, 0; Lin.Ca, Lin.Ea; Lin.Ctravel, 0];
scale = [0.05, 0.3, 0.05, 0.5, 2, 1e-4];
Q = diag([(5e-2 * scale(1:n)) .^ 2, (1e-2) ^ 2]);
Rm = diag([sig.z ^ 2, sig.a ^ 2, sig.d ^ 2]);
X = eye(n + 1) * 1e-4;
for it = 1:50000
    S = C * X * C' + Rm;
    Xn = Ad * X * Ad' - Ad * X * C' / S * C * X * Ad' + Q;
    if norm(Xn - X, 'fro') <= 1e-12 * max(1, norm(X, 'fro')), X = Xn; break; end
    X = Xn;
end
E.Mk = X * C' / (C * X * C' + Rm);
E.rho = max(abs(eig((eye(n + 1) - E.Mk * C) * Ad)));
end
