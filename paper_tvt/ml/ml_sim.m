function run = ml_sim(Pt, Pn, R, C, o)
%ML_SIM Output-feedback sampled-data simulation for the learning-aided study.
%   run = ml_sim(Pt, Pn, R, C, o)
%   Pt  true plant (what is simulated)        Pn  nominal model (what the
%   estimator and the model-based predictor know)
%   R   road (qc_road)                        C   AFC-AW(-P) controller struct
%   o.T       horizon (s)
%   o.est     'full'  exact states (reference)
%             'hgo'   high-gain observers + accelerometer force reconstruction
%             'ekf'   constant-gain EKF on the nominal nonlinear model
%   o.net     learned one-step pressure residual added to the EKF prediction
%   o.pred    [] or struct: predictive relaxation
%               .mode 'model' (nominal closed-loop rollout, frozen road)
%                     'ml'    (learned forecast, .net)
%               .H    horizon in samples
%   o.sig     sensor noise std: .z (m) .a (m/s^2) .d (m) .p (Pa, calibration only)
%   o.seed    noise seed
%   Sensors: body displacement z_s, body acceleration a_s, suspension deflection d.
if nargin < 5, o = struct(); end
T = gopt(o, 'T', 8); est = gopt(o, 'est', 'full'); net = gopt(o, 'net', []);
pred = gopt(o, 'pred', []); seed = gopt(o, 'seed', 1);
sig = gopt(o, 'sig', struct());
sz = gopt(sig, 'z', 0.5e-3); sa = gopt(sig, 'a', 0.05); sd = gopt(sig, 'd', 0.5e-3); sp = gopt(sig, 'p', 5e4);
Ts = Pt.sim.Ts; V = Pt.sim.Vmax; N = round(T / Ts); sub = round(Ts / Pt.sim.h); h = Ts / sub;
t = (0:N)' * Ts;
nz = sz * qc_randn(N + 1, seed); na = sa * qc_randn(N + 1, seed + 1000);
nd = sd * qc_randn(N + 1, seed + 2000); np = sp * qc_randn(N + 1, seed + 3000);

x = nan(6, N + 1); x(:, 1) = 0; xh = zeros(7, N + 1); xpn = zeros(7, N + 1);
u = zeros(N + 1, 1); ur = zeros(N + 1, 1); lam = zeros(N + 1, 1); epr = zeros(N + 1, 1);
zeta = nan(3, N + 1); zt = nan(3, N + 1); y = zeros(3, N + 1); pm = zeros(N + 1, 1);
proj = false(N + 1, 1); diverged = false;

E = []; G = [];
switch est
    case 'ekf', E = ml_ekf_design(Pn, struct('z', sz, 'a', sa, 'd', sd));
    case 'hgo', G = hgo_design(Ts, gopt(o, 'eps_hgo', 0.02));
end
g1 = zeros(2, 1); g2 = zeros(2, 1); xe = zeros(7, 1);
nU = 5; uh = zeros(nU, 1);                    % u(k-1) ... u(k-nU)
kap = Pn.act.kappa; m = Pn.mech;

for k = 1:N
    [zrk, zrdk] = R.fun(t(k));
    [~, aT] = qc_plant_rhs(Pt, x(:, k), uh(1), zrk, zrdk, false);
    y(:, k) = [x(1, k) + nz(k); aT + na(k); x(1, k) - x(3, k) + nd(k)];
    pm(k) = x(5, k) + kap * np(k);            % pressure transducer (calibration only)
    switch est
        case 'full'
            xc = x(:, k); xe = [xc; zrk];
        case 'hgo'
            g1 = G.Ad * g1 + G.Bd * y(1, k); g2 = G.Ad * g2 + G.Bd * y(3, k);
            xc = zeros(6, 1); xc(1) = g1(1); xc(2) = g1(2);
            xc(3) = g1(1) - g2(1); xc(4) = g1(2) - g2(2);
            xc(5) = kap * (m.ms * y(2, k) + m.bs * g2(2) + m.ks * g2(1)) / Pn.act.A;
            xe = [xc; 0];
        case 'ekf'
            if k > 1
                xp = ekf_predict(Pn, xe, uh(1), Ts);
                xpn(:, k) = xp;
                if ~isempty(net)
                    xp(5) = xp(5) + ml_net_eval(net, ml_feat(xe, uh));
                end
                [~, ap] = qc_plant_rhs(Pn, xp(1:6), uh(1), xp(7), 0, false);
                xe = xp + E.Mk * (y(:, k) - [xp(1); ap; xp(1) - xp(3)]);
            end
            xc = xe(1:6);
    end
    xh(:, k) = xe;
    % predictive relaxation: forecast of the normalised barrier/rail excess
    ep = 0;
    if ~isempty(pred)
        switch pred.mode
            case 'model', ep = rollout(Pn, C, t(k), xe, V, Ts, pred.H, pred.pth);
            case 'ml',    ep = max(0, ml_net_eval(pred.net, ml_pfeat(xe, y(:, k), uh, C, t(k))));
        end
    end
    epr(k) = ep;
    [ur(k), C, info] = ctrl_step(C, t(k), xc, V, Ts, ep);
    lam(k) = info.lam; zeta(:, k) = info.zeta; proj(k) = info.proj;
    Ct = C; Ct.rho = info.lam; [~, it] = qc_afc(Ct, t(k), x(:, k)); zt(:, k) = it.zeta;
    if ~isfinite(ur(k)), ur(k) = sign(ur(k)) * 1e6; end
    u(k) = min(max(ur(k), -V), V);
    uh = [u(k); uh(1:end - 1)];
    xk = x(:, k);
    for j = 1:sub
        tj = t(k) + (j - 1) * h;
        k1 = frhs(Pt, R, xk, u(k), tj); k2 = frhs(Pt, R, xk + h / 2 * k1, u(k), tj + h / 2);
        k3 = frhs(Pt, R, xk + h / 2 * k2, u(k), tj + h / 2); k4 = frhs(Pt, R, xk + h * k3, u(k), tj + h);
        xk = xk + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
    end
    if any(~isfinite(xk)) || abs(xk(1)) > 10, diverged = true; break; end
    x(:, k + 1) = xk;
end
u(end) = u(end - 1); ur(end) = ur(end - 1); lam(end) = lam(end - 1); xh(:, end) = xh(:, end - 1);
acc = nan(N + 1, 1); zr = zeros(N + 1, 1);
for k = 1:N + 1
    [zr(k), zrd] = R.fun(t(k));
    if all(isfinite(x(:, k))), [~, acc(k)] = qc_plant_rhs(Pt, x(:, k), u(k), zr(k), zrd, false); end
end
mu1 = (C.mu0(1) - C.muinf(1)) * exp(-C.alpha(1) * t) + C.muinf(1);
run = struct('t', t, 'x', x, 'xh', xh, 'xpn', xpn, 'u', u, 'u_raw', ur, 'lam', lam, 'epred', epr, ...
    'zeta', zeta, 'zeta_true', zt, 'y', y, 'pm', pm, 'proj', proj, 'acc', acc, 'zr', zr, 'mu1', mu1, ...
    'diverged', diverged, 'Vmax', V, 'est', est);
ok = all(isfinite(x), 1)';
M.diverged = diverged;
M.IAE = trapz(t(ok), abs(x(1, ok)'));
M.peak = max(abs(x(1, ok)));
M.acc_rms = sqrt(mean(acc(ok) .^ 2)); M.acc_max = max(abs(acc(ok)));
M.u_rms = sqrt(mean(u(ok) .^ 2)); M.du_rms = sqrt(mean(diff(u(ok)) .^ 2)); M.du_max = max(abs(diff(u(ok))));
M.sat = mean(abs(ur(ok)) > V);
M.kept = all(abs(x(1, ok)') < mu1(ok));
M.viol = max([0; abs(x(1, ok)') - mu1(ok)]);
M.lam_max = max(lam); M.nproj = nnz(proj);
M.zt_max = max(abs(zt(:, ok(1:end - 1))), [], 'all');     % true error against the applied envelope
M.e_x2 = rmse(xh(2, ok), x(2, ok)); M.e_x5 = rmse(xh(5, ok), x(5, ok)); M.e_x1 = rmse(xh(1, ok), x(1, ok));
M.tire = max(abs(Pt.mech.kt * (x(3, ok)' - zr(ok)))) / ((Pt.mech.ms + Pt.mech.mu) * Pt.g);
run.metrics = M;
end

function r = rmse(a, b), r = sqrt(mean((a(:) - b(:)) .^ 2)); end

function dx = frhs(P, R, x, u, t)
[zr, zrd] = R.fun(t); dx = qc_plant_rhs(P, x, u, zr, zrd, false);
end

function xp = ekf_predict(P, xe, u, Ts)
% nominal nonlinear model over one sample, road state held (random walk)
ns = 10; h = Ts / ns; x = xe(1:6); zr = xe(7);
for j = 1:ns
    k1 = qc_plant_rhs(P, x, u, zr, 0, false); k2 = qc_plant_rhs(P, x + h / 2 * k1, u, zr, 0, false);
    k3 = qc_plant_rhs(P, x + h / 2 * k2, u, zr, 0, false); k4 = qc_plant_rhs(P, x + h * k3, u, zr, 0, false);
    x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4);
end
xp = [x; zr];
end

function [u, C, info] = ctrl_step(C, t, xc, V, Ts, ep)
% AFC-AW(-P) sample with an optional forecast term in the relaxation law
pr = false;
if isfield(C, 'proj')
    for it = 1:40
        [~, info] = qc_afc(C, t, xc); zm = max(abs(info.zeta));
        if zm <= C.proj, break; end
        C.rho = (1 + C.rho) * zm / C.proj * 1.0001 - 1; pr = true;
    end
end
[u, info] = qc_afc(C, t, xc);
info.lam = C.rho; info.proj = pr;
ex = max(max(abs(u) - V, 0) / V, ep);
C.rho = max(0, C.rho + Ts * (-C.ell * C.rho + C.gam * ex));
end

function ep = rollout(P, C, t, xe, V, Ts, H, pth)
% nominal closed-loop rollout with the road and the relaxation frozen: largest
% forecast excess of the command over the rail and of max|zeta| over pth
ep = 0; x = xe;
if isfield(C, 'proj'), C = rmfield(C, 'proj'); end
for j = 1:H + 1
    [uj, info] = qc_afc(C, t + (j - 1) * Ts, x(1:6));
    ep = max([ep, max(abs(uj) - V, 0) / V, max(max(abs(info.zeta)) - pth, 0) / pth]);
    if j <= H, x = ekf_predict(P, x, min(max(uj, -V), V), Ts); end
end
end

function G = hgo_design(Ts, ep)
A = [-2 / ep, 1; -1 / ep ^ 2, 0]; B = [2 / ep; 1 / ep ^ 2];
M = expm([A, B; zeros(1, 3)] * Ts); G.Ad = M(1:2, 1:2); G.Bd = M(1:2, 3);
end

function v = gopt(s, f, d)
if isfield(s, f) && ~isempty(s.(f)), v = s.(f); else, v = d; end
end
