function run_improvements(part)
%RUN_IMPROVEMENTS Extra studies for the v3 paper (all on the calibrated plant).
%   part 1  sampled-data stabilised AFC (AFC-SD) and its AFC-AW combination
%   part 2  numerical checks of the AFC-AW theorems
%   part 3  tuned LQR / skyhook comparators at equal effort
%   part 4  200-plant Monte Carlo
%   part 5  comfort/bound Pareto (sine-gain)
%   part 6  identifiability map of (Kv, tau)
%   Results are saved to paper_v3/results/part<N>.mat and a text summary.
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(fullfile(root, 'afc2'));
out = fullfile(here, 'results');
if ~exist(out, 'dir'), mkdir(out); end
fid = fopen(fullfile(out, sprintf('part%d_summary.txt', part)), 'w');
cl = onCleanup(@() fclose(fid));
switch part
    case 1, part1(out, fid);
    case 2, part2(out, fid);
    case 3, part3(out, fid);
    case 4, part4(out, fid);
    case 5, part5(out, fid);
    case 6, part6(out, fid);
end
end

%% ---------------------------------------------------------------------------
function C = sd(C, s)
if nargin < 2, s = 0.25; end
C.k(3) = C.k(3) * s;
C.label = [C.label ' SD'];
end

function C = mkaw(C)
C.type = 'afc_aw'; C.rho = 0; C.ell = 0.5; C.gam = 5; C.label = [C.label ' AW'];
end

function say(fid, varargin)
fprintf(fid, varargin{:});
fprintf(varargin{:});
end

function m = runm(P, R, C, T)
if nargin < 4, r = qc_simulate(P, R, C); else, r = qc_simulate(P, R, C, struct('T', T)); end
m = r.metrics;
m.peak = max(abs(r.x(1, :)));
end

%% ---------------------------------------------------------------------------
function part1(out, fid)
Pc = qc_params('alleyne-cal');
Ca = qc_ctrl('afc', 'A');
Csd = sd(Ca);
Caw = qc_ctrl('afc_aw', 'A');
Csdaw = sd(Caw); Csdaw.proj = 0.9; Cawp = Caw; Cawp.proj = 0.9;
R10 = qc_road('case', 10);
Rb = qc_road('bump', 0.05, 2.5, 20 / 3.6, 3);
Ri = qc_road('iso8608', 'C', 15, 1);
say(fid, '== AFC-SD: k3 scaled by 0.25 (all else unchanged) ==\n');
% rho vs k3 scale
sc = logspace(-2, 0, 25);
rho = zeros(size(sc));
for i = 1:numel(sc)
    C = Ca; C.k(3) = Ca.k(3) * sc(i);
    L = qc_linearize(Pc, C);
    rho(i) = L.rho;
end
Lsd = qc_linearize(Pc, Csd);
say(fid, 'rho(AFC)=%.4f  rho(AFC-SD)=%.4f; min rho over k3 scale = %.4f at x%.3f\n', ...
    qc_linearize(Pc, Ca).rho, Lsd.rho, min(rho), sc(find(rho == min(rho), 1)));
S.sc = sc; S.rho = rho; S.rho_sd = Lsd.rho; S.eig_sd = Lsd.eig_d;
S.eig_afc = qc_linearize(Pc, Ca).eig_d;
% flat road, 1 mm offset
P0 = Pc; P0.sim.x0(1) = 1e-3;
Rf = qc_road('sine', 0, 1);
rA = qc_simulate(P0, Rf, Ca, struct('T', 10));
rS = qc_simulate(P0, Rf, Csd, struct('T', 10));
S.flat.t = rA.t; S.flat.zA = rA.x(1, :); S.flat.zS = rS.x(1, :);
kk = rA.t >= 5;
say(fid, 'flat road, last 5 s: max|zs| AFC %.3f mm, AFC-SD %.5f mm; u_rms AFC %.2f V, AFC-SD %.3f V; acc rms AFC %.3f, AFC-SD %.4f\n', ...
    1e3 * max(abs(rA.x(1, kk))), 1e3 * max(abs(rS.x(1, kk))), sqrt(mean(rA.u(kk) .^ 2)), sqrt(mean(rS.u(kk) .^ 2)), ...
    sqrt(mean(rA.acc(kk) .^ 2)), sqrt(mean(rS.acc(kk) .^ 2)));
% performance table
names = {'AFC', 'AFC-SD', 'AFC-AW', 'AFC-AW-P', 'AFC-SD-AW-P'};
cs = {Ca, Csd, Caw, Cawp, Csdaw};
roads = {R10, Rb, Ri}; rn = {'Case 10', 'Bump', 'ISO C'}; Tr = [20, 8, 20];
tab = [];
for q = 1:3
    for j = 1:5
        m = runm(Pc, roads{q}, cs{j}, Tr(q));
        tab(end + 1, :) = [q j m.IAE m.peak * 1e3 m.acc_rms m.acc_max m.u_rms 100 * m.sat_frac m.tire_ratio_max 1e3 * m.ppf_viol]; %#ok<AGROW>
        say(fid, '%-8s %-10s IAE %.4f peak %.1f mm accRMS %.3f accMAX %.2f uRMS %.2f sat %.1f%% tyre %.2f viol %.1f mm\n', ...
            rn{q}, names{j}, m.IAE, 1e3 * m.peak, m.acc_rms, m.acc_max, m.u_rms, 100 * m.sat_frac, m.tire_ratio_max, 1e3 * m.ppf_viol);
    end
end
S.tab = tab; S.names = names; S.rn = rn;
% bump time series
S.bump.AFC = qc_simulate(Pc, Rb, Ca, struct('T', 8));
S.bump.SD = qc_simulate(Pc, Rb, Csd, struct('T', 8));
S.bump.SDAW = qc_simulate(Pc, Rb, Csdaw, struct('T', 8));
% gain scaling window
say(fid, '-- all-gain scaling on Case 10 --\n');
gs = [0.25 0.5 1 2 4];
G = [];
for s = gs
    C1 = Ca; C1.k = C1.k * s; C2 = Csd; C2.k = C2.k * s;
    m1 = runm(Pc, R10, C1); m2 = runm(Pc, R10, C2);
    G(end + 1, :) = [s m1.IAE 100 * m1.sat_frac m2.IAE 100 * m2.sat_frac]; %#ok<AGROW>
    say(fid, 'gains x%.2f: AFC IAE %.3f sat %.0f%% | AFC-SD IAE %.3f sat %.0f%%\n', s, m1.IAE, 100 * m1.sat_frac, m2.IAE, 100 * m2.sat_frac);
end
S.gs = G;
% Monte Carlo-free robustness of rho: perturb valve gain and lag
say(fid, '-- rho of SD loop under valve gain / lag changes --\n');
R = [];
for kv = [0.5 1 2]
    for tau = [0.5 1 2]
        P = Pc; P.act.Kv = Pc.act.Kv * kv; P.act.tau = Pc.act.tau * tau;
        R(end + 1, :) = [kv tau qc_linearize(P, Ca).rho qc_linearize(P, Csd).rho]; %#ok<AGROW>
        say(fid, 'Kv x%.1f tau x%.1f: rho AFC %.3f  AFC-SD %.3f\n', R(end, :));
    end
end
S.rob = R;
save(fullfile(out, 'part1.mat'), 'S');
end

%% ---------------------------------------------------------------------------
function part2(out, fid)
Pc = qc_params('alleyne-cal');
Ca = qc_ctrl('afc', 'A');
Caw = qc_ctrl('afc_aw', 'A');
Rb = qc_road('bump', 0.05, 2.5, 20 / 3.6, 3);
V = 5;
% (d) quasi-static fixed point for channel 3
say(fid, '== Quasi-static relaxation equilibrium, channel 3 ==\n');
for tag = {'paper k3=216', 'SD k3=54'}
    if startsWith(tag{1}, 'paper'), k3 = 216; else, k3 = 54; end
    mu = 80; ell = Caw.ell; gam = Caw.gam;
    q = linspace(0, 6, 241);       % e/mu3inf
    rhos = zeros(size(q)); zeff = rhos;
    for i = 1:numel(q)
        e = q(i) * mu;
        f = @(r) r - (gam / ell) * max(k3 * atanh(min(e / (mu * (1 + r)), 1 - 1e-15)) / V - 1, 0);
        lo = max(0, q(i) - 1) + 1e-12; hi = lo + 1;
        while f(hi) < 0, hi = 2 * hi + 1; end
        if f(lo) >= 0
            rr = lo;
        else
            for it = 1:200
                mid = (lo + hi) / 2;
                if f(mid) < 0, lo = mid; else, hi = mid; end
            end
            rr = (lo + hi) / 2;
        end
        rhos(i) = rr; zeff(i) = e / (mu * (1 + rr));
    end
    key = matlab.lang.makeValidName(tag{1});
    FP.(key).q = q; FP.(key).rho = rhos; FP.(key).zeta = zeff;
    say(fid, '%s: max zeta_eff over e/mu in [0,6] = %.4f; rho*(e=mu) = %.2f; rho*(e=6mu)=%.1f; unsaturated up to zeta=%.4f\n', ...
        tag{1}, max(zeff), rhos(q == 1), rhos(end), tanh(V / k3));
end
S.FP = FP;
% bump run with AFC-AW vs AFC
rA = qc_simulate(Pc, Rb, Ca, struct('T', 8));
rW = qc_simulate(Pc, Rb, Caw, struct('T', 8));
S.t = rA.t; S.zetaA = rA.zeta; S.zetaW = rW.zeta; S.rho = rW.rho; S.uraw_W = rW.u_raw; S.uraw_A = rA.u_raw;
S.satW = abs(rW.u_raw) > V;
say(fid, 'bump AFC-AW: max_t max_i |zeta_eff| = %.4f ; max rho = %.2f ; AFC max |zeta1| = %.3f (unclipped)\n', ...
    max(max(abs(rW.zeta(:, 1:end)))), max(rW.rho), max(abs(rA.zeta(1, :))));
% per-channel containment margins on the bump and ISO roads, and consistency on Case 10
Ri = qc_road('iso8608', 'C', 15, 1);
rI = qc_simulate(Pc, Ri, Caw, struct('T', 20));
r10 = qc_simulate(Pc, qc_road('case', 10), Caw);
say(fid, 'Case 10 AFC-AW: max rho = %.3g (consistency: AW = AFC when valve never saturates)\n', max(r10.rho));
say(fid, 'bump  AFC-AW: max|zeta_eff| per channel = [%.3f %.3f %.3f], max rho %.3f\n', max(abs(rW.zeta(:, 1:end)), [], 2), max(rW.rho));
say(fid, 'ISO C AFC-AW: max|zeta_eff| per channel = [%.3f %.3f %.3f], max rho %.3f, sat %.1f%%\n', max(abs(rI.zeta), [], 2), max(rI.rho), 100 * mean(abs(rI.u_raw) > V));
S.iso.zeta = rI.zeta; S.iso.rho = rI.rho; S.iso.t = rI.t;
Rf = qc_road('bump', 0.12, 2.5, 20 / 3.6, 3);
rF = qc_simulate(Pc, Rf, Caw, struct('T', 8));
say(fid, '120 mm bump AFC-AW: max|zeta_eff| = [%.3f %.3f %.3f], max rho %.3f, sat %.1f%%\n', max(abs(rF.zeta), [], 2), max(rF.rho), 100 * mean(abs(rF.u_raw) > V));
Cawp = Caw; Cawp.proj = 0.9;
for rr = {{'ISO C', Ri, 20}, {'120 mm bump', Rf, 8}, {'50 mm bump', Rb, 8}}
    rq = rr{1};
    rP = qc_simulate(Pc, rq{2}, Cawp, struct('T', rq{3}));
    say(fid, '%s AFC-AW-P (projection 0.9): max|zeta_eff| = %.3f, max rho %.2f, sat %.1f%%, tyre %.2f, peak %.1f mm\n', rq{1}, ...
        max(max(abs(rP.zeta))), max(rP.rho), 100 * mean(abs(rP.u_raw) > V), rP.metrics.tire_ratio_max, 1e3 * max(abs(rP.x(1, :))));
    if strcmp(rq{1}, '50 mm bump'), S.bumpP = rP; end
end
save(fullfile(out, 'part2.mat'), 'S');
end

%% ---------------------------------------------------------------------------
function part3(out, fid)
Pc = qc_params('alleyne-cal');
R10 = qc_road('case', 10);
Csd = sd(qc_ctrl('afc', 'A'));
msd = runm(Pc, R10, Csd);
ulim = max(0.50, 1.05 * msd.u_rms);
say(fid, '== Tuned comparators (effort limit u_rms <= %.2f V, AFC-SD u_rms %.3f V) ==\n', ulim, msd.u_rms);
% LQR grid
rows = [];
for r_ = [0.3 1 3]
    for qz = logspace(7.5, 10.5, 7)
        for qa = [0.1 1 10]
            C = qc_lqr_design(Pc, struct('qz', qz, 'qa', qa, 'r', r_));
            m = runm(Pc, R10, C);
            rows(end + 1, :) = [1 qz qa r_ 0 m.IAE m.acc_rms m.u_rms 100 * m.sat_frac 1e3 * m.ppf_viol]; %#ok<AGROW>
        end
    end
end
nL = size(rows, 1);
% skyhook grid
for c = [500 1000 2000 3000 5000 8000]
    for k = [3e4 5e4 7e4 1e5 1.4e5 2e5]
        for kp = [0.8 2.7]
            C = qc_ctrl('skyhook'); C.csky = c; C.ksky = k; C.kp = kp;
            m = runm(Pc, R10, C);
            rows(end + 1, :) = [2 c k kp 0 m.IAE m.acc_rms m.u_rms 100 * m.sat_frac 1e3 * m.ppf_viol]; %#ok<AGROW>
        end
    end
end
ok = rows(:, 8) <= ulim & rows(:, 10) < 1e-6 & rows(:, 9) < 1;
S.rows = rows; S.ulim = ulim;
fam = {'LQR', 'Skyhook'};
for f = 1:2
    sel = find(ok & rows(:, 1) == f);
    [~, i] = min(rows(sel, 6));
    b = rows(sel(i), :);
    S.best{f} = b;
    say(fid, 'best %-8s : params [%g %g %g]  IAE %.4f accRMS %.3f uRMS %.2f (n_ok=%d)\n', fam{f}, b(2), b(3), b(4), b(6), b(7), b(8), numel(sel));
    selA = find(ok & rows(:, 1) == f);
    [~, ia] = min(rows(selA, 7));
    ba = rows(selA(ia), :);
    S.bestAcc{f} = ba;
    say(fid, 'lowest acc %-8s: params [%g %g %g]  IAE %.4f accRMS %.3f uRMS %.2f\n', fam{f}, ba(2), ba(3), ba(4), ba(6), ba(7), ba(8));
end
S.afcsd = [msd.IAE msd.acc_rms msd.u_rms];
% validation of best on bump / ISO
Cl = qc_lqr_design(Pc, struct('qz', S.best{1}(2), 'qa', S.best{1}(3), 'r', S.best{1}(4)));
Cs = qc_ctrl('skyhook'); Cs.csky = S.best{2}(2); Cs.ksky = S.best{2}(3); Cs.kp = S.best{2}(4);
Rb = qc_road('bump', 0.05, 2.5, 20 / 3.6, 3); Ri = qc_road('iso8608', 'C', 15, 1);
for q = 1:2
    if q == 1, R = Rb; T = 8; nm = 'bump'; else, R = Ri; T = 20; nm = 'ISO'; end
    for j = 1:2
        if j == 1, C = Cl; n2 = 'LQR*'; else, C = Cs; n2 = 'Skyhook*'; end
        m = runm(Pc, R, C, T);
        say(fid, '%s %-9s peak %.1f mm accMAX %.2f tyre %.2f sat %.1f%% uRMS %.2f\n', nm, n2, 1e3 * m.peak, m.acc_max, m.tire_ratio_max, 100 * m.sat_frac, m.u_rms);
    end
end
save(fullfile(out, 'part3.mat'), 'S');
end

%% ---------------------------------------------------------------------------
function part4(out, fid)
Pc = qc_params('alleyne-cal');
R10 = qc_road('case', 10);
P3 = load(fullfile(out, 'part3.mat')); S3 = P3.S;
Cl = qc_lqr_design(Pc, struct('qz', S3.best{1}(2), 'qa', S3.best{1}(3), 'r', S3.best{1}(4)));
Cs = qc_ctrl('skyhook'); Cs.csky = S3.best{2}(2); Cs.ksky = S3.best{2}(3); Cs.kp = S3.best{2}(4);
names = {'AFC', 'AFC-SD', 'LQR (tuned)', 'Skyhook (tuned)', 'BSC', 'PID'};
cs = {qc_ctrl('afc', 'A'), sd(qc_ctrl('afc', 'A')), Cl, Cs, qc_ctrl('bsc', 'A'), qc_ctrl('pid', 'A')};
N = 200;
U = qc_kronecker(N, 7);
nc = numel(cs);
M.IAE = nan(N, nc); M.u = M.IAE; M.viol = M.IAE; M.acc = M.IAE; M.div = false(N, nc); M.rho = nan(N, 2);
for i = 1:N
    Pi = Pc;
    Pi.mech.ms = Pc.mech.ms * (0.85 + 0.30 * U(i, 1));
    Pi.mech.ks = Pc.mech.ks * (0.80 + 0.40 * U(i, 2));
    Pi.mech.bs = Pc.mech.bs * (0.70 + 0.60 * U(i, 3));
    Pi.mech.kt = Pc.mech.kt * (0.90 + 0.20 * U(i, 4));
    Pi.act.Kv = Pc.act.Kv * (0.70 + 0.60 * U(i, 5));
    Pi.act.tau = Pc.act.tau * 2 ^ (2 * U(i, 6) - 1);
    Pi.act.beta = Pc.act.beta * 2 ^ (2 * U(i, 7) - 1);
    for j = 1:nc
        r = qc_simulate(Pi, R10, cs{j});
        M.IAE(i, j) = r.metrics.IAE; M.u(i, j) = r.metrics.u_rms;
        M.viol(i, j) = r.metrics.ppf_viol; M.acc(i, j) = r.metrics.acc_rms; M.div(i, j) = r.diverged;
    end
    M.rho(i, 1) = qc_linearize(Pi, cs{1}).rho;
    M.rho(i, 2) = qc_linearize(Pi, cs{2}).rho;
end
say(fid, '== Monte Carlo, N=%d plants ==\n', N);
for j = 1:nc
    kept = nnz(M.viol(:, j) < 1e-6 & ~M.div(:, j));
    p = kept / N; z = 1.96;
    den = 1 + z^2 / N; cen = (p + z^2 / (2 * N)) / den; hw = z * sqrt(p * (1 - p) / N + z^2 / (4 * N^2)) / den;
    q = prctile(M.IAE(:, j), [5 50 95]);
    say(fid, '%-16s kept %3d/%d (%.1f%%, 95%% CI %.1f-%.1f%%)  IAE p5/50/95 %.3f/%.3f/%.3f  uRMS med %.2f  acc med %.3f  diverged %d\n', ...
        names{j}, kept, N, 100 * p, 100 * (cen - hw), 100 * (cen + hw), q(1), q(2), q(3), median(M.u(:, j)), median(M.acc(:, j)), nnz(M.div(:, j)));
    M.kept(j) = kept; M.ci(j, :) = [cen - hw, cen + hw]; M.q(j, :) = q;
end
say(fid, 'sampled loop stable (rho<1): AFC %d/%d, AFC-SD %d/%d\n', nnz(M.rho(:, 1) < 1), N, nnz(M.rho(:, 2) < 1), N);
M.names = names;
save(fullfile(out, 'part4.mat'), 'M');
end

%% ---------------------------------------------------------------------------
function part5(out, fid)
Pc = qc_params('alleyne-cal');
R10 = qc_road('case', 10);
P3 = load(fullfile(out, 'part3.mat')); S3 = P3.S;
Cl = qc_lqr_design(Pc, struct('qz', S3.best{1}(2), 'qa', S3.best{1}(3), 'r', S3.best{1}(4)));
Cs = qc_ctrl('skyhook'); Cs.csky = S3.best{2}(2); Cs.ksky = S3.best{2}(3); Cs.kp = S3.best{2}(4);
fs = [0.5 4 5 6 8];
items = {};
items(end + 1, :) = {'Passive', qc_ctrl('passive')};
items(end + 1, :) = {'AFC', qc_ctrl('afc', 'A')};
items(end + 1, :) = {'AFC-SD', sd(qc_ctrl('afc', 'A'))};
for m1 = [0.025 0.035 0.05]
    C = sd(qc_ctrl('afc', 'A')); C.muinf(1) = m1;
    items(end + 1, :) = {sprintf('AFC-SD, \\mu_{1\\infty}=%g', m1), C}; %#ok<AGROW>
end
items(end + 1, :) = {'LQR (tuned)', Cl};
items(end + 1, :) = {'Skyhook (tuned)', Cs};
say(fid, '== comfort/bound trade-off: sampled-nonlinear gains ==\n');
T = [];
for i = 1:size(items, 1)
    G = qc_sine_gain(Pc, items{i, 2}, fs, 0.005);
    m = runm(Pc, R10, items{i, 2});
    T(end + 1, :) = [G.zs(1) mean(G.acc(2:end)) m.IAE m.acc_rms m.u_rms 1e3 * m.ppf_viol]; %#ok<AGROW>
    say(fid, '%-28s |zs/zr|(0.5Hz) %.3f  mean|as/zr|(4-8Hz) %.1f  Case10 IAE %.3f accRMS %.3f uRMS %.2f viol %.1f mm\n', ...
        items{i, 1}, T(end, 1), T(end, 2), T(end, 3), T(end, 4), T(end, 5), T(end, 6));
end
S.names = items(:, 1); S.T = T;
save(fullfile(out, 'part5.mat'), 'S');
end

%% ---------------------------------------------------------------------------
function part6(out, fid)
ref = qc_paper_ref();
tgt = [ref.IAE(1), ref.ITAE(1), ref.ITSE(1), ref.u_rms_approx(1)];
R10 = qc_road('case', 10);
Kv = logspace(log10(1e-4), log10(1.2e-3), 13);
tau = logspace(log10(0.003), log10(0.12), 13);
J = nan(numel(tau), numel(Kv)); RHO = J; U = J;
for a = 1:numel(tau)
    for b = 1:numel(Kv)
        P = qc_params('alleyne'); P.act.tau = tau(a); P.act.Kv = Kv(b);
        r = qc_simulate(P, R10, qc_ctrl('afc', 'A'));
        m = r.metrics;
        if ~m.diverged
            J(a, b) = mean(abs(log([m.IAE, m.ITAE, m.ITSE, m.u_rms] ./ tgt)));
            U(a, b) = m.u_rms;
        end
        RHO(a, b) = qc_linearize(P, qc_ctrl('afc', 'A')).rho;
    end
end
[jm, idx] = min(J(:));
[ia, ib] = ind2sub(size(J), idx);
say(fid, '== identifiability of (Kv, tau) from the printed Case-10 indices ==\n');
say(fid, 'best J=%.4f at Kv=%.2e, tau=%.4f\n', jm, Kv(ib), tau(ia));
for thr = [0.05 0.075 0.10]
    say(fid, 'cells with J <= %.3f: %d of %d; Kv range %.1e-%.1e, tau range %.3f-%.3f\n', thr, nnz(J <= thr), numel(J), ...
        min(Kv(any(J <= thr, 1))), max(Kv(any(J <= thr, 1))), min(tau(any(J <= thr, 2))), max(tau(any(J <= thr, 2))));
end
say(fid, 'among cells with J<=0.075: rho range %.3f-%.3f\n', min(RHO(J <= 0.075)), max(RHO(J <= 0.075)));
S.Kv = Kv; S.tau = tau; S.J = J; S.RHO = RHO; S.U = U;
save(fullfile(out, 'part6.mat'), 'S');
end
