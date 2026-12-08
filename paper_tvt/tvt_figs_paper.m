function tvt_figs_paper()
%TVT_FIGS_PAPER Every data figure of the TVT manuscript, with legends and one
%   naming/colour scheme for all methods. Reads paper_v3/results/*.mat and
%   writes figs/*.pdf (+png). Run from MATLAB:  tvt_figs_paper
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(fullfile(root, 'afc2'));
res = fullfile(root, 'paper_v3', 'results');
out = fullfile(here, 'figs');

% ---- one name and one colour per method, used in every figure ----------------
N.afc = 'AFC (baseline)';  C.afc = [0.000 0.396 0.502];   % teal
N.sd = 'AFC-SD';           C.sd = [0.880 0.470 0.040];    % orange (offline design)
N.aw = 'AFC-AW';           C.aw = [0.470 0.720 0.300];    % light green
N.awp = 'AFC-AW-P';        C.awp = [0.120 0.520 0.220];   % green
N.prop = 'AFC-SD-AW-P (proposed)'; C.prop = [0.550 0.200 0.650]; % violet
N.pas = 'Passive';         C.pas = [0.55 0.55 0.55];
N.lqr = 'LQR*';            C.lqr = [0.20 0.40 0.85];
N.sky = 'Skyhook*';        C.sky = [0.85 0.65 0.10];
N.bsc = 'BSC';             C.bsc = [0.60 0.38 0.22];
N.pid = 'PID';             C.pid = [0.37 0.37 0.59];
C.bnd = [0.75 0.12 0.12];  % envelope / stability limit
C.road = [0 0 0];

S1 = getfield(load(fullfile(res, 'part1.mat')), 'S');
S2 = getfield(load(fullfile(res, 'part2.mat')), 'S');
cur = getfield(load(fullfile(res, 'part_curve.mat')), 'cur');
S5 = getfield(load(fullfile(res, 'part5.mat')), 'S');
S6 = getfield(load(fullfile(res, 'part6.mat')), 'S');
M = getfield(load(fullfile(res, 'part4.mat')), 'M');
Pc = qc_params('alleyne-cal');
Cafc = qc_ctrl('afc', 'A');
Csd = Cafc; Csd.k(3) = 0.25 * Csd.k(3);

%% Fig. 3: sampled-data stability against the lag, and eigenvalues --------------
taus = [0.003 0.005 0.01 0.02 1/30 0.05 0.075 0.1];
rA = zeros(size(taus)); rS = rA;
for i = 1:numel(taus)
    Pt = Pc; Pt.act.tau = taus(i);
    L = qc_linearize(Pt, Cafc); rA(i) = L.rho;
    L = qc_linearize(Pt, Csd);  rS(i) = L.rho;
end
LA = qc_linearize(Pc, Cafc); LS = qc_linearize(Pc, Csd);
f = newfig(7.1, 2.5);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
h1 = plot(ax, 1e3 * taus, rA, '-o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'LineWidth', 1.4, 'MarkerSize', 4);
h2 = plot(ax, 1e3 * taus, rS, '-s', 'Color', C.sd, 'MarkerFaceColor', C.sd, 'LineWidth', 1.4, 'MarkerSize', 4);
h3 = plot(ax, [2.5 120], [1 1], '--', 'Color', C.bnd, 'LineWidth', 1);
h4 = plot(ax, [1e3 / 30 1e3 / 30], [0.8 3.2], ':', 'Color', [0.3 0.3 0.3], 'LineWidth', 1);
set(ax, 'XScale', 'log'); xlim(ax, [2.5 120]); ylim(ax, [0.8 3.2]);
xlabel(ax, 'valve/sensing lag \tau (ms)'); ylabel(ax, 'spectral radius \rho of the 50 Hz loop');
legend(ax, [h1 h2 h3 h4], {N.afc, N.sd, 'stability limit \rho = 1', 'identified \tau = 33 ms'}, ...
    'Location', 'northeast', 'Box', 'off', 'FontSize', 7);
title(ax, '(a) spectral radius against the lag', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal');
th = linspace(0, 2 * pi, 200);
h1 = plot(ax, cos(th), sin(th), '--', 'Color', C.bnd, 'LineWidth', 1);
h2 = plot(ax, real(LA.eig_d), imag(LA.eig_d), 'o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'MarkerSize', 5);
h3 = plot(ax, real(LS.eig_d), imag(LS.eig_d), 's', 'Color', C.sd, 'MarkerFaceColor', 'none', 'LineWidth', 1.2, 'MarkerSize', 6);
xlim(ax, [-1.4 1.6]); ylim(ax, [-1.4 1.4]);
xlabel(ax, 'Re(z)'); ylabel(ax, 'Im(z)');
legend(ax, [h2 h3 h1], {sprintf('%s, \\rho = %.2f', N.afc, LA.rho), sprintf('%s, \\rho = %.2f', N.sd, LS.rho), 'unit circle'}, ...
    'Location', 'eastoutside', 'Box', 'off', 'FontSize', 7);
title(ax, '(b) closed-loop eigenvalues (\tau = 33 ms)', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_stability'));

%% Fig. 4: identifiability map --------------------------------------------------
f = newfig(7.1, 2.45);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
lk = log10(S6.Kv); lt = log10(1e3 * S6.tau);
ax = nexttile(tl); hold(ax, 'on');
imagesc(ax, lk, lt, log10(min(S6.J, 0.6))); set(ax, 'YDir', 'normal');
[~, hJ] = contour(ax, lk, lt, S6.J, [0.075 0.075], 'k', 'LineWidth', 1.4);
hS = plot(ax, log10(5e-4), log10(1e3 / 30), 'p', 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'MarkerSize', 9);
cb = colorbar(ax); cb.Label.String = 'log_{10} J  (fit error)'; colormap(ax, flipud(gray(256)) * 0.85 + 0.15);
xlabel(ax, 'log_{10} K_v  (K_v in m/V)'); ylabel(ax, 'log_{10} \tau  (\tau in ms)');
axis(ax, 'tight');
legend(ax, [hJ hS], {'good fit, J \leq 0.075', 'identified point'}, 'Location', 'southwest', 'FontSize', 7, ...
    'Color', 'w', 'EdgeColor', [0.7 0.7 0.7]);
title(ax, '(a) fit to the reported indices', 'FontWeight', 'normal'); tidy(ax); grid(ax, 'off');
ax = nexttile(tl); hold(ax, 'on');
imagesc(ax, lk, lt, min(S6.RHO, 3)); set(ax, 'YDir', 'normal');
[~, hR] = contour(ax, lk, lt, S6.RHO, [1 1], 'Color', C.bnd, 'LineWidth', 1.6);
[~, hJ] = contour(ax, lk, lt, S6.J, [0.075 0.075], 'k', 'LineWidth', 1.4);
cb = colorbar(ax); cb.Label.String = '\rho of the 50 Hz AFC loop'; colormap(ax, flipud(gray(256)) * 0.85 + 0.15);
xlabel(ax, 'log_{10} K_v  (K_v in m/V)'); ylabel(ax, 'log_{10} \tau  (\tau in ms)');
axis(ax, 'tight');
legend(ax, [hR hJ], {'stability limit \rho = 1', 'good fit, J \leq 0.075'}, 'Location', 'southwest', 'FontSize', 7, ...
    'Color', 'w', 'EdgeColor', [0.7 0.7 0.7]);
title(ax, '(b) loop stability on the same grid', 'FontWeight', 'normal'); tidy(ax); grid(ax, 'off');
qc_save_fig(f, fullfile(out, 'fig_ident'));

%% Fig. 5: inner-gain design -----------------------------------------------------
f = newfig(7.1, 2.45);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
h1 = plot(ax, S1.sc, S1.rho, '-', 'Color', [0.25 0.25 0.25], 'LineWidth', 1.4);
h2 = plot(ax, [0.01 1.2], [1 1], '--', 'Color', C.bnd, 'LineWidth', 1);
h3 = plot(ax, 1, S1.rho(end), 'o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'MarkerSize', 6);
h4 = plot(ax, 0.25, S1.rho_sd, 's', 'Color', C.sd, 'MarkerFaceColor', C.sd, 'MarkerSize', 7);
set(ax, 'XScale', 'log'); xlim(ax, [0.01 1.2]); ylim(ax, [0.85 1.3]);
xlabel(ax, 'inner-gain scale \sigma'); ylabel(ax, 'spectral radius \rho');
legend(ax, [h1 h2 h3 h4], {'\rho(\sigma)', '\rho = 1', [N.afc ', \sigma = 1'], [N.sd ', \sigma = 0.25']}, ...
    'Location', 'northwest', 'Box', 'off', 'FontSize', 6.5);
title(ax, '(a) 50 Hz loop vs inner gain', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
h1 = plot(ax, cur(:, 2), cur(:, 3), '-o', 'Color', [0.25 0.25 0.25], 'MarkerSize', 3.5, 'MarkerFaceColor', [0.25 0.25 0.25]);
h2 = plot(ax, [1 1], [150 1350], '--', 'Color', C.bnd, 'LineWidth', 1);
h3 = plot(ax, [0.85 1.25], [246 246], ':', 'Color', C.pas, 'LineWidth', 1.5);
h4 = plot(ax, cur(end, 2), cur(end, 3), 'o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'MarkerSize', 6);
i25 = find(cur(:, 1) == 0.25);
h5 = plot(ax, cur(i25, 2), cur(i25, 3), 's', 'Color', C.sd, 'MarkerFaceColor', C.sd, 'MarkerSize', 7);
xlim(ax, [0.88 1.23]); ylim(ax, [150 1350]);
xlabel(ax, 'spectral radius \rho');
ylabel(ax, 'mean 4-8 Hz acc. gain (s^{-2})');
lg = legend(ax, [h1 h4 h5 h3 h2], {'\sigma sweep', N.afc, N.sd, N.pas, '\rho = 1'}, ...
    'Location', 'northeast', 'Box', 'off', 'FontSize', 6.5);
lg.ItemTokenSize = [12 8];
title(ax, '(b) stability vs comfort', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
tk = S1.flat.t <= 8;
h1 = plot(ax, S1.flat.t(tk), 1e3 * S1.flat.zA(tk), 'Color', C.afc, 'LineWidth', 1.1);
h2 = plot(ax, S1.flat.t(tk), 1e3 * S1.flat.zS(tk), 'Color', C.sd, 'LineWidth', 1.6);
xlim(ax, [0 8]); ylim(ax, [-1.1 1.4]);
xlabel(ax, 'time (s)'); ylabel(ax, 'body displacement z_s (mm)');
legend(ax, [h1 h2], {[N.afc ': limit cycle'], [N.sd ': decays']}, 'Location', 'northeast', 'Box', 'off', 'FontSize', 6.5);
title(ax, '(c) flat road, 1 mm initial offset', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_sd'));

%% Fig. 7: bump, baseline against the proposed designs ---------------------------
bA = S1.bump.AFC; bS = S1.bump.SDAW; bP = S2.bumpP;
sel = bA.t >= 2.8 & bA.t <= 5.5;
f = newfig(7.1, 2.6);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
hr = plot(ax, bA.t(sel), 1e3 * bA.zr(sel), ':', 'Color', C.road, 'LineWidth', 1.3);
he = plot(ax, bA.t(sel), 1e3 * bA.mu1(sel), '--', 'Color', C.bnd); plot(ax, bA.t(sel), -1e3 * bA.mu1(sel), '--', 'Color', C.bnd);
ha = plot(ax, bA.t(sel), 1e3 * bA.x(1, sel), 'Color', C.afc, 'LineWidth', 1.2);
hp = plot(ax, bP.t(sel), 1e3 * bP.x(1, sel), 'Color', C.awp, 'LineWidth', 1.7);
hs = plot(ax, bS.t(sel), 1e3 * bS.x(1, sel), 'Color', C.prop, 'LineWidth', 1.7);
xlim(ax, [2.8 5.5]); ylim(ax, [-55 62]);
xlabel(ax, 'time (s)'); ylabel(ax, 'body displacement z_s (mm)');
title(ax, '(a) body displacement', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
stairs(ax, bA.t(sel), bA.u(sel), 'Color', C.afc, 'LineWidth', 0.9);
stairs(ax, bP.t(sel), bP.u(sel), 'Color', C.awp, 'LineWidth', 1.3);
stairs(ax, bS.t(sel), bS.u(sel), 'Color', C.prop, 'LineWidth', 1.5);
hv = plot(ax, [2.8 5.5], [5 5], ':', 'Color', [0.3 0.3 0.3], 'LineWidth', 1); plot(ax, [2.8 5.5], [-5 -5], ':', 'Color', [0.3 0.3 0.3], 'LineWidth', 1);
xlim(ax, [2.8 5.5]); ylim(ax, [-6.5 6.5]);
xlabel(ax, 'time (s)'); ylabel(ax, 'valve command u (V)');
title(ax, '(b) valve command', 'FontWeight', 'normal'); tidy(ax);
lg = legend(ax, [hr he ha hp hs hv], {'road z_r', 'envelope \pm\mu_1', N.afc, N.awp, N.prop, 'rail \pm V_{max}'}, ...
    'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 7, 'NumColumns', 6);
lg.Layout.Tile = 'north';
qc_save_fig(f, fullfile(out, 'fig_fixed_bump'));

%% Fig. 8: envelope relaxation on the bump --------------------------------------
sel = bP.t >= 2.9 & bP.t <= 5.0; t = bP.t(sel);
f = newfig(7.1, 2.55);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
mu0 = 1e3 * bP.mu1(sel);
hr = plot(ax, t, 1e3 * bP.zr(sel), ':', 'Color', C.road, 'LineWidth', 1.2);
he = plot(ax, t, mu0, '--', 'Color', C.bnd); plot(ax, t, -mu0, '--', 'Color', C.bnd);
hx = plot(ax, t, 1e3 * bS.mu(1, sel), '-', 'Color', [C.prop 0.5], 'LineWidth', 0.9);
plot(ax, t, -1e3 * bS.mu(1, sel), '-', 'Color', [C.prop 0.5], 'LineWidth', 0.9);
hp = plot(ax, t, 1e3 * bP.x(1, sel), 'Color', C.awp, 'LineWidth', 1.5);
hs = plot(ax, t, 1e3 * bS.x(1, sel), 'Color', C.prop, 'LineWidth', 1.5);
xlim(ax, [2.9 5.0]); ylim(ax, [-60 60]);
xlabel(ax, 'time (s)'); ylabel(ax, 'body displacement z_s (mm)');
title(ax, '(a) displacement and envelopes', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
plot(ax, t, bP.rho(sel), 'Color', C.awp, 'LineWidth', 1.6);
plot(ax, t, bS.rho(sel), 'Color', C.prop, 'LineWidth', 1.6);
xlim(ax, [2.9 5.0]); ylim(ax, [0 2.2]);
xlabel(ax, 'time (s)'); ylabel(ax, 'relaxation state \lambda');
title(ax, '(b) relaxation state \lambda(t)', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
plot(ax, t, max(abs(bP.zeta(:, sel)), [], 1), 'Color', C.awp, 'LineWidth', 1.3);
plot(ax, t, max(abs(bS.zeta(:, sel)), [], 1), 'Color', C.prop, 'LineWidth', 1.3);
hz = plot(ax, [2.9 5.0], [0.9 0.9], ':', 'Color', [0.2 0.2 0.2], 'LineWidth', 1.1);
hb = plot(ax, [2.9 5.0], [1 1], '-.', 'Color', C.bnd, 'LineWidth', 1);
xlim(ax, [2.9 5.0]); ylim(ax, [0 1.1]);
xlabel(ax, 'time (s)'); ylabel(ax, 'largest relaxed error max_i |\zeta_i|');
title(ax, '(c) largest relaxed error', 'FontWeight', 'normal'); tidy(ax);
lg = legend(ax, [hr he hx hp hs hz hb], {'road z_r', 'nominal \pm\mu_1', 'relaxed \pm\mu_1(1+\lambda), proposed', ...
    N.awp, N.prop, '\zeta_{max} = 0.9', 'barrier \zeta = 1'}, 'Orientation', 'horizontal', 'Box', 'off', ...
    'FontSize', 7, 'NumColumns', 4);
lg.Layout.Tile = 'north';
qc_save_fig(f, fullfile(out, 'fig_relax'));

%% Fig. 9: checks of the theorem -------------------------------------------------
a = S2.FP.paperK3_216; b = S2.FP.SDK3_54;
f = newfig(7.1, 2.4);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
h1 = plot(ax, a.q, a.zeta, 'Color', C.aw, 'LineWidth', 1.6);
h2 = plot(ax, b.q, b.zeta, 'Color', C.prop, 'LineWidth', 1.6);
h3 = plot(ax, [0 6], [1 1], '-.', 'Color', C.bnd, 'LineWidth', 1);
xlim(ax, [0 6]); ylim(ax, [0 1.1]);
xlabel(ax, 'frozen error / nominal envelope  e_3/\mu_3'); ylabel(ax, 'equilibrium relaxed error \zeta_3^*');
legend(ax, [h1 h2 h3], {'k_3 = 216 (AFC-AW)', '\sigma k_3 = 54 (proposed)', 'barrier \zeta = 1'}, ...
    'Location', 'east', 'Box', 'off', 'FontSize', 6.5);
title(ax, '(a) barrier never reached', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
h1 = plot(ax, a.q, 1 + a.rho, 'Color', C.aw, 'LineWidth', 1.6);
h2 = plot(ax, b.q, 1 + b.rho, 'Color', C.prop, 'LineWidth', 1.6);
h3 = plot(ax, [0 6], [1 7], ':', 'Color', [0.3 0.3 0.3], 'LineWidth', 1.1);
set(ax, 'YScale', 'log'); xlim(ax, [0 6]); ylim(ax, [0.9 80]);
xlabel(ax, 'e_3/\mu_3'); ylabel(ax, 'envelope factor 1+\lambda^*');
legend(ax, [h1 h2 h3], {'k_3 = 216 (AFC-AW)', '\sigma k_3 = 54 (proposed)', 'lower bound 1+\lambda = e_3/\mu_3'}, ...
    'Location', 'northwest', 'Box', 'off', 'FontSize', 6.5);
title(ax, '(b) equilibrium widening', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
sel = S2.t >= 2.9 & S2.t <= 4.6;
h1 = plot(ax, S2.t(sel), min(abs(S2.zetaA(1, sel)), 3), 'Color', C.afc, 'LineWidth', 1.2);
h2 = plot(ax, S2.t(sel), max(abs(S2.zetaW(:, sel)), [], 1), '--', 'Color', C.aw, 'LineWidth', 1.5);
h3 = plot(ax, S2.bumpP.t(sel), max(abs(S2.bumpP.zeta(:, sel)), [], 1), 'Color', C.awp, 'LineWidth', 1.4);
h4 = plot(ax, [2.9 4.6], [1 1], '-.', 'Color', C.bnd, 'LineWidth', 1);
xlim(ax, [2.9 4.6]); ylim(ax, [0 4.2]);
xlabel(ax, 'time (s)'); ylabel(ax, 'normalised error');
legend(ax, [h1 h2 h3 h4], {[N.afc ', |\zeta_1| unclipped'], [N.aw ', max_i |\zeta_i|'], [N.awp ', max_i |\zeta_i|'], 'barrier \zeta = 1'}, ...
    'Location', 'north', 'Box', 'off', 'FontSize', 6.5);
title(ax, '(c) 50 mm bump', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_awtheory'));

%% Fig. 10: Monte Carlo ---------------------------------------------------------
names = {N.afc, N.sd, N.lqr, N.sky, N.bsc, N.pid};
cols = [C.afc; C.sd; C.lqr; C.sky; C.bsc; C.pid];
nc = numel(names);
f = newfig(7.1, 2.3);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
for i = 1:nc
    p = 100 * M.kept(i) / size(M.IAE, 1);
    barh(ax, i, p, 0.7, 'FaceColor', cols(i, :), 'EdgeColor', 'none');
    hci = plot(ax, 100 * M.ci(i, :), [i i], 'k-', 'LineWidth', 1.2);
    text(ax, max(p, 100 * M.ci(i, 2)) + 1.5, i, sprintf('%.1f%%', p), 'FontSize', 7.5, 'VerticalAlignment', 'middle');
end
set(ax, 'YTick', 1:nc, 'YTickLabel', names, 'YDir', 'reverse'); xlim(ax, [0 118]); ylim(ax, [0.5 nc + 1.4]);
xlabel(ax, 'plants with |z_s| < \mu_1 throughout (%)');
legend(ax, hci, '95% Wilson interval', 'Location', 'southeast', 'Box', 'off', 'FontSize', 7);
title(ax, '(a) prescribed bound kept, 200 plants', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
for i = 1:nc
    hr = plot(ax, [M.q(i, 1) M.q(i, 3)], [i i], '-', 'Color', cols(i, :), 'LineWidth', 3);
    hm = plot(ax, M.q(i, 2), i, 'o', 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'MarkerSize', 5);
end
set(ax, 'YTick', 1:nc, 'YTickLabel', names, 'YDir', 'reverse', 'XScale', 'log'); xlim(ax, [0.08 1.2]); ylim(ax, [0.5 nc + 1.4]);
xlabel(ax, 'IAE of z_s (m s)');
legend(ax, [hr hm], {'5th-95th percentile', 'median'}, 'Location', 'southeast', 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 7);
title(ax, '(b) IAE spread, 200 plants', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_mc'));

%% Fig. 11: comfort against bound ----------------------------------------------
T = S5.T;   % rows: passive, AFC, AFC-SD, AFC-SD mu=0.025/0.035/0.05, LQR*, Skyhook*
f = newfig(3.45, 2.6);
ax = axes(f); hold(ax, 'on');
h1 = plot(ax, T(1, 1), T(1, 2), 'o', 'Color', C.pas, 'MarkerFaceColor', C.pas, 'MarkerSize', 6);
h2 = plot(ax, T(2, 1), T(2, 2), 'o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'MarkerSize', 6);
h3 = plot(ax, T(3, 1), T(3, 2), 's', 'Color', C.sd, 'MarkerFaceColor', C.sd, 'MarkerSize', 6.5);
h4 = plot(ax, T(3:6, 1), T(3:6, 2), '--s', 'Color', C.sd, 'MarkerFaceColor', 'w', 'MarkerSize', 5, 'LineWidth', 1);
uistack(h3, 'top');
h5 = plot(ax, T(7, 1), T(7, 2), 'd', 'Color', C.lqr, 'MarkerFaceColor', C.lqr, 'MarkerSize', 6);
h6 = plot(ax, T(8, 1), T(8, 2), '^', 'Color', C.sky * 0.85, 'MarkerFaceColor', C.sky, 'MarkerSize', 6);
xlim(ax, [0 1.35]); ylim(ax, [0 1300]);
xlabel(ax, 'low-frequency gain |z_s/z_r| at 0.5 Hz');
ylabel(ax, 'mean 4-8 Hz acc. gain (s^{-2})');
legend(ax, [h1 h2 h3 h4 h5 h6], {N.pas, N.afc, N.sd, [N.sd ', \mu_{1\infty} = 0.025 to 0.05 m'], N.lqr, N.sky}, ...
    'Location', 'east', 'Box', 'on', 'EdgeColor', [.85 .85 .85], 'FontSize', 6.5);
tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_comfort'));

close all;
fprintf('TVT paper figures written to %s\n', out);
end

function f = newfig(wIn, hIn)
f = figure('Visible', 'off', 'Units', 'inches', 'Position', [1 1 wIn hIn], 'Color', 'w', ...
    'PaperUnits', 'inches', 'PaperSize', [wIn hIn]);
end

function tidy(ax)
set(ax, 'FontSize', 8, 'LineWidth', 0.6, 'Box', 'off', 'TickDir', 'out', 'Layer', 'top');
grid(ax, 'on'); ax.GridAlpha = 0.15; ax.MinorGridAlpha = 0.08; ax.Title.FontSize = 8.5;
end
