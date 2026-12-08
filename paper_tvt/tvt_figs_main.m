function tvt_figs_main()
%MAKE_PAPER_FIGURES Clean, uncluttered figures for the two-column paper.
%   Design rules: at most 3-4 curves per panel; chattering/saturated
%   controllers are shown as bars (summary metrics), not as overlaid time
%   series; time windows are zoomed to the event; direct labels instead of
%   large legends where possible.  Output: paper_v3/figs/*.pdf (+png).
here = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'paper_v3');
root = fileparts(here);
addpath(fullfile(root, 'afc2'));
out = fullfile(fileparts(mfilename('fullpath')), 'figs');
if ~exist(out, 'dir'), mkdir(out); end

C.afc = [0.000 0.396 0.502];   % teal
C.aw  = [0.150 0.600 0.250];   % green
C.bsc = [0.773 0.329 0.106];   % orange
C.pid = [0.369 0.369 0.588];   % purple
C.pas = [0.55 0.55 0.55];      % grey
C.sky = [0.85 0.65 0.10];      % gold
C.lqr = [0.20 0.40 0.85];      % blue
C.bnd = [0.70 0.13 0.13];      % bound red
C.paper = [0.15 0.15 0.15];

Pc = qc_params('alleyne-cal');
P1 = qc_params('v1-equivalent');
R10 = qc_road('case', 10);
Cafc = qc_ctrl('afc', 'A');

%% 1. Case 10: displacement and command -------------------------------------------
ra = qc_simulate(Pc, R10, Cafc);
rb = qc_simulate(Pc, R10, qc_ctrl('bsc', 'A'));
rp = qc_simulate(Pc, R10, qc_ctrl('passive'));
f = newfig(7.1, 2.5);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);
hold(ax, 'on');
plot(ax, ra.t, 1e3 * ra.mu1, '--', 'Color', C.bnd, 'LineWidth', 1);
plot(ax, ra.t, -1e3 * ra.mu1, '--', 'Color', C.bnd, 'LineWidth', 1);
plot(ax, rp.t, 1e3 * rp.x(1, :), 'Color', C.pas, 'LineWidth', 1.4);
plot(ax, ra.t, 1e3 * ra.x(1, :), 'Color', C.afc, 'LineWidth', 1.6);
xlim(ax, [0 10]); ylim(ax, [-70 70]);
xlabel(ax, 'Time (s)'); ylabel(ax, 'Body displacement z_s (mm)');
text(ax, 7.2, 14.5, '\mu_1(t)', 'Color', C.bnd, 'FontSize', 8, 'VerticalAlignment', 'bottom');
text(ax, 0.3, -60, 'passive', 'Color', C.pas, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.2, 30, 'AFC', 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
title(ax, '(a) AFC stays inside its bound', 'FontWeight', 'normal');
tidy(ax);
ax = nexttile(tl);
hold(ax, 'on');
sel = ra.t >= 4 & ra.t <= 6;
stairs(ax, rb.t(sel), rb.u(sel), 'Color', C.bsc, 'LineWidth', 1.1);
stairs(ax, ra.t(sel), ra.u(sel), 'Color', C.afc, 'LineWidth', 1.6);
yline(ax, 5, ':', 'Color', [0.3 0.3 0.3]); yline(ax, -5, ':', 'Color', [0.3 0.3 0.3]);
xlim(ax, [4 6]); ylim(ax, [-6 6]);
xlabel(ax, 'Time (s)'); ylabel(ax, 'Valve command u (V)');
text(ax, 4.05, 5.5, 'BSC: on the \pm5 V rail', 'Color', C.bsc, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 4.05, -5.5, sprintf('AFC: %.2f V RMS', ra.metrics.u_rms), 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
title(ax, '(b) command effort (zoom 4-6 s)', 'FontWeight', 'normal');
tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_case10'));

%% 2. Case 10 comparators as bars -------------------------------------------------
names = {'Passive', 'PID', 'BSC', 'AFC', 'AFC-SD', 'Skyhook*', 'LQR*'};
S3 = getfield(load(fullfile(here, 'results', 'part3.mat')), 'S');
Clqr = qc_lqr_design(Pc, struct('qz', S3.best{1}(2), 'qa', S3.best{1}(3), 'r', S3.best{1}(4)));
Csky = qc_ctrl('skyhook'); Csky.csky = S3.best{2}(2); Csky.ksky = S3.best{2}(3); Csky.kp = S3.best{2}(4);
Csd = Cafc; Csd.k(3) = Csd.k(3) * 0.25;
cs = {qc_ctrl('passive'), qc_ctrl('pid', 'A'), qc_ctrl('bsc', 'A'), Cafc, Csd, Csky, Clqr};
cols = [C.pas; C.pid; C.bsc; C.afc; [0.55 0.20 0.65]; C.sky; C.lqr];
M = zeros(numel(cs), 4);
for i = 1:numel(cs)
    r = qc_simulate(Pc, R10, cs{i});
    m = r.metrics;
    M(i, :) = [m.IAE, m.acc_rms, m.u_rms, 100 * m.sat_frac];
end
f = newfig(7.1, 2.3);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ttl = {'(a) IAE of z_s (m s), log', '(b) acceleration RMS (m/s^2), log', '(c) valve RMS (V)'};
for k = 1:3
    ax = nexttile(tl); hold(ax, 'on');
    for i = 1:numel(cs)
        barh(ax, i, M(i, k), 0.7, 'FaceColor', cols(i, :), 'EdgeColor', 'none');
        if k ~= 3
            text(ax, M(i, k), i, sprintf(' %.3g', M(i, k)), 'FontSize', 7, 'VerticalAlignment', 'middle');
        else
            lab = sprintf(' %.2f', M(i, k));
            if M(i, 4) > 1, lab = sprintf(' %.2f (%.0f%% sat.)', M(i, k), M(i, 4)); end
            text(ax, M(i, k), i, lab, 'FontSize', 7, 'VerticalAlignment', 'middle');
        end
    end
    set(ax, 'YTick', 1:numel(cs), 'YTickLabel', names, 'YDir', 'reverse');
    if k < 3, set(ax, 'XScale', 'log'); end
    if k == 1, xlim(ax, [0.03 3]); elseif k == 2, xlim(ax, [0.03 300]); else, xlim(ax, [0 6.8]); end
    if k > 1, set(ax, 'YTickLabel', []); end
    title(ax, ttl{k}, 'FontWeight', 'normal');
    tidy(ax);
end
qc_save_fig(f, fullfile(out, 'fig_comparators'));

%% 3. Effort/performance trade-off (from CSV, only the non-saturating part) ---------
T = rdcsv(fullfile(root, 'results', 'phase3', 'tradeoff_case10.csv'));
f = newfig(3.45, 2.7);
ax = axes(f); hold(ax, 'on');
isl = strcmp(T.family, 'LQR') & T.u_rms < 1.2;
iss = strcmp(T.family, 'Skyhook') & startsWith(T.setting, 'c=3000;');
[~, o] = sort(T.u_rms(isl)); Tl = T(isl, :); Tl = Tl(o, :);
plot(ax, Tl.u_rms, Tl.IAE, '-s', 'Color', C.lqr, 'MarkerFaceColor', C.lqr, 'MarkerSize', 4, 'LineWidth', 1.1);
Ts_ = T(iss, :); [~, o] = sort(Ts_.IAE, 'descend'); Ts_ = Ts_(o, :);
plot(ax, Ts_.u_rms, Ts_.IAE, '-^', 'Color', C.sky, 'MarkerFaceColor', C.sky, 'MarkerSize', 4, 'LineWidth', 1.1);
ia = strcmp(T.family, 'AFC') & strcmp(T.setting, 'k x1');
iq = strcmp(T.family, 'AFC') & strcmp(T.setting, 'k x0.25');
plot(ax, T.u_rms(iq), T.IAE(iq), 'o', 'Color', C.afc, 'MarkerSize', 5);
plot(ax, T.u_rms(ia), T.IAE(ia), 'o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'MarkerSize', 7);
set(ax, 'YScale', 'log'); xlim(ax, [0 1.1]); ylim(ax, [0.05 1.6]);
xlabel(ax, 'RMS valve voltage (V)'); ylabel(ax, 'IAE (m s)');
text(ax, T.u_rms(ia) + 0.04, T.IAE(ia) * 0.78, 'AFC (nominal gains)', 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, T.u_rms(iq) + 0.03, T.IAE(iq) * 1.0, 'AFC, 0.25x gains', 'Color', C.afc, 'FontSize', 7);
text(ax, 0.62, 0.062, 'LQR family', 'Color', C.lqr, 'FontSize', 8, 'FontWeight', 'bold', 'HorizontalAlignment', 'left');
text(ax, 0.30, 0.33, 'skyhook (c=3000, k varied)', 'Color', C.sky * 0.75, 'FontSize', 7.5, 'FontWeight', 'bold');
text(ax, 1.08, 1.45, {'saturating (off axis, 4.6-5 V):', 'AFC 0.5x/2x gains, BSC, PID'}, 'FontSize', 6.5, ...
    'HorizontalAlignment', 'right', 'Color', [0.3 0.3 0.3]);
tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_tradeoff'));

%% 4. Bump: AFC vs AFC-AW vs passive -----------------------------------------------
Rb = qc_road('bump', 0.05, 2.5, 20 / 3.6, 3);
bp = qc_simulate(Pc, Rb, qc_ctrl('passive'), struct('T', 8));
ba = qc_simulate(Pc, Rb, Cafc, struct('T', 8));
bw = qc_simulate(Pc, Rb, qc_ctrl('afc_aw', 'A'), struct('T', 8));
f = newfig(7.1, 2.7);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
sel = ba.t >= 2.8 & ba.t <= 5.5;
plot(ax, ba.t(sel), 1e3 * ba.mu1(sel), '--', 'Color', C.bnd);
plot(ax, ba.t(sel), -1e3 * ba.mu1(sel), '--', 'Color', C.bnd);
plot(ax, ba.t(sel), 1e3 * ba.zr(sel), ':', 'Color', 'k', 'LineWidth', 1.3);
plot(ax, bp.t(sel), 1e3 * bp.x(1, sel), 'Color', C.pas, 'LineWidth', 1.3);
plot(ax, ba.t(sel), 1e3 * ba.x(1, sel), 'Color', C.afc, 'LineWidth', 1.6);
plot(ax, bw.t(sel), 1e3 * bw.x(1, sel), 'Color', C.aw, 'LineWidth', 1.8);
xlim(ax, [2.8 5.5]); ylim(ax, [-55 60]);
xlabel(ax, 'Time (s)'); ylabel(ax, 'Body displacement z_s (mm)');
text(ax, 3.02, 53, 'road', 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 3.55, 56, 'passive', 'Color', C.pas, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 4.3, 54, 'AFC (baseline)', 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.82, 29, 'AFC-AW', 'Color', C.aw, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.83, -12, '\mu_1', 'Color', C.bnd, 'FontSize', 8, 'HorizontalAlignment', 'left');
title(ax, '(a) body displacement', 'FontWeight', 'normal');
tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
stairs(ax, ba.t(sel), ba.u(sel), 'Color', C.afc, 'LineWidth', 1.1);
stairs(ax, bw.t(sel), bw.u(sel), 'Color', C.aw, 'LineWidth', 1.8);
yline(ax, 5, ':', 'Color', [0.3 0.3 0.3]); yline(ax, -5, ':', 'Color', [0.3 0.3 0.3]);
xlim(ax, [2.8 5.5]); ylim(ax, [-6.5 6.5]);
xlabel(ax, 'Time (s)'); ylabel(ax, 'Valve command u (V)');
text(ax, 2.85, 5.8, sprintf('AFC: %.0f%% of samples saturated', 100 * ba.metrics.sat_frac), 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.85, -5.9, sprintf('AFC-AW: %.1f%% saturated', 100 * bw.metrics.sat_frac), 'Color', C.aw, 'FontSize', 8, 'FontWeight', 'bold');
title(ax, '(b) valve command', 'FontWeight', 'normal');
tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_bump'));

%% 5. Bump and ISO summary bars (from CSV) ------------------------------------------
B = rdcsv(fullfile(root, 'results', 'phase3', 'bump_iso_roads.csv'));
ctl = {'Passive', 'AFC', 'AFC-AW', 'Skyhook', 'LQR', 'PID'};
ccol = [C.pas; C.afc; C.aw; C.sky; C.lqr; C.pid];
roadsU = unique(B.road, 'stable');
rowT = {'Bump 50 mm, 20 km/h', 'ISO 8608 class C, 54 km/h'};
metr = {'peak_zs_m', 'acc_max', 'tire_load_ratio_max'};
mlab = {'peak |z_s| (mm)', 'peak acceleration (m/s^2)', 'tyre-load ratio (peak)'};
msc = [1e3 1 1];
f = newfig(7.1, 3.9);
tl = tiledlayout(f, 2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
for r = 1:2
    for k = 1:3
        ax = nexttile(tl); hold(ax, 'on');
        for i = 1:numel(ctl)
            v = B.(metr{k})(strcmp(B.road, roadsU{r}) & strcmp(B.controller, ctl{i})) * msc(k);
            barh(ax, i, v, 0.7, 'FaceColor', ccol(i, :), 'EdgeColor', 'none');
            text(ax, v, i, sprintf(' %.3g', v), 'FontSize', 7, 'VerticalAlignment', 'middle');
        end
        set(ax, 'YTick', 1:numel(ctl), 'YDir', 'reverse', 'YTickLabel', ctl);
        if k > 1, set(ax, 'YTickLabel', []); end
        if k == 3, xline(ax, 1, ':', 'Color', [0.3 0.3 0.3]); end
        xl = xlim(ax); xlim(ax, [0 xl(2) * 1.18]);
        if r == 1, title(ax, mlab{k}, 'FontWeight', 'normal'); else, xlabel(ax, mlab{k}); end
        if k == 1, ylabel(ax, rowT{r}, 'FontWeight', 'bold'); end
        tidy(ax);
    end
end
qc_save_fig(f, fullfile(out, 'fig_bump_iso_bars'));

%% 6. Hold-out across eight roads (grouped bars) -------------------------------------
S = rdcsv(fullfile(root, 'results', 'phase1', 'road_sweep.csv'));
pk = 3:10;
paperIAE = [0.083 0.085 0.088 0.102 0.100 0.127 0.150 0.122];
paperU = [0.45 0.42 0.42 0.47 0.50 0.58 0.68 0.50];
iaeB = zeros(1, 8); iaeA = zeros(1, 8); uB = zeros(1, 8); uA = zeros(1, 8);
for j = 1:8
    b = S(S.peaks == pk(j) & strcmp(S.controller, 'AFC (Case B)'), :);
    a = S(S.peaks == pk(j) & strcmp(S.controller, 'AFC (Case A)'), :);
    if pk(j) == 10, b = a; end
    b = b(1,:); a = a(1,:); iaeB(j) = b.IAE; uB(j) = b.u_rms; iaeA(j) = a.IAE; uA(j) = a.u_rms;
end
f = newfig(7.1, 2.4);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl);
bar(ax, pk, [paperIAE; iaeA; iaeB]', 0.85);
colormap(ax, [C.paper; C.afc; C.bsc]);
xlabel(ax, 'Road case (number of peaks)'); ylabel(ax, 'AFC IAE (m s)');
legend(ax, {'paper (approx.)', 'Case-A gains, all roads', 'paper gains (B for 3-9)'}, 'Location', 'northwest', 'Box', 'off', 'FontSize', 7);
ylim(ax, [0 0.34]);
title(ax, '(a) IAE', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl);
bar(ax, pk, [paperU; uA; uB]', 0.85);
colormap(ax, [C.paper; C.afc; C.bsc]);
xlabel(ax, 'Road case (number of peaks)'); ylabel(ax, 'AFC RMS valve voltage (V)');
title(ax, '(b) control effort', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_holdout'));

%% 7. Transformed error zeta_1: calibrated vs v1 ----------------------------------------
rv = qc_simulate(P1, R10, Cafc);
f = newfig(7.1, 2.3);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, ra.t, ra.zeta(1, :), 'Color', C.afc, 'LineWidth', 1.4);
yline(ax, 1, '--', 'Color', C.bnd); yline(ax, -1, '--', 'Color', C.bnd);
ylim(ax, [-2.2 2.2]); xlim(ax, [0 10]);
xlabel(ax, 'Time (s)'); ylabel(ax, '\zeta_1 = e_1/\mu_1');
text(ax, 0.3, 1.6, sprintf('max|\\zeta_1| = %.2f (<1)', max(abs(ra.zeta(1, :)))), 'FontSize', 8, 'Color', C.afc, 'FontWeight', 'bold');
title(ax, '(a) calibrated plant: Lemma 1 holds', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
z = rv.zeta(1, :); sat = abs(rv.u_raw') > rv.Vmax;
plot(ax, rv.t, z, 'Color', [0.35 0.35 0.35], 'LineWidth', 1.0);
plot(ax, rv.t(sat & abs(z) >= 1), z(sat & abs(z) >= 1), '.', 'Color', C.bnd, 'MarkerSize', 3);
yline(ax, 1, '--', 'Color', C.bnd); yline(ax, -1, '--', 'Color', C.bnd);
ylim(ax, [-2.7 2.2]); xlim(ax, [0 10]);
xlabel(ax, 'Time (s)');
text(ax, 0.3, -2.45, 'red: saturated samples with |\zeta_1| \geq 1', 'FontSize', 8, 'Color', C.bnd, 'FontWeight', 'bold');
title(ax, '(b) v1 plant: bound lost where valve saturates', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_lyapunov'));

%% 8. Sampled-data stability: rho vs lag, eigenvalues ---------------------------------------
taus = [0.003 0.01 0.02 1/30 0.05 0.1];
rho = zeros(size(taus));
for i = 1:numel(taus)
    Pt = Pc; Pt.act.tau = taus(i);
    L = qc_linearize(Pt, Cafc);
    rho(i) = L.rho;
end
L0 = qc_linearize(Pc, Cafc);
f = newfig(7.1, 2.6);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, 1e3 * taus, rho, '-o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'LineWidth', 1.4, 'MarkerSize', 4);
yline(ax, 1, '--', 'Color', C.bnd);
set(ax, 'XScale', 'log'); xlim(ax, [2.5 120]); ylim(ax, [0.9 3.2]);
xlabel(ax, 'Valve/sensing lag \tau (ms)'); ylabel(ax, 'Spectral radius \rho of 50 Hz loop');
text(ax, 3, 1.12, 'stable only below the dashed line', 'Color', C.bnd, 'FontSize', 8);
title(ax, '(a) unstable for every lag tried', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal');
th = linspace(0, 2 * pi, 200);
plot(ax, cos(th), sin(th), '--', 'Color', C.bnd);
plot(ax, real(L0.eig_d), imag(L0.eig_d), 'o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'MarkerSize', 5);
xlim(ax, [-1.4 1.4]); ylim(ax, [-1.4 1.4]);
xlabel(ax, 'Re'); ylabel(ax, 'Im');
title(ax, sprintf('(b) eigenvalues, identified plant (\\rho=%.2f)', L0.rho), 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_stability'));

%% 9. Frequency response (continuous linearisation) -----------------------------------------
Lafc = qc_linearize(Pc, Cafc);
a = Pc.act;
Lin = qc_lin_cont(Pc); LinP = qc_lin_cont(Pc, true);
n = Lin.n;
w = 2 * pi * logspace(-1, log10(25), 300);
Ks = {zeros(1, LinP.n), Lafc.K(1:n), -Clqr.K};
Ls = {LinP, Lin, Lin};
nm = {'passive', 'AFC', 'LQR'};
cc = {C.pas, C.afc, C.lqr};
Hz = zeros(3, numel(w)); Ha = Hz;
for i = 1:3
    L = Ls{i}; K = Ks{i};
    Acl = L.A + L.B * K; Ca = L.Ca + L.Da * K;
    for j = 1:numel(w)
        X = (1i * w(j) * eye(L.n) - Acl) \ L.E;
        Hz(i, j) = abs(L.Cz * X);
        Ha(i, j) = abs(Ca * X + L.Ea);
    end
end
fh = w / (2 * pi);
f = newfig(7.1, 2.6);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
for k = 1:2
    ax = nexttile(tl); hold(ax, 'on');
    H = Hz; if k == 2, H = Ha; end
    patch(ax, [4 8 8 4], [1e-3 1e-3 1e5 1e5], [0.9 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.7);
    for i = 1:3
        plot(ax, fh, H(i, :), 'Color', cc{i}, 'LineWidth', 1.5);
    end
    set(ax, 'XScale', 'log', 'YScale', 'log'); xlim(ax, [0.1 25]);
    xlabel(ax, 'Frequency (Hz)');
    if k == 1
        ylim(ax, [0.05 20]); ylabel(ax, '|z_s / z_r|');
        title(ax, '(a) body displacement transmissibility', 'FontWeight', 'normal');
        text(ax, 0.12, 0.13, 'AFC', 'Color', C.afc, 'FontWeight', 'bold', 'FontSize', 8);
        text(ax, 0.12, 1.2, 'passive', 'Color', C.pas, 'FontWeight', 'bold', 'FontSize', 8);
        text(ax, 0.12, 0.45, 'LQR', 'Color', C.lqr, 'FontWeight', 'bold', 'FontSize', 8);
    else
        ylim(ax, [0.5 3e3]); ylabel(ax, '|a_s / z_r| (s^{-2})');
        title(ax, '(b) acceleration transmissibility (4-8 Hz shaded)', 'FontWeight', 'normal');
    end
    tidy(ax);
end
qc_save_fig(f, fullfile(out, 'fig_freq'));
close all;
fprintf('Figures written to %s\n', out);
end

function f = newfig(wIn, hIn)
f = figure('Visible', 'off', 'Units', 'inches', 'Position', [1 1 wIn hIn], 'Color', 'w', ...
    'PaperUnits', 'inches', 'PaperSize', [wIn hIn]);
end

function tidy(ax)
set(ax, 'FontSize', 8, 'LineWidth', 0.6, 'Box', 'off', 'TickDir', 'out', 'Layer', 'top');
grid(ax, 'on');
ax.GridAlpha = 0.15; ax.MinorGridAlpha = 0.08;
ax.Title.FontSize = 8.5;
end

function T = rdcsv(p)
txt = fileread(p);
txt = regexprep(txt, 'c=(\d+),k=', 'c=$1;k=');
tmp = [tempname '.csv'];
fid = fopen(tmp, 'w'); fwrite(fid, txt); fclose(fid);
p = tmp;
opts = detectImportOptions(p, 'FileType', 'text', 'Delimiter', ',', 'NumHeaderLines', 0);
opts.VariableNamesLine = 1;
opts.DataLines = [2 Inf];
T = readtable(p, opts);
end
