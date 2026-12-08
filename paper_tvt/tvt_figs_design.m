function tvt_figs_design()
%MAKE_IMPROVEMENT_FIGURES Figures for the improvement studies (run_improvements parts 1-6).
here = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'paper_v3');
root = fileparts(here);
addpath(fullfile(root, 'afc2'));
res = fullfile(here, 'results'); out = fullfile(fileparts(mfilename('fullpath')), 'figs');
C.afc = [0.000 0.396 0.502]; C.aw = [0.150 0.600 0.250]; C.bsc = [0.773 0.329 0.106];
C.pid = [0.369 0.369 0.588]; C.pas = [0.55 0.55 0.55]; C.sky = [0.85 0.65 0.10];
C.lqr = [0.20 0.40 0.85]; C.bnd = [0.70 0.13 0.13]; C.sd = [0.55 0.20 0.65];

%% F1: stabilisation (sampled-data) ----------------------------------------------
S1 = getfield(load(fullfile(res, 'part1.mat')), 'S');
cur = getfield(load(fullfile(res, 'part_curve.mat')), 'cur');
f = newfig(7.1, 2.5);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, S1.sc, S1.rho, '-', 'Color', C.afc, 'LineWidth', 1.5);
yline(ax, 1, '--', 'Color', C.bnd);
plot(ax, 1, S1.rho(end), 'o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'MarkerSize', 5);
plot(ax, 0.25, S1.rho_sd, 's', 'Color', C.sd, 'MarkerFaceColor', C.sd, 'MarkerSize', 6);
set(ax, 'XScale', 'log'); xlim(ax, [0.01 1.2]); ylim(ax, [0.85 1.3]);
xlabel(ax, 'k_3 scale'); ylabel(ax, 'spectral radius \rho');
text(ax, 0.02, 1.015, 'unstable above', 'Color', C.bnd, 'FontSize', 7.5);
text(ax, 0.27, 0.91, 'AFC-SD (0.25)', 'Color', C.sd, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 0.55, 1.24, 'nominal (1.0)', 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
title(ax, '(a) 50 Hz loop vs inner gain', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
plot(ax, cur(:, 2), cur(:, 3), '-o', 'Color', [0.3 0.3 0.3], 'MarkerSize', 4, 'MarkerFaceColor', [0.3 0.3 0.3]);
xline(ax, 1, '--', 'Color', C.bnd); yline(ax, 246, ':', 'Color', C.pas, 'LineWidth', 1.2);
plot(ax, cur(end, 2), cur(end, 3), 'o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'MarkerSize', 6);
i25 = find(cur(:, 1) == 0.25);
plot(ax, cur(i25, 2), cur(i25, 3), 's', 'Color', C.sd, 'MarkerFaceColor', C.sd, 'MarkerSize', 7);
xlim(ax, [0.88 1.23]); ylim(ax, [200 1300]);
xlabel(ax, 'spectral radius \rho'); ylabel(ax, '4-8 Hz |a_s/z_r| (s^{-2})');
text(ax, 0.89, 275, 'passive', 'Color', C.pas, 'FontSize', 8);
text(ax, 1.012, 1200, 'unstable', 'Color', C.bnd, 'FontSize', 8);
text(ax, 0.955, 1240, 'stable', 'Color', [0.2 0.5 0.2], 'FontSize', 8);
title(ax, '(b) stability costs comfort', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
tk = S1.flat.t <= 8;
plot(ax, S1.flat.t(tk), 1e3 * S1.flat.zA(tk), 'Color', C.afc, 'LineWidth', 1.3);
plot(ax, S1.flat.t(tk), 1e3 * S1.flat.zS(tk), 'Color', C.sd, 'LineWidth', 1.6);
xlim(ax, [0 8]); ylim(ax, [-1.1 1.1]);
xlabel(ax, 'Time (s)'); ylabel(ax, 'z_s (mm), flat road');
text(ax, 3, 0.75, 'AFC: 0.13 mm limit cycle', 'Color', C.afc, 'FontSize', 7.5, 'FontWeight', 'bold');
text(ax, 3, -0.6, 'AFC-SD: decays', 'Color', C.sd, 'FontSize', 8, 'FontWeight', 'bold');
title(ax, '(c) 1 mm initial offset', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_sd'));

%% F2: AW theory ------------------------------------------------------------------
S2 = getfield(load(fullfile(res, 'part2.mat')), 'S');
f = newfig(7.1, 2.5);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
a = S2.FP.paperK3_216; b = S2.FP.SDK3_54;
plot(ax, a.q, a.zeta, 'Color', C.afc, 'LineWidth', 1.6);
plot(ax, b.q, b.zeta, 'Color', C.sd, 'LineWidth', 1.6);
yline(ax, 1, '--', 'Color', C.bnd);
xlim(ax, [0 6]); ylim(ax, [0 1.1]);
xlabel(ax, 'error / nominal envelope  e_3/\mu_3'); ylabel(ax, 'relaxed \zeta_3 at equilibrium');
text(ax, 3.6, 0.045, 'k_3 = 216', 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 3.2, 0.37, 'k_3 = 54 (SD)', 'Color', C.sd, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 0.1, 1.04, 'barrier', 'Color', C.bnd, 'FontSize', 8);
title(ax, '(a) barrier never reached', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
plot(ax, a.q, 1 + a.rho, 'Color', C.afc, 'LineWidth', 1.6);
plot(ax, b.q, 1 + b.rho, 'Color', C.sd, 'LineWidth', 1.6);
plot(ax, [0 6], [1 7], ':', 'Color', [0.3 0.3 0.3]);
set(ax, 'YScale', 'log'); xlim(ax, [0 6]); ylim(ax, [0.9 80]);
xlabel(ax, 'e_3/\mu_3'); ylabel(ax, 'envelope factor 1+\lambda^*');
text(ax, 3.2, 3.3, '1+\lambda = e_3/\mu_3 (minimum)', 'FontSize', 7, 'Color', [0.3 0.3 0.3], 'Rotation', 0);
title(ax, '(b) equilibrium widening', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
sel = S2.t >= 2.9 & S2.t <= 4.6;
plot(ax, S2.t(sel), min(abs(S2.zetaA(1, sel)), 3), 'Color', C.afc, 'LineWidth', 1.4);
plot(ax, S2.t(sel), max(abs(S2.zetaW(:, sel)), [], 1), 'Color', C.aw, 'LineWidth', 1.6);
plot(ax, S2.bumpP.t(sel), max(abs(S2.bumpP.zeta(:, sel)), [], 1), 'Color', C.sd, 'LineWidth', 1.4);
yline(ax, 1, '--', 'Color', C.bnd);
xlim(ax, [2.9 4.6]); ylim(ax, [0 3.8]);
xlabel(ax, 'Time (s)'); ylabel(ax, 'max_i |\zeta_i|');
text(ax, 3.35, 2.5, 'AFC (|\zeta_1|)', 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.95, 3.3, 'AFC-AW', 'Color', C.aw, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.95, 3.0, 'AFC-AW-P (<= 0.9)', 'Color', C.sd, 'FontSize', 8, 'FontWeight', 'bold');
title(ax, '(c) 50 mm bump', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_awtheory'));

%% F3: fixed designs on the bump ----------------------------------------------------
Rb = qc_road('bump', 0.05, 2.5, 20 / 3.6, 3);
bA = S1.bump.AFC; bS = S1.bump.SDAW; bP = S2.bumpP;
f = newfig(7.1, 2.6);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
sel = bA.t >= 2.8 & bA.t <= 5.5;
ax = nexttile(tl); hold(ax, 'on');
plot(ax, bA.t(sel), 1e3 * bA.mu1(sel), '--', 'Color', C.bnd); plot(ax, bA.t(sel), -1e3 * bA.mu1(sel), '--', 'Color', C.bnd);
plot(ax, bA.t(sel), 1e3 * bA.zr(sel), ':', 'Color', 'k', 'LineWidth', 1.3);
plot(ax, bA.t(sel), 1e3 * bA.x(1, sel), 'Color', C.afc, 'LineWidth', 1.4);
plot(ax, bP.t(sel), 1e3 * bP.x(1, sel), 'Color', C.aw, 'LineWidth', 1.8);
plot(ax, bS.t(sel), 1e3 * bS.x(1, sel), 'Color', C.sd, 'LineWidth', 1.8);
xlim(ax, [2.8 5.5]); ylim(ax, [-55 62]);
xlabel(ax, 'Time (s)'); ylabel(ax, 'z_s (mm)');
text(ax, 4.2, 54, 'AFC (baseline)', 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.83, -24, 'AFC-AW-P', 'Color', C.aw, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.83, -38, 'AFC-SD-AW-P', 'Color', C.sd, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.83, 30, 'road', 'FontSize', 8, 'FontWeight', 'bold');
title(ax, '(a) body displacement', 'FontWeight', 'normal'); tidy(ax);
ax = nexttile(tl); hold(ax, 'on');
stairs(ax, bA.t(sel), bA.u(sel), 'Color', C.afc, 'LineWidth', 1.0);
stairs(ax, bP.t(sel), bP.u(sel), 'Color', C.aw, 'LineWidth', 1.4);
stairs(ax, bS.t(sel), bS.u(sel), 'Color', C.sd, 'LineWidth', 1.6);
yline(ax, 5, ':'); yline(ax, -5, ':');
xlim(ax, [2.8 5.5]); ylim(ax, [-6.5 6.5]);
xlabel(ax, 'Time (s)'); ylabel(ax, 'u (V)');
text(ax, 2.85, 5.8, 'AFC: rail to rail', 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
text(ax, 2.85, -5.9, 'fixed designs: inside the rail', 'Color', C.sd, 'FontSize', 8, 'FontWeight', 'bold');
title(ax, '(b) valve command', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_fixed_bump'));

%% F4: tuned comparators -------------------------------------------------------------
S3 = getfield(load(fullfile(res, 'part3.mat')), 'S');
rows = S3.rows;
f = newfig(3.45, 2.8);
ax = axes(f); hold(ax, 'on');
isL = rows(:, 1) == 1 & rows(:, 8) < 1.3; isS = rows(:, 1) == 2 & rows(:, 8) < 1.3;
plot(ax, rows(isL, 8), rows(isL, 6), '.', 'Color', C.lqr, 'MarkerSize', 7);
plot(ax, rows(isS, 8), rows(isS, 6), '.', 'Color', C.sky, 'MarkerSize', 7);
bL = S3.best{1}; bS = S3.best{2};
plot(ax, bL(8), bL(6), 's', 'Color', C.lqr, 'MarkerFaceColor', C.lqr, 'MarkerSize', 7);
plot(ax, bS(8), bS(6), '^', 'Color', C.sky * 0.8, 'MarkerFaceColor', C.sky, 'MarkerSize', 7);
plot(ax, 0.50, 0.1294, 'o', 'Color', C.afc, 'MarkerFaceColor', C.afc, 'MarkerSize', 7);
plot(ax, S3.afcsd(3), S3.afcsd(1), 'd', 'Color', C.sd, 'MarkerFaceColor', C.sd, 'MarkerSize', 7);
set(ax, 'YScale', 'log'); xlim(ax, [0.1 0.8]); ylim(ax, [0.09 0.7]);
xlabel(ax, 'RMS valve voltage (V)'); ylabel(ax, 'IAE (m s)');
text(ax, 0.53, 0.1294 * 1.22, 'AFC', 'Color', C.afc, 'FontSize', 8, 'FontWeight', 'bold');
plot(ax, [0.37 S3.afcsd(3) - 0.012], [0.106 S3.afcsd(1) * 0.97], '-', 'Color', C.sd, 'LineWidth', 0.6);
text(ax, 0.365, 0.104, 'AFC-SD', 'Color', C.sd, 'FontSize', 8, 'FontWeight', 'bold', 'HorizontalAlignment', 'right');
text(ax, 0.5, 0.2, 'tuned LQR / skyhook', 'Color', [0.3 0.3 0.3], 'FontSize', 7.5);
text(ax, 0.11, 0.62, {'small dots: 63 LQR and 72 skyhook', 'designs; markers: best at equal effort'}, 'FontSize', 6.5, 'Color', [0.3 0.3 0.3]);
tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_tuned'));

%% F5: comfort / bound trade-off ----------------------------------------------------------
S5 = getfield(load(fullfile(res, 'part5.mat')), 'S');
T = S5.T; nm = S5.names;
f = newfig(3.45, 2.9);
ax = axes(f); hold(ax, 'on');
col = {C.pas, C.afc, C.sd, C.sd, C.sd, C.sd, C.lqr, C.sky};
mk = {'o', 'o', 's', 's', 's', 's', 'd', '^'};
for i = 1:size(T, 1)
    plot(ax, T(i, 1), T(i, 2), mk{i}, 'Color', col{i}, 'MarkerFaceColor', col{i}, 'MarkerSize', 6);
end
plot(ax, T(3:6, 1), T(3:6, 2), '-', 'Color', C.sd, 'LineWidth', 1);
text(ax, T(1, 1) - 0.03, T(1, 2) + 60, 'passive', 'Color', C.pas, 'FontSize', 8, 'HorizontalAlignment', 'right', 'FontWeight', 'bold');
text(ax, T(2, 1) + 0.02, T(2, 2) - 85, 'AFC (unstable)', 'Color', C.afc, 'FontSize', 7.5, 'FontWeight', 'bold');
text(ax, T(3, 1) - 0.02, T(3, 2) + 80, 'AFC-SD', 'Color', C.sd, 'FontSize', 8, 'FontWeight', 'bold', 'HorizontalAlignment', 'right');
text(ax, T(6, 1) + 0.03, T(6, 2) - 70, {'wider \mu_1','(0.025-0.05)'}, 'Color', C.sd, 'FontSize', 7, 'HorizontalAlignment', 'left');
text(ax, T(7, 1) - 0.02, T(7, 2) - 60, 'LQR', 'Color', C.lqr, 'FontSize', 8, 'FontWeight', 'bold', 'HorizontalAlignment', 'right');
text(ax, T(8, 1) + 0.02, T(8, 2) + 40, 'skyhook', 'Color', C.sky * 0.8, 'FontSize', 8, 'FontWeight', 'bold');
xlim(ax, [0 1.35]); ylim(ax, [0 1200]);
xlabel(ax, 'low-frequency motion |z_s/z_r| at 0.5 Hz  (lower = tighter bound)');
ylabel(ax, '4-8 Hz |a_s/z_r| (s^{-2})');
tidy(ax);
qc_save_fig(f, fullfile(out, 'fig_comfort'));

%% F6: identifiability map ------------------------------------------------------------------
S6 = getfield(load(fullfile(res, 'part6.mat')), 'S');
f = newfig(7.1, 2.6);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on');
Jp = min(S6.J, 0.6);
imagesc(ax, log10(S6.Kv), log10(1e3 * S6.tau), log10(Jp)); set(ax, 'YDir', 'normal');
contour(ax, log10(S6.Kv), log10(1e3 * S6.tau), S6.J, [0.075 0.075], 'k', 'LineWidth', 1.4);
plot(ax, log10(5e-4), log10(1e3 / 30), 'p', 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'MarkerSize', 9);
cb = colorbar(ax); cb.Label.String = 'log_{10} J (fit error)'; colormap(ax, flipud(gray(256)) * 0.85 + 0.15);
xlabel(ax, 'log_{10} K_v (m/V)'); ylabel(ax, 'log_{10} \tau (ms)');
text(ax, log10(1.1e-4), 2.05, 'black contour: J \leq 0.075', 'FontSize', 7.5);
title(ax, '(a) fit to the reported indices', 'FontWeight', 'normal'); tidy(ax); grid(ax, 'off');
ax = nexttile(tl); hold(ax, 'on');
imagesc(ax, log10(S6.Kv), log10(1e3 * S6.tau), min(S6.RHO, 3)); set(ax, 'YDir', 'normal');
contour(ax, log10(S6.Kv), log10(1e3 * S6.tau), S6.RHO, [1 1], 'r', 'LineWidth', 1.4);
contour(ax, log10(S6.Kv), log10(1e3 * S6.tau), S6.J, [0.075 0.075], 'k', 'LineWidth', 1.4);
cb = colorbar(ax); cb.Label.String = '\rho of the 50 Hz AFC loop'; colormap(ax, flipud(gray(256)) * 0.85 + 0.15);
xlabel(ax, 'log_{10} K_v (m/V)'); ylabel(ax, 'log_{10} \tau (ms)');
text(ax, log10(1.1e-4), 2.05, 'red: \rho = 1; black: J \leq 0.075', 'FontSize', 7.5);
title(ax, '(b) loop stability on the same grid', 'FontWeight', 'normal'); tidy(ax); grid(ax, 'off');
qc_save_fig(f, fullfile(out, 'fig_ident'));

%% F7: Monte Carlo (if available) -----------------------------------------------------------------
if exist(fullfile(res, 'part4.mat'), 'file')
    M = getfield(load(fullfile(res, 'part4.mat')), 'M');
    nc = numel(M.names);
    cols = [C.afc; C.sd; C.lqr; C.sky; C.bsc; C.pid];
    f = newfig(7.1, 2.4);
    tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    ax = nexttile(tl); hold(ax, 'on');
    for i = 1:nc
        p = 100 * M.kept(i) / size(M.IAE, 1);
        barh(ax, i, p, 0.7, 'FaceColor', cols(i, :), 'EdgeColor', 'none');
        plot(ax, 100 * M.ci(i, :), [i i], 'k-', 'LineWidth', 1.2);
        text(ax, max(p, 100 * M.ci(i, 2)) + 1.5, i, sprintf('%.1f%%', p), 'FontSize', 7.5, 'VerticalAlignment', 'middle');
    end
    set(ax, 'YTick', 1:nc, 'YTickLabel', M.names, 'YDir', 'reverse'); xlim(ax, [0 118]); ylim(ax, [0.5 nc + 0.5]);
    xlabel(ax, 'plants where |z_s| stays inside \mu_1 (%, 95% CI)');
    title(ax, '(a) bound kept, 200 plants', 'FontWeight', 'normal'); tidy(ax);
    ax = nexttile(tl); hold(ax, 'on');
    for i = 1:nc
        plot(ax, [M.q(i, 1) M.q(i, 3)], [i i], '-', 'Color', cols(i, :), 'LineWidth', 3);
        plot(ax, M.q(i, 2), i, 'o', 'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'MarkerSize', 5);
    end
    set(ax, 'YTick', 1:nc, 'YTickLabel', M.names, 'YDir', 'reverse', 'XScale', 'log'); xlim(ax, [0.08 1.2]); ylim(ax, [0.5 nc + 0.5]);
    xlabel(ax, 'IAE (m s): 5th-95th percentile, median (o)');
    title(ax, '(b) IAE spread', 'FontWeight', 'normal'); tidy(ax);
    qc_save_fig(f, fullfile(out, 'fig_mc'));
end
close all;
fprintf('improvement figures done\n');
end

function f = newfig(wIn, hIn)
f = figure('Visible', 'off', 'Units', 'inches', 'Position', [1 1 wIn hIn], 'Color', 'w', ...
    'PaperUnits', 'inches', 'PaperSize', [wIn hIn]);
end

function tidy(ax)
set(ax, 'FontSize', 8, 'LineWidth', 0.6, 'Box', 'off', 'TickDir', 'out', 'Layer', 'top');
grid(ax, 'on'); ax.GridAlpha = 0.15; ax.MinorGridAlpha = 0.08; ax.Title.FontSize = 8.5;
end
