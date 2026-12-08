function tvt_fig_relax()
%TVT_FIG_RELAX Envelope relaxation on the 50 mm bump (AFC-AW-P and AFC-SD-AW-P).
%   Reads paper_v3/results/part1.mat and part2.mat; writes figs/fig_relax.pdf/png.
here = fileparts(mfilename('fullpath'));
root = fileparts(here);
addpath(fullfile(root, 'afc2'));
res = fullfile(root, 'paper_v3', 'results');
out = fullfile(here, 'figs');
S1 = getfield(load(fullfile(res, 'part1.mat')), 'S');
S2 = getfield(load(fullfile(res, 'part2.mat')), 'S');
bP = S2.bumpP; bS = S1.bump.SDAW;
cAW = [0.150 0.600 0.250]; cSD = [0.55 0.20 0.65]; cB = [0.70 0.13 0.13];

f = figure('Visible', 'off', 'Units', 'inches', 'Position', [1 1 7.1 2.35], 'Color', 'w', ...
    'PaperUnits', 'inches', 'PaperSize', [7.1 2.35]);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
sel = bP.t >= 2.9 & bP.t <= 5.0;
t = bP.t(sel);

% (a) body displacement inside the nominal and relaxed envelopes
ax = nexttile(tl); hold(ax, 'on');
mu0 = 1e3 * bP.mu1(sel);
fill(ax, [t; flipud(t)], [mu0(:); -flipud(mu0(:))], cB, 'FaceAlpha', 0.06, 'EdgeColor', 'none');
plot(ax, t, mu0, '--', 'Color', cB); plot(ax, t, -mu0, '--', 'Color', cB);
plot(ax, t, 1e3 * bS.mu(1, sel), '-', 'Color', [cSD 0.45], 'LineWidth', 0.8);
plot(ax, t, -1e3 * bS.mu(1, sel), '-', 'Color', [cSD 0.45], 'LineWidth', 0.8);
plot(ax, t, 1e3 * bP.zr(sel), ':k', 'LineWidth', 1.2);
plot(ax, t, 1e3 * bS.x(1, sel), 'Color', cSD, 'LineWidth', 1.5);
plot(ax, t, 1e3 * bP.x(1, sel), 'Color', cAW, 'LineWidth', 1.5);
xlim(ax, [2.9 5.0]); ylim(ax, [-60 60]);
text(ax, 3.55, 40, 'relaxed envelope (SD-AW-P)', 'Color', cSD, 'FontSize', 7);
text(ax, 4.15, 12, 'nominal \mu_1', 'Color', cB, 'FontSize', 7);
text(ax, 2.95, 54, 'road', 'FontSize', 7);
xlabel(ax, 'Time (s)'); ylabel(ax, 'z_s (mm)');
title(ax, '(a) body displacement and envelopes', 'FontWeight', 'normal'); tidy(ax);

% (b) relaxation state
ax = nexttile(tl); hold(ax, 'on');
plot(ax, t, bP.rho(sel), 'Color', cAW, 'LineWidth', 1.6);
plot(ax, t, bS.rho(sel), 'Color', cSD, 'LineWidth', 1.6);
xlim(ax, [2.9 5.0]); ylim(ax, [0 2.2]);
text(ax, 3.75, 0.42, 'AFC-AW-P', 'Color', cAW, 'FontSize', 7.5, 'FontWeight', 'bold');
text(ax, 3.75, 1.85, 'AFC-SD-AW-P', 'Color', cSD, 'FontSize', 7.5, 'FontWeight', 'bold');
xlabel(ax, 'Time (s)'); ylabel(ax, '\lambda');
title(ax, '(b) relaxation state \lambda(t)', 'FontWeight', 'normal'); tidy(ax);

% (c) largest relaxed normalised error: the projection caps it at 0.9
ax = nexttile(tl); hold(ax, 'on');
plot(ax, t, max(abs(bP.zeta(:, sel)), [], 1), 'Color', cAW, 'LineWidth', 1.3);
plot(ax, t, max(abs(bS.zeta(:, sel)), [], 1), 'Color', cSD, 'LineWidth', 1.3);
plot(ax, [2.9 5.0], [0.9 0.9], ':k'); plot(ax, [2.9 5.0], [1 1], '--', 'Color', cB);
xlim(ax, [2.9 5.0]); ylim(ax, [0 1.1]);
text(ax, 4.2, 0.96, '\zeta_{max}=0.9', 'FontSize', 7); text(ax, 4.2, 1.05, 'barrier', 'Color', cB, 'FontSize', 7);
xlabel(ax, 'Time (s)'); ylabel(ax, 'max_i |\zeta_i|');
title(ax, '(c) largest relaxed error', 'FontWeight', 'normal'); tidy(ax);

qc_save_fig(f, fullfile(out, 'fig_relax'));
fprintf('fig_relax: max lambda AW-P %.3f, SD-AW-P %.3f\n', max(bP.rho), max(bS.rho));
end

function tidy(ax)
set(ax, 'FontSize', 8, 'LineWidth', 0.6, 'Box', 'off', 'TickDir', 'out', 'Layer', 'top');
grid(ax, 'on'); ax.GridAlpha = 0.15; ax.Title.FontSize = 8.5;
end
