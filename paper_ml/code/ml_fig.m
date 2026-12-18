function ml_fig()
%ML_FIG Figure of the data-driven tuning study (reads tune_rig*.mat, ml_est.mat;
%   writes ../figs/fig_ml.pdf/png) and prints the numbers quoted in the paper.
here = fileparts(mfilename('fullpath'));
addpath(fullfile(fileparts(fileparts(here)), 'afc2'));
E = load(fullfile(here, 'ml_est.mat'));
A = [];
for i = 0:11
    R = load(fullfile(here, sprintf('tune_rig%02d.mat', i)));
    A(end + 1, :) = [R.fac(1), R.T.best, 100 * (R.d1.iae / R.d0.iae - 1), 100 * (R.d1.peak / R.d0.peak - 1), ...
        100 * (R.d1.acc / R.d0.acc - 1), R.T.log(1, 5) > 0, R.T.ninfeas, max(R.d0.zt, R.d1.zt)]; %#ok<AGROW>
end
cT = [0.55 0.20 0.65]; cD = [0.88 0.47 0.04]; cR = [0.45 0.45 0.45]; cB = [0.75 0.12 0.12];
f = figure('Visible', 'off', 'Units', 'inches', 'Position', [1 1 7.1 2.35], 'Color', 'w', ...
    'PaperUnits', 'inches', 'PaperSize', [7.1 2.35]);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

% (a) sample efficiency
ax = nexttile(tl); hold(ax, 'on'); n = size(E.bo, 1);
bo = E.bo; rs = E.rs; bo(~isfinite(bo)) = NaN; rs(~isfinite(rs)) = NaN;
plot(ax, 1:n, rs, '-', 'Color', [cR 0.35], 'LineWidth', 0.6);
plot(ax, 1:n, bo, '-', 'Color', [cT 0.35], 'LineWidth', 0.6);
h2 = plot(ax, 1:n, mean(rs, 2, 'omitnan'), '--', 'Color', cR, 'LineWidth', 1.5);
h1 = plot(ax, 1:n, mean(bo, 2, 'omitnan'), '-', 'Color', cT, 'LineWidth', 1.8);
h3 = plot(ax, [1 n], [1 1], ':', 'Color', cD, 'LineWidth', 1.4);
xlim(ax, [1 n]); ylim(ax, [0.82 1.12]);
xlabel(ax, 'closed-loop trial'); ylabel(ax, 'best feasible cost J');
legend(ax, [h1 h2 h3], {'GP Bayesian optimisation', 'random search', 'model-based design'}, 'Location', 'northeast', 'Box', 'off', 'FontSize', 6.5);
title(ax, '(a) tuning on the reference rig', 'FontWeight', 'normal'); tidy(ax);

% (b) change of the test indices over the 12 rigs
ax = nexttile(tl); hold(ax, 'on');
plot(ax, [0.4 3.6], [0 0], '-', 'Color', [0.3 0.3 0.3], 'LineWidth', 0.6);
for j = 1:3
    v = A(:, 4 + j); xj = j + 0.22 * (((1:numel(v))' - 6.5) / 6.5);
    plot(ax, xj, v, 'o', 'Color', cT, 'MarkerFaceColor', cT, 'MarkerSize', 3.5);
    plot(ax, j + [-0.32 0.32], median(v) * [1 1], '-', 'Color', 'k', 'LineWidth', 1.6);
end
set(ax, 'XTick', 1:3, 'XTickLabel', {'IAE', 'bump peak', 'RMS acc.'}, 'XTickLabelRotation', 0); xlim(ax, [0.4 3.6]); ylim(ax, [-35 15]);
ylabel(ax, 'change on test roads (%)');
text(ax, 0.5, 12, 'dot: one rig,  bar: median', 'FontSize', 6.5);
title(ax, '(b) tuned against design, 12 rigs', 'FontWeight', 'normal'); tidy(ax); ax.XAxis.FontSize = 7;

% (c) the tuner adapts the inner gain to the real valve gain
ax = nexttile(tl); hold(ax, 'on');
ok = A(:, 8) == 0;
h3 = plot(ax, [0.65 1.35], [0.25 0.25], ':', 'Color', cD, 'LineWidth', 1.4);
h1 = plot(ax, A(ok, 1), A(ok, 2), 'o', 'Color', cT, 'MarkerFaceColor', cT, 'MarkerSize', 5);
h2 = plot(ax, A(~ok, 1), A(~ok, 2), 'o', 'Color', cB, 'MarkerFaceColor', 'w', 'MarkerSize', 5, 'LineWidth', 1.1);
p = polyfit(A(:, 1), A(:, 2), 1); plot(ax, [0.7 1.32], polyval(p, [0.7 1.32]), '-', 'Color', [cT 0.5], 'LineWidth', 1);
xlim(ax, [0.65 1.35]); ylim(ax, [0.15 0.50]);
xlabel(ax, 'true valve gain / nominal'); ylabel(ax, 'tuned inner-gain scale \sigma');
legend(ax, [h1 h2 h3], {'design passes margin test', 'design fails margin test', 'model-based \sigma = 0.25'}, 'Location', 'northeast', 'Box', 'off', 'FontSize', 6.5);
title(ax, '(c) tuned \sigma against valve gain', 'FontWeight', 'normal'); tidy(ax);
qc_save_fig(f, fullfile(fileparts(here), 'figs', 'fig_ml'));
close(f);

c = corrcoef(A(:, 1), A(:, 2));
fprintf('IAE: mean %.1f %%, range %.1f..%.1f, worse on %d\n', mean(A(:, 5)), min(A(:, 5)), max(A(:, 5)), nnz(A(:, 5) > 0));
fprintf('peak: median %.1f %%, mean %.1f, range %.1f..%.1f, worse on %d\n', median(A(:, 6)), mean(A(:, 6)), min(A(:, 6)), max(A(:, 6)), nnz(A(:, 6) > 0));
fprintf('acc: median %.1f %%, mean %.1f, range %.1f..%.1f, worse on %d\n', median(A(:, 7)), mean(A(:, 7)), min(A(:, 7)), max(A(:, 7)), nnz(A(:, 7) > 0));
fprintf('acc on rigs where design passes: mean %.1f %% (n=%d); where it fails: %.1f %% (n=%d)\n', mean(A(ok, 7)), nnz(ok), mean(A(~ok, 7)), nnz(~ok));
fprintf('sigma range %.2f..%.2f, corr with Kv %.2f; infeasible trials mean %.1f of 40; max true zeta %.3f\n', min(A(:, 2)), max(A(:, 2)), c(1, 2), mean(A(:, 9)), max(A(:, 10)));
fprintf('BO final %.3f (mean of 3), random %.3f; BO infeasible %.1f, random %.1f\n', mean(E.bo(end, :)), mean(E.rs(end, :)), mean(E.bo_inf), mean(E.rs_inf));
end

function tidy(ax)
set(ax, 'FontSize', 8, 'LineWidth', 0.6, 'Box', 'off', 'TickDir', 'out', 'Layer', 'top');
grid(ax, 'on'); ax.GridAlpha = 0.15; ax.Title.FontSize = 8.5;
end
