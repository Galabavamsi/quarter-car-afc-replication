function S = ml_stage_est()
%ML_STAGE_EST Estimator comparison on rig 0 (model-based gains), five noise
%   seeds per test road, and Bayesian optimisation against random search.
[~, Pn, C, roads] = ml_setup(); Pt = ml_rig(Pn, 0); here = fileparts(mfilename('fullpath'));
V = load(fullfile(here, 'ml_valve.mat'));
names = {'Full state', 'HGO', 'EKF', 'EKF + learned residual'};
opts = {struct('est', 'full', 'sig', struct('z', 0, 'a', 0, 'd', 0)), struct('est', 'hgo'), struct('est', 'ekf'), struct('est', 'ekf', 'net', V.net)};
f = {'IAE', 'peak', 'acc_rms', 'du_rms', 'e_x2', 'e_x5', 'zt_max', 'sat'};
S.names = names; S.f = f; S.tab = zeros(4, 3, numel(f)); S.kept = zeros(4, 3);
for e = 1:4
    for r = 1:3
        for s = 1:5
            o = opts{e}; o.T = roads(r).T; o.seed = 300 + 10 * s;
            M = ml_sim(Pt, Pn, roads(r).R, C, o).metrics;
            for j = 1:numel(f), S.tab(e, r, j) = S.tab(e, r, j) + M.(f{j}) / 5; end
            S.kept(e, r) = S.kept(e, r) + M.kept / 5;
        end
        fprintf('%-24s %-9s IAE %.4f peak %5.1f mm acc %.3f du %.3f e_x2 %.4f e_x5 %.4f zt %.2f kept %.1f\n', names{e}, roads(r).name, ...
            S.tab(e, r, 1), 1e3 * S.tab(e, r, 2), S.tab(e, r, 3), S.tab(e, r, 4), S.tab(e, r, 5), S.tab(e, r, 6), S.tab(e, r, 7), S.kept(e, r));
    end
end
S.valve = V.rounds;
for s = 1:3
    Tb = ml_tune(Pt, Pn, C, 'hgo', 40, 20 + s, 'bo'); Tr = ml_tune(Pt, Pn, C, 'hgo', 40, 20 + s, 'random');
    S.bo(:, s) = Tb.curve; S.rs(:, s) = Tr.curve; S.bo_inf(s) = Tb.ninfeas; S.rs_inf(s) = Tr.ninfeas;
    fprintf('seed %d: BO best %.3f (%d infeasible), random best %.3f (%d infeasible)\n', s, Tb.Jbest, Tb.ninfeas, Tr.Jbest, Tr.ninfeas);
end
save(fullfile(here, 'ml_est.mat'), '-struct', 'S');
end
