function ml_stage_tune(rigs)
%ML_STAGE_TUNE Tune each rig on the calibration roads (40 trials) and score
%   the model-based and the tuned gains on the three test roads.
[~, Pn, C] = ml_setup(); here = fileparts(mfilename('fullpath')); est = 'hgo';
for i = rigs
    Pt = ml_rig(Pn, i); tic;
    T = ml_tune(Pt, Pn, C, est, 40, 10 + i, 'bo');
    d0 = avg_eval([0.25 1 1], Pt, Pn, C, est); d1 = avg_eval(T.best, Pt, Pn, C, est);
    R = struct('rig', i, 'fac', Pt.fac, 'T', T, 'd0', d0, 'd1', d1); %#ok<NASGU>
    save(fullfile(here, sprintf('tune_rig%02d.mat', i)), '-struct', 'R');
    fprintf('rig %2d: th = [%.2f %.2f %.2f] J_tune %.3f infeasible %2d | test acc %.2f->%.2f peak %.1f->%.1f mm IAE %.3f->%.3f osc %.3f->%.3f (%.0fs)\n', ...
        i, T.best, T.Jbest, T.ninfeas, d0.acc, d1.acc, 1e3 * d0.peak, 1e3 * d1.peak, d0.iae, d1.iae, d0.osc, d1.osc, toc);
end
end

function d = avg_eval(th, Pt, Pn, C, est)
% test-road indices averaged over five sensor-noise seeds (pk: every bump peak)
f = {'acc', 'peak', 'iae', 'osc', 'accb', 'tire', 'sat', 'zt'}; d = struct(); pk = zeros(1, 5);
for s = 1:5
    e = ml_eval(th, Pt, Pn, C, 'test', est, 900 + 10 * s); pk(s) = e.peak;
    for j = 1:numel(f)
        if s == 1, d.(f{j}) = 0; end
        d.(f{j}) = d.(f{j}) + e.(f{j}) / 5;
    end
    if s == 1, d.rb = e.rb; d.div = e.div; else, d.div = d.div || e.div; end
end
d.pk = pk;
end
