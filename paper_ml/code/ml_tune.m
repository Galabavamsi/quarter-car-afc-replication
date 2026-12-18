function T = ml_tune(Pt, Pn, C0, est, nEval, seed, method)
%ML_TUNE Tune [sigma, s1, s2] on one rig from closed-loop calibration runs.
%   method 'bo'     Gaussian-process Bayesian optimisation with a GP model of
%                   the limit-cycle constraint (bayesopt, coupled constraint)
%          'random' log-uniform random search with the same budget
%   Cost: mean of random-road RMS acceleration, bump peak and harmonic IAE,
%   each divided by its value for the model-based design (th0). Feasible
%   (gain-margin test): with the inner gain raised by 40 %, the residual command
%   after a 60 mm bump stays below four times that of the design.
th0 = [0.25 1 1];
ref = ml_eval(th0, Pt, Pn, C0, 'tune', est, 500);
lb = [0.1 0.4 0.4]; ub = [1.2 3 3];
log = zeros(0, 5);
    function [J, con] = f(th)
        d = ml_eval(th, Pt, Pn, C0, 'tune', est, 500);
        J = (d.acc / ref.acc + 0.5 * (d.peak / ref.peak + d.peak2 / ref.peak2) + d.iae / ref.iae) / 3; con = d.oscm / (4 * ref.osc) - 1;
        if d.div || ~isfinite(J), J = 5; con = 20; end
        J = min(J, 5); con = min(con, 20);
        log(end + 1, :) = [th, J, con];
    end
rng(seed);
switch method
    case 'bo'
        v = [optimizableVariable('s', [lb(1) ub(1)], 'Transform', 'log'), ...
             optimizableVariable('a', [lb(2) ub(2)], 'Transform', 'log'), ...
             optimizableVariable('b', [lb(3) ub(3)], 'Transform', 'log')];
        bayesopt(@(q) f([q.s q.a q.b]), v, 'NumCoupledConstraints', 1, 'MaxObjectiveEvaluations', nEval, ...
            'Verbose', 0, 'PlotFcn', [], 'IsObjectiveDeterministic', false, 'NumSeedPoints', 6, ...
            'AcquisitionFunctionName', 'expected-improvement-plus', ...
            'InitialX', table(th0(1), th0(2), th0(3), 'VariableNames', {'s', 'a', 'b'}));
    case 'random'
        f(th0);
        for i = 2:nEval, f(exp(log_(lb) + rand(1, 3) .* (log_(ub) - log_(lb)))); end
end
feas = log(:, 5) <= 0; Jf = log(:, 4); Jf(~feas) = Inf;
[~, ib] = min(Jf);
T.log = log; T.best = log(ib, 1:3); T.Jbest = log(ib, 4); T.curve = cummin(Jf); T.ninfeas = nnz(~feas);
T.ref = rmfield(ref, 'rb');
end

function y = log_(x), y = log(x); end
