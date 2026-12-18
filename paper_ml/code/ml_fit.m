function [net, info] = ml_fit(X, Y, layers, seed)
%ML_FIT Fit a small tanh network (fitrnet) and return its weights as a plain
%   struct so that it can be evaluated without any toolbox (ml_net_eval).
rng(seed);
mu = mean(X, 1); sg = std(X, 0, 1); sg(sg == 0) = 1; ym = mean(Y); ys = std(Y);
n = size(X, 1); idx = randperm(n); nv = round(0.2 * n); iv = idx(1:nv); it = idx(nv + 1:end);
Xs = (X - mu) ./ sg; Ys = (Y - ym) / ys;
mdl = fitrnet(Xs(it, :), Ys(it), 'LayerSizes', layers, 'Activations', 'tanh', 'Standardize', false, ...
    'Lambda', 1e-5, 'IterationLimit', 600, 'ValidationData', {Xs(iv, :), Ys(iv)}, 'ValidationPatience', 30);
net.W = mdl.LayerWeights; net.b = mdl.LayerBiases; net.mu = mu(:); net.sg = sg(:); net.ym = ym; net.ys = ys;
p = predict(mdl, Xs) * ys + ym;
info.r2_train = 1 - sum((Y(it) - p(it)) .^ 2) / sum((Y(it) - mean(Y(it))) .^ 2);
info.r2_val = 1 - sum((Y(iv) - p(iv)) .^ 2) / sum((Y(iv) - mean(Y(iv))) .^ 2);
info.rms_before = sqrt(mean(Y .^ 2)); info.rms_after = sqrt(mean((Y - p) .^ 2));
info.nparam = sum(cellfun(@numel, net.W)) + sum(cellfun(@numel, net.b)); info.n = n;
end
