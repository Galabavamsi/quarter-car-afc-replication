function yv = ml_net_eval(net, f)
%ML_NET_EVAL Forward pass of a small tanh network (weights in a plain struct).
a = (f(:) - net.mu) ./ net.sg;
for i = 1:numel(net.W) - 1
    a = tanh(net.W{i} * a + net.b{i});
end
yv = (net.W{end} * a + net.b{end}) * net.ys + net.ym;
end
