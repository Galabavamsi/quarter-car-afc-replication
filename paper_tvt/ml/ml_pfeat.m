function f = ml_pfeat(xe, y, uh, C, t)
%ML_PFEAT Features of the excess forecaster: estimated errors normalised by the
%   current (relaxed) envelope, their rates of change proxies and the sensors.
mu = ((C.mu0 - C.muinf) .* exp(-C.alpha * t) + C.muinf) * (1 + C.rho);
f = [xe(1) / mu(1); xe(2) / mu(2); xe(5) / mu(3); (xe(2) - xe(4)); y(2); ...
     100 * (xe(1) - xe(3)); 100 * xe(7); uh(1:3); C.rho];
end
