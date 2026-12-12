function f = ml_feat(xe, uh)
%ML_FEAT Features of the pressure-residual model: posterior estimate of the
%   scaled pressure, spool and relative velocity, and the last five commands.
f = [xe(5); 1e4 * xe(6); xe(2) - xe(4); uh(:)];
end
