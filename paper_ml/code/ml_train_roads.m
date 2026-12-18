function L = ml_train_roads()
%ML_TRAIN_ROADS Calibration roads. None coincides with a test road (other
%   ISO seeds and speeds, other bump sizes and speeds, other harmonic cases).
L = {};
cls = 'BCCDCD'; v = [20 12 18 10 22 14]; sd = [11 12 13 14 15 16];
for i = 1:numel(cls), L{end + 1} = {qc_road('iso8608', cls(i), v(i), sd(i)), 20}; end %#ok<*AGROW>
H = [0.03 0.04 0.06 0.07 0.08 0.035 0.065 0.045]; Lb = [2 3 2.5 3 2 1.5 3.5 2.5]; vk = [15 30 25 12 35 20 28 16];
for i = 1:numel(H), L{end + 1} = {qc_road('bump', H(i), Lb(i), vk(i) / 3.6, 2), 6}; end
for c = [4 6 8], L{end + 1} = {qc_road('case', c), 20}; end
end
