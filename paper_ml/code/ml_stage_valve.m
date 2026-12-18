function S = ml_stage_valve()
%ML_STAGE_VALVE Learn the one-step pressure residual of the nominal actuator
%   model from calibration runs with a pressure transducer (two rounds: data
%   with the plain EKF in the loop, then with the corrected EKF in the loop).
[Pt, Pn, C] = ml_setup(); L = ml_train_roads();
X = []; Y = []; net = []; S.rounds = {};
for round = 1:2
    for i = 1:numel(L)
        run = ml_sim(Pt, Pn, L{i}{1}, C, struct('T', L{i}{2}, 'est', 'ekf', 'net', net, 'seed', 100 * round + i));
        [Xi, Yi] = resid_data(run);
        X = [X; Xi]; Y = [Y; Yi];
    end
    [net, info] = ml_fit(X, Y, [16 16], round);
    S.rounds{round} = info;
    fprintf('round %d: n = %d, residual rms %.4f -> %.4f, R2 train %.3f val %.3f, %d parameters\n', ...
        round, info.n, info.rms_before, info.rms_after, info.r2_train, info.r2_val, info.nparam);
end
S.net = net;
save(fullfile(fileparts(mfilename('fullpath')), 'ml_valve.mat'), '-struct', 'S');
end

function [X, Y] = resid_data(run)
% target: measured pressure minus the nominal prediction; features as at run time
N = numel(run.t) - 1; nU = 5; X = zeros(N - 1, 3 + nU); Y = zeros(N - 1, 1);
uu = [zeros(nU, 1); run.u];
for k = 2:N
    uh = uu(k + nU - 1:-1:k);            % u(k-1) ... u(k-nU)
    X(k - 1, :) = ml_feat(run.xh(:, k - 1), uh)';
    Y(k - 1) = run.pm(k) - run.xpn(5, k);
end
end
