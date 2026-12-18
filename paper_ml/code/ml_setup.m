function [Pt, Pn, C, roads] = ml_setup()
%ML_SETUP Nominal model, "true" rig, proposed controller and the test roads.
%   The true rig differs from the nominal model in the quantities that the
%   identification could not pin down (valve gain and lag) and in ordinary
%   rig-to-model spread (supply pressure, oil stiffness, payload, damping).
here = fileparts(mfilename('fullpath'));
addpath(fullfile(fileparts(fileparts(here)), 'afc2'));
Pn = qc_params('alleyne-cal');
Pt = Pn; Pt.name = 'true-rig';
Pt.act.Kv = 0.75 * Pn.act.Kv;  Pt.act.tau = 1.4 * Pn.act.tau;
Pt.act.Ps = 0.9 * Pn.act.Ps;   Pt.act.alpha = 0.85 * Pn.act.alpha;
Pt.mech.ms = 1.10 * Pn.mech.ms; Pt.mech.bs = 0.85 * Pn.mech.bs;
C = qc_ctrl('afc_aw', 'A'); C.k(3) = 0.25 * C.k(3); C.proj = 0.9;   % AFC-SD-AW-P
C.label = 'AFC-SD-AW-P';
roads = struct('name', {'bump', 'harmonic', 'random'}, ...
    'R', {qc_road('bump', 0.05, 2.5, 20 / 3.6, 3), qc_road('case', 10), qc_road('iso8608', 'C', 15, 1)}, ...
    'T', {8, 20, 20});
end
