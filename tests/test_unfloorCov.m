function test_unfloorCov()
%% test_unfloorCov.m
% The covariance the host takes over at a latch and at a return: the coast's with the gate's sigma floors taken back
% out, SPF_unfloorCov, so that a latch does not write the gate's floors into the host's filter.
% 1. The function alone, on a host P with cross terms, floored as the gate reads it (SPF_floorCov) and propagated 19
%    epochs as a coast with the error dynamics of test_coastQ. On every floored state the host carries below its
%    floor the variance handed over is the coast's less what the floor adds to the host's own, floor^2 - P_host; the
%    states without a floor and the one the host carries above its floor pass as they came, block and all; the
%    correlations are the coast's; the matrix is symmetric and positive semi-definite. On a coast of no age, the
%    floored P itself, the host gets its own variances back. The host's own P, as at a commit, and any covariance
%    with empty lists pass unchanged, every element. No variance goes below the host's own: a coast whose variance
%    on a floored state fell below the floor is handed over at the host's own, one no wider than the host's P as it
%    came. A host variance of zero or below zero breaks nothing.
% 2. Through the gate itself, on constants that differ from the repository's: a copy of CST_spfParam.m with floors
%    on six states, one of them below what the host carries, is written to a temporary folder and put first on the
%    path. The harness host, noise-free on a fixed sky, meets a 30 m north step on every range. At the latch the
%    covariance handed over carries the host's own variance on the floored states the coast did not grow on, and on
%    the two floored position states the gate's own coast variance less the floor's lift; the unfloored position
%    state and the state above its floor are the coast's as they are; the gate's own sigma of the hold, which its
%    tests read, still stands on the floor. At the hand-back the covariance is the trial's own P, every element.
%    And the hold does not read the covariance the host carries: a host that keeps its own P at the latch is held
%    the same epochs, the gate's log equal on every field compared up to the epoch the probation opens.
% 3. In the repository configuration, the lists empty, the covariance handed over at the latch is the gate's coast
%    covariance as before.
% Run from the repo root: octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; test_unfloorCov"
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'tools'));  addpath(fullfile(here, '..'));
n = double(CST_gnssHybrid.NO_STATES);  dt = 0.5;  G = 9.80665;

%% 1. the function alone
sig = 0.02 * ones(n, 1);                                               % the host's own sigmas
sig(1:3) = [1.5; 4.0; 2.0];  sig(4:6) = 0.05;  sig(7:9) = [1e-4; 1e-4; 5e-4];  sig(10:12) = 6e-7;  sig(13:15) = 5e-4;  sig(16) = 3.0;
C = zeros(n);
for i = 1:n
    for j = 1:n
        C(i, j) = (-0.6) ^ abs(i - j);                                 % a correlation matrix with cross terms of both signs
    end
end
P = (sig * sig') .* C;
st = [1 2 3 5 6 8 9 11 13 15];                                         % the floored states; state 2 is carried above its floor
sg = [3.0 3.0 6.0 0.3 0.3 1.5e-3 3e-2 5e-6 4e-3 1.5e-3];
f13 = sg(st == 13);                                                    % the floor of state 13, read again below
Pf = SPF_floorCov(P, st, sg);
F = zeros(n);
F(1:3, 4:6) = eye(3);  F(4, 8) = G;  F(5, 7) = -G;  F(4:6, 13:15) = eye(3);  F(7:9, 10:12) = eye(3);  F(16, 17) = 1;
Phi = expm(F * dt);
Qc = 1e-16 * eye(n);  Qc(4:6, 4:6) = 1e-6 * eye(3);  Qc(16, 16) = 0.05;
Pc = Pf;
for k = 1:19
    Pc = Phi * Pc * Phi' + Qc;  Pc = (Pc + Pc') / 2;
end
out = SPF_unfloorCov(Pc, P, st, sg);
below = false(n, 1);  lift = zeros(n, 1);
for k = 1:numel(st)
    if P(st(k), st(k)) < sg(k)^2, below(st(k)) = true;  lift(st(k)) = sg(k)^2 - P(st(k), st(k)); end
end
want = diag(Pc);                                                       % a state without a floor, or carried above it: the coast's
for i = 1:n
    if below(i), want(i) = max(Pc(i, i) - lift(i), P(i, i)); end
end
okVar = all(below(st([1 3:end]))) && ~below(2) && all(diag(Pc(below, below)) > diag(P(below, below))) ...
    && max(abs(diag(out) - want) ./ want) < 1e-12 && all(diag(out(below, below)) < diag(Pc(below, below)));
okPass = isequal(out(~below, ~below), Pc(~below, ~below));             % no floor, or carried above it: the block as it came
dOut = sqrt(diag(out));  dPc = sqrt(diag(Pc));
okCorr = max(max(abs(out ./ (dOut * dOut') - Pc ./ (dPc * dPc')))) < 1e-12;
okPsd = max(max(abs(out - out'))) <= 1e-15 * max(abs(out(:))) && min(eig((out + out') / 2)) > -1e-12 * max(diag(out));
out0 = SPF_unfloorCov(Pf, P, st, sg);                                  % a coast of no age
okFresh = max(abs(diag(out0) - diag(P)) ./ diag(P)) < 1e-12;
okCommit = isequal(SPF_unfloorCov(P, P, st, sg), P);                   % the host's own P, as at a commit
okEmpty = isequal(SPF_unfloorCov(Pc, P, zeros(1, 0), zeros(1, 0)), Pc);
% a coast whose variance on a floored state fell below the floor: handed over at the host's own, not below it
Pd = Pc;  s13 = sqrt(0.9 * f13^2 / Pc(13, 13));  Pd(13, :) = Pd(13, :) * s13;  Pd(:, 13) = Pd(:, 13) * s13;
Ph = P;  h13 = sqrt(0.5 * f13^2 / P(13, 13));  Ph(13, :) = Ph(13, :) * h13;  Ph(:, 13) = Ph(:, 13) * h13;
outD = SPF_unfloorCov(Pd, Ph, 13, f13);
okNever = abs(outD(13, 13) - Ph(13, 13)) < 1e-12 * Ph(13, 13) && Pd(13, 13) - (f13^2 - Ph(13, 13)) < Ph(13, 13);
% a coast no wider than the host's P on the state: as it came
Pn = Pc;  sN = sqrt(0.5 * P(13, 13) / Pc(13, 13));  Pn(13, :) = Pn(13, :) * sN;  Pn(:, 13) = Pn(:, 13) * sN;
okNarrow = isequal(SPF_unfloorCov(Pn, P, 13, f13), Pn);
% a host variance of zero, and one below zero
Pz = P;  Pz(13, :) = 0;  Pz(:, 13) = 0;
outZ = SPF_unfloorCov(Pc, Pz, 13, f13);
Pm = P;  Pm(13, 13) = -1e-9;
okZero = all(isfinite(outZ(:))) && abs(outZ(13, 13) - (Pc(13, 13) - f13^2)) < 1e-12 * Pc(13, 13) && outZ(13, 13) >= 0 ...
    && isequal(SPF_unfloorCov(Pc, Pm, 13, f13), Pc);
ok1 = okVar && okPass && okCorr && okPsd && okFresh && okCommit && okEmpty && okNever && okNarrow && okZero;
fprintf('1. the function alone\n');
fprintf('   variance: the coast''s less the floor''s lift %s | unfloored block as it came %s | correlations kept %s | symmetric, PSD %s\n', ...
    pf(okVar), pf(okPass), pf(okCorr), pf(okPsd));
fprintf('   a coast of no age gives the host''s own back %s | the host''s own P unchanged %s | empty lists unchanged %s\n', ...
    pf(okFresh), pf(okCommit), pf(okEmpty));
fprintf('   never below the host''s own %s | a coast no wider than the host as it came %s | zero and negative host variance %s\n', ...
    pf(okNever), pf(okNarrow), pf(okZero));
fprintf('   sigma handed over against the coast''s, state 13: %.3g of %.3g, the host''s own %.3g, the floor %.3g\n', ...
    sqrt(out(13, 13)), sqrt(Pc(13, 13)), sqrt(P(13, 13)), f13);

%% 2. through the gate, floors on the path
fst = [1 2 5 8 13 16];  fsg = [3.0 3.0 0.5 0.3 0.2 0.1];              % state 16, the clock, is carried above its floor
src = fileread(which('CST_spfParam'));                                 % the copy on the path, the repository's own in the suite
dirFloor = floorDir(src, fst, fsg);
addpath(dirFloor);  clear functions
okLists = isequal(double(CST_spfParam.COAST_SIGMA_FLOOR_STATES), fst) && isequal(double(CST_spfParam.COAST_SIGMA_FLOOR_VALUES), fsg);
[La, ha] = runHost(true);                                              % the host takes the covariance handed over
[Lb, hb] = runHost(false);                                             % the host keeps its own P at the latch
rmpath(dirFloor);  clear functions
okLatch = numel(La.evLatch) == 1 && numel(La.evHandback) == 1 && ha.kLatch == La.evLatch(1) && ha.kCommit == La.evHandback(1);
own = diag(ha.ownLatch);  got = diag(ha.covLatch);  gate = ha.sigLatch(:) .^ 2;
flat = [5 8 13];                                                       % floored, and the coast does not grow on them
okOwn = max(abs(got(flat) - own(flat)) ./ own(flat)) < 1e-12 && all(own(flat) < fsg(3:5)' .^ 2);
wantPos = gate(1:2) - (fsg(1:2)' .^ 2 - own(1:2));
okPos = max(abs(got(1:2) - wantPos) ./ wantPos) < 1e-9 && all(got(1:2) > own(1:2)) && all(got(1:2) < gate(1:2)) && all(own(1:2) < 9);
okFree = abs(got(3) - gate(3)) < 1e-9 * gate(3) && own(16) > fsg(6)^2 && got(16) >= own(16);
okGate = all(ha.sigLatch(1:2) >= 3.0) && all(La.coastSig(ha.kLatch, 1:2) >= 3.0);     % the gate's own sigma keeps the floor
okSym2 = max(max(abs(ha.covLatch - ha.covLatch'))) <= 1e-12 * max(abs(ha.covLatch(:))) ...
    && min(eig((ha.covLatch + ha.covLatch') / 2)) > -1e-9 * max(diag(ha.covLatch));
okCommit2 = isequal(ha.covCommit, ha.ownCommit);
kP = La.evProbStart(1);  fl = {'mode', 'armed', 'dwell', 'qReval', 'cpiRatio', 'ssRatio', 'coastSig', 'pl'};
okHold = isequal(La.evLatch, Lb.evLatch) && ~isempty(Lb.evProbStart) && Lb.evProbStart(1) == kP;
for f = 1:numel(fl)
    a = La.(fl{f});  b = Lb.(fl{f});
    okHold = okHold && isequal(a(1:kP, :), b(1:kP, :));
end
okBack = numel(Lb.evHandback) == 1 && hb.kCommit == Lb.evHandback(1);
ok2 = okLists && okLatch && okOwn && okPos && okFree && okGate && okSym2 && okCommit2 && okHold && okBack;
fprintf('2. through the gate, floors on the path: latch at epoch %d, probation at %d, hand-back at %d\n', ha.kLatch, kP, ha.kCommit);
fprintf('   the lists on the path %s | one latch, one hand-back %s | floored states at the host''s own %s | position less the lift %s\n', ...
    pf(okLists), pf(okLatch), pf(okOwn), pf(okPos));
fprintf('   unfloored and above-floor states as the coast''s %s | the gate''s own sigma keeps the floor %s | symmetric, PSD %s\n', ...
    pf(okFree), pf(okGate), pf(okSym2));
fprintf('   the hand-back gives the trial''s own P %s | the hold the same for a host that keeps its own P %s, its hand-back at %d %s\n', ...
    pf(okCommit2), pf(okHold), hb.kCommit, pf(okBack));
fprintf('   north sigma at the latch: the host''s own %.2f m, handed over %.2f m, the gate''s coast %.2f m, the floor %.2f m\n', ...
    sqrt(own(1)), sqrt(got(1)), ha.sigLatch(1), fsg(1));

%% 3. the repository configuration
[Lr, hr] = runHost(true);
gateR = hr.sigLatch(:) .^ 2;  gotR = diag(hr.covLatch);
ok3 = isempty(CST_spfParam.COAST_SIGMA_FLOOR_STATES) && numel(Lr.evLatch) == 1 && max(abs(gotR(1:3) - gateR) ./ gateR) < 1e-9 ...
    && isequal(hr.covCommit, hr.ownCommit);
fprintf('3. the repository configuration: the covariance handed over at the latch is the gate''s coast covariance %s\n', pf(ok3));

if ok1 && ok2 && ok3, fprintf('=== test_unfloorCov PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d\n=== test_unfloorCov FAIL ===\n', ok1, ok2, ok3); end
end

function [d] = floorDir(src, states, sigmas)
% a folder holding a copy of CST_spfParam.m with the floor lists asked
txt = regexprep(src, 'COAST_SIGMA_FLOOR_STATES = [^;]*;', ['COAST_SIGMA_FLOOR_STATES = ' mat2str(states) ';'], 'once');
txt = regexprep(txt, 'COAST_SIGMA_FLOOR_VALUES = [^;]*;', ['COAST_SIGMA_FLOOR_VALUES = ' mat2str(sigmas) ';'], 'once');
d = tempname();  mkdir(d);
fid = fopen(fullfile(d, 'CST_spfParam.m'), 'w');  fwrite(fid, txt);  fclose(fid);
end

function [L, h] = runHost(takeCov)
% the harness host in closed loop with the gate: a static truth, 14 range rows at 5 m with the receiver clock on state
% 16 and a pressure row, Phi the identity with 2 m^2 per epoch on the position and 0.5 m^2 on the clock, an INS that
% drifts 0.02 m north per coast epoch, and a 30 m north step on every range from epoch 100 to 200. No noise and a
% fixed sky, so the events are the same on every platform. takeCov: the host takes the covariance handed over at the
% latch; false: it takes the state and keeps its own P there. h: at the latch its epoch, the covariance handed over,
% the host's own P+ of that epoch and the gate's own sigma of the hold; at the hand-back its epoch, the covariance
% handed over and the trial's own P+
n = double(CST_gnssHybrid.NO_STATES);  N = 280;  m = 15;  R = 25 * eye(m);
Phi = eye(n);  Q = zeros(n);  Q(1:3, 1:3) = 2.0 * eye(3);  Q(16, 16) = 0.5;
propTel = STRUCT_SPF.setPropTel(Phi, Q);
el = 0.3 + 0.6 * (0.5:13.5)' / 14;  az = 2 * pi * (0:13)' * 5 / 14;
u = [cos(el) .* cos(az), cos(el) .* sin(az), -sin(el)];
H = zeros(m, n);  H(1:14, 1:3) = -u;  H(1:14, 16) = 1;  H(15, 3) = 1;
P0 = 0.01 * eye(n);  P0(1:3, 1:3) = eye(3);  P0(16, 16) = 1;
kf_x = zeros(n, 1);  kf_P = P0;  tr_x = kf_x;  tr_P = P0;  mode = CST_spfMode.NOMINAL;
L = SPF_logInit(N);
h = struct('kLatch', 0, 'covLatch', zeros(n), 'ownLatch', zeros(n), 'sigLatch', zeros(3, 1), 'kCommit', 0, 'covCommit', zeros(n), 'ownCommit', zeros(n));
for k = 1:N
    z = zeros(m, 1);
    if k >= 100 && k <= 200, z(1:14) = H(1:14, 1:3) * [30; 0; 0]; end       % the ranges describe a point 30 m north
    inProb = (mode == CST_spfMode.PROBATION);  kfUpd = (mode == CST_spfMode.NOMINAL);
    if inProb
        [tr_x, tr_P, y, ~, ~, xp, xpP] = kalman_update_step(tr_x, tr_P, z, H, propTel, R);
        post = tr_x;  postP = tr_P;
    else
        [post, postP, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H, propTel, R);
    end
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H, R, m, xp, xpP, post, postP);
    tel = SPF_gate(kfMeas, propTel, true, k == 1);
    L = SPF_logAppend(L, tel, kfMeas);
    mode = tel.info.mode;
    if kfUpd
        kf_x = post;  kf_P = postP;
    else
        [kf_x, kf_P] = SPF_insCoast(kf_x, kf_P, propTel);  kf_x(1) = kf_x(1) + 0.02;
    end
    if tel.info.eventLatched && h.kLatch == 0
        h.kLatch = k;  h.covLatch = tel.nav.covar;  h.ownLatch = postP;  h.sigLatch = tel.nav.sigmaPosition(:);
    end
    if tel.info.eventHandback && h.kCommit == 0
        h.kCommit = k;  h.covCommit = tel.nav.covar;  h.ownCommit = postP;
    end
    if tel.nav.applyCorrection
        kf_x = tel.nav.state;
        if takeCov || tel.info.eventHandback, kf_P = tel.nav.covar; end
    end
    if tel.kfCommand.startTrial, tr_x = kf_x;  tr_P = kf_P; end
end
end

function s = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
