function test_ssReplay()
%% test_ssReplay.m
% tools/ssReplay on the harness scenario (generate_test_data: a genuine closed-loop KF, 480 epochs).
% 1. Clean data through the gate itself: the replay at the gate's own WINDOW_LENGTH must give the log's ssRatio back on
%    every armed epoch, by the path of the comparison and by the path of the lengths; k_FA per length must be the
%    budget's and K_FALSE_ALERT at the gate's length; the stretch must need no allowance; the allowance and the ratio
%    read per epoch must be those SPF_ssMonitor itself gives on the windows a gate of that length holds, and sigma_SS
%    by age must be SPF_ssMonitor's.
% 2. A drag between the floors the tool prints for 10 and for 40 epochs with an allowance of half a metre, injected
%    as the ramp of the generator: while the ramp is on the 40-epoch test must alarm and the 10-epoch test must not,
%    the step back at its end must show apart, from tOff on, and the floors must bracket the drag and sit at the ages
%    their definition gives. The same records read as one clean stretch must need a positive allowance, the one
%    SPF_ssMonitor gives at its worst epoch, and with that allowance given back the largest ratio must be 1. At the
%    first alarm of the long window the anchor of each rule is read: the separation and the coast sigma of the window
%    that alarms and the separation of the coast WINDOW_LENGTH increments back must be SPF_ssMonitor's, on the axis
%    and on its velocity state. The window that alarms opened before the nav had taken the drag's velocity and holds
%    the drag, position and velocity; the coast WINDOW_LENGTH increments back opened inside the drag, inherited its
%    velocity and holds less than a fifth of either: a fall-back on it leaves the drag in the hold.
% 3. One 100 m increment in the records: every length must carry it for exactly its N - 1 tests, need it as allowance
%    at that epoch and be marked as below the need; an allowance row per length, the lengths given out of order, must
%    reach the ratio of its own length; a record that is not finite and an empty one must empty the bank.
% 4. The clean log edited by hand: a hold over epochs 201 to 260, a shadow alarm, a protection level of zero and an
%    input fault. The latch epoch is tested and counted, the hold is not read, the hand-back epoch opens the first
%    window, the epochs after it are left out of the comparison, and each of the other three empties the bank.
% 5. The ramp through the gate with authority over the harness host and a reset request in mid-run: a real latch,
%    real hand-backs and a re-initialisation. The replay must give the log's ssRatio on the latch epoch and carry the
%    first alarm there, be equal to the log on every epoch compared, and hold after the reset only the windows
%    opened since.
% 6. A log that is not this gate's on these records, three ways: written with another B, written with another coast
%    covariance, and on other epochs. The warning must tell them apart: the B read back from the log's own columns,
%    the windows the log names found in the bank with another sigma_SS, and those windows not found at all.
% Run from the repo root: octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; test_ssReplay"
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'tools'));  addpath(fullfile(here, '..'));
prm = kujur_params();  n = prm.n_states;
kCst = CST_spfParam.K_FALSE_ALERT;  nCst = double(CST_spfParam.WINDOW_LENGTH);
nAxes = numel(CST_spfParam.MONITORED_AXES);

%% 1. clean data, the gate's own log
[~, ~, H_all, ~, ~, Phi, Q, scn, z_all, V, P0] = generate_test_data(prm, 7, 0.0, 0.0, [1 0 0]);
propTel = STRUCT_SPF.setPropTel(Phi, Q);
N = scn.N_total;  m = size(z_all, 1);  t = 0.5 * (0:N-1)';
[rec, pt, L] = runHost(z_all, H_all, V, propTel, P0, n, m, N, 1, 0);
fprintf('--- clean data, the log from the gate itself ---\n');
r1 = ssReplay(rec, pt, t, L, [10 20 40]);
arm = logical(L.armed(1:N)) & (L.mode(1:N) == 1);
kBudget = sqrt(2) * erfcinv(prm.P_FA_minus / nAxes ./ [10 20 40]);          % norminv(1 - P_FA- / nAxes / N / 2)
okMatch = r1.matchOf == sum(arm) && r1.matchCount == r1.matchOf && r1.matchOf > 400 && r1.matchMaxDiff < 1e-9 && r1.matchLeftOut == 0 ...
    && isnan(r1.matchFirstDiff) && max(max(abs(squeeze(r1.ratio(arm, 1, :)) - L.ssRatio(arm, :)))) < 1e-9 && isequal(r1.armed, arm) && ~any(r1.latch) ...
    && abs(r1.logKfa - kCst) < 1e-6 && max(abs(r1.logBias)) < 1e-6 && r1.sepOf > 1000 && r1.sepCount == r1.sepOf && r1.sigCount == r1.sepOf;
okK = abs(r1.kFa(1) - kCst) < 1e-9 && max(abs(r1.kFa - kBudget)) < 1e-12 && all(diff(r1.kFa) > 0) && isequal(r1.windows, [10 20 40]) ...
    && abs(r1.dt - 0.5) < 1e-12;
okNeed = all(r1.needB(:) == 0) && all(isfinite(r1.needAt(:))) && ~any(r1.belowNeed(:));
[okBrute, difBrute] = bruteForce(r1, rec, pt, kBudget, [1 3], [150 333 471], n);
% sigma_SS by age is the gate's: the window of nine increments at an armed epoch against SPF_ssMonitor's
k = 333;  sepJ = zeros(n, 1);  covJ = SPF_coastStartCov(rec{k - 9}.postCov);
for i = (k - 8):k
    [sepJ, covJ, rs] = SPF_ssMonitor(sepJ, covJ, rec{i}.postState - rec{i}.priorState, SPF_coastStartCov(rec{i}.postCov), ...
        SPF_coastPropTel(pt{i}), [0 0 0]);
end
okSig = all(all(isfinite(r1.sigMed))) && all(all(diff(r1.sigMed) > 0)) && all(r1.sig95(:) >= r1.sigMed(:) - 1e-12) ...
    && max(abs(double(squeeze(r1.sigAge(k, 9, :)))' - rs.sigmaSeparation) ./ rs.sigmaSeparation) < 1e-6;
ok1 = okMatch && okK && okNeed && okBrute && okSig;
fprintf('  log reproduced %d | k_FA %d | no allowance needed %d | SPF_ssMonitor gives the same allowance and ratio %d (%.1e) | sigma by age %d -> %s\n', ...
    okMatch, okK, okNeed, okBrute, difBrute, okSig, pf(ok1));

%% 2. a drag between the floors of 10 and 40 epochs
B = [0.5 0.5 0.5];
fprintf('--- the same clean data with an allowance of 0.5 m: the floors ---\n');
rB = ssReplay(rec, pt, t, [], [10 40], B);
vShort = rB.vFloorGiven(1, 1);  vLong = rB.vFloorGiven(2, 1);
v = sqrt(vShort * vLong);                                     % m/s, between the two floors
[~, ~, H2, ~, ~, ~, ~, ~, z2] = generate_test_data(prm, 7, 0.0, v * 0.5, [1 0 0]);
[rec2, pt2] = runHost(z2, H2, V, propTel, P0, n, m, N, 0, 0);
fprintf('--- a ramp of %.3f m/s north on epochs 120 to 180, between the floors %.3f and %.3f m/s ---\n', v, vLong, vShort);
r2 = ssReplay(rec2, pt2, t, [], [10 40], B, [t(120) t(181)]);  % tOff: the first epoch without the ramp
on = (120:180)';
floorDef = zeros(2, 1);  ageDef = zeros(2, 1);
for w = 1:2
    a = (1:(rB.windows(w) - 1))';
    [floorDef(w), ia] = min((rB.kFa(w) * rB.sigMed(a, 1) + 0.5) ./ (a * 0.5));  ageDef(w) = a(ia) * 0.5;
end
okFloors = vShort > 1.5 * vLong && all(rB.needB(:) == 0) && abs(rB.vFloorNeed(1, 1) - min(rB.kFa(1) * rB.sigMed(1:9, 1) ./ ((1:9)' * 0.5))) < 1e-12 ...
    && max(abs(rB.vFloorGiven(:, 1) - floorDef)) < 1e-12 && max(abs(rB.vFloorAge(:, 1) - ageDef)) < 1e-12 && all(rB.vFloor95(:) >= rB.vFloorGiven(:) - 1e-12) ...
    && ageDef(2) > ageDef(1);
okDrag = max(r2.ratio(on, 2, 1)) > 1 && max(r2.ratio(on, 1, 1)) < 1 && max(max(r2.ratio(on, 2, 2:3))) < 1 ...
    && r2.firstAlarm(2, 1) >= t(120) && r2.firstAlarm(2, 1) <= t(180) && all(isnan(r2.firstAlarm([1 3 4 5 6]))) ...
    && isequal(r2.maxRatio, reshape(max(r2.ratio(on, :, :), [], 1), 2, 3)) && r2.maxRatio(1, 1) < 1 ...
    && r2.firstAlarmAfter(1, 1) == t(181) && r2.maxRatioAfter(1, 1) > 1 ...                 % the step back: not the ramp caught
    && sum(r2.clean) == 119 && r2.exactUntil == t(N) && isequal(r2.window, [t(120) t(181)]) && all(r2.needB(:) == 0) && all(r2.needAt(:) < t(120));
% the same records read as one clean stretch: a positive allowance, SPF_ssMonitor's at its worst epoch, and silent with it
fprintf('--- the ramp records read as one clean stretch, then with the allowance it asks for ---\n');
rP = ssReplay(rec2, pt2, t, [], [10 40]);
kWorst = [find(t == rP.needAt(1, 1)), find(t == rP.needAt(2, 1))];
[okWorst, ~, needWorst] = bruteForce(rP, rec2, pt2, rP.kFa, [1 2], kWorst, n);
rQ = ssReplay(rec2, pt2, t, [], [10 40], rP.needB);
okPositive = all(rP.needB(:, 1) > 1) && all(rP.belowNeed(:, 1)) && okWorst ...
    && abs(needWorst(1, 1, 1) - rP.needB(1, 1)) < 1e-9 && abs(needWorst(2, 2, 1) - rP.needB(2, 1)) < 1e-9 ...
    && abs(max(rQ.ratio(:)) - 1) < 1e-12 && ~any(rQ.belowNeed(:)) && max(max(abs(rQ.needB - rP.needB))) < 1e-12 ...
    && all(rQ.vFloorGiven(:) > 0) && max(abs(rQ.vFloorGiven(:) - rQ.vFloorNeed(:))) < 1e-12;
% the anchor at the first alarm of the long window: the window that alarms and the coast WINDOW_LENGTH increments back,
% each against SPF_ssMonitor from its own open, on the axis and on the axis' velocity state
kA = find(t == r2.firstAlarm(2, 1));  aOwn = round(r2.alarmAge(2, 1) / 0.5);  velN = CST_spfParam.COAST_VEL_STATES(1);
[sepOwn, covOwn] = coastOf(rec2, pt2, kA - aOwn, kA, n);
[sepCpi, ~] = coastOf(rec2, pt2, kA - nCst, kA, n);
okAnchor = aOwn >= 1 && aOwn <= 39 && r2.alarmCount(2, 1) >= 1 && all(isnan(r2.alarmAge([1 3 4 5 6]))) && all(isnan(r2.ownTakes(1, 1, :))) ...
    && abs(r2.ownTakes(2, 1, 1) - sepOwn(1)) < 1e-9 && abs(r2.ownTakes(2, 1, 2) - sepOwn(velN)) < 1e-9 ...
    && abs(r2.ownSigma(2, 1) - sqrt(covOwn(1, 1))) < 1e-9 ...
    && abs(r2.cpiTakes(2, 1, 1) - sepCpi(1)) < 1e-9 && abs(r2.cpiTakes(2, 1, 2) - sepCpi(velN)) < 1e-9 ...
    && aOwn > nCst && abs(r2.cpiTakes(2, 1, 1)) < 0.2 * abs(r2.ownTakes(2, 1, 1)) && abs(r2.cpiTakes(2, 1, 2)) < 0.2 * abs(r2.ownTakes(2, 1, 2)) ...
    && r2.ownTakes(2, 1, 1) > 0 && r2.ownTakes(2, 1, 2) > 0.5 * v;
ok2 = okFloors && okDrag && okPositive && okAnchor;
fprintf('  floors from sigma by age %d | the long window alarms in the ramp, the short one at the step back %d | a positive allowance, silent with it %d | the anchor of each rule at the alarm %d -> %s\n', ...
    okFloors, okDrag, okPositive, okAnchor, pf(ok2));

%% 3. the windows a length holds, the allowance row of a length, records that cannot be read
recT = rec;  recT{300}.postState(1) = recT{300}.postState(1) + 100;
recS = recT;  recS{20}.postCov(1, 1) = NaN;  recS{60} = [];
fprintf('--- one 100 m increment on epoch 300, a record that is not finite on epoch 20, an empty one on epoch 60 ---\n');
rS = ssReplay(recS, pt, t, [], [10 20 40]);
okSet = true;  okNeedB = true;
for w = 1:3
    Nw = rS.windows(w);
    okSet = okSet && all(rS.ratio(300:(300 + Nw - 2), w, 1) > 1) && rS.ratio(300 + Nw - 1, w, 1) < 1 ...
        && all(rS.need(300:(300 + Nw - 2), w, 1) > 90) && rS.need(300 + Nw - 1, w, 1) < 0;
    okNeedB = okNeedB && abs(rS.needB(w, 1) - 100) < 0.1 && rS.needAt(w, 1) == t(300) && rS.vFloorNeed(w, 1) > 10 * rS.vFloorGiven(w, 1) ...
        && rS.belowNeed(w, 1);
end
okNeedB = okNeedB && all(all(rS.needB(:, 2:3) == 0)) && ~any(any(rS.belowNeed(:, 2:3)));
okFinite = all(isnan(rS.ratio(20, :, 1))) && windowsAt(rS, 21) == 0 && windowsAt(rS, 22) == 1 && windowsAt(rS, 59) == 38 ...
    && all(isnan(rS.ratio(60, :, 1))) && windowsAt(rS, 61) == 0 && windowsAt(rS, 62) == 1 && windowsAt(rS, 110) == 39;
[okBrute3, difBrute3] = bruteForce(rS, recS, pt, kBudget, [1 3], [150 308 309 338 339], n);
fprintf('--- lengths given as 40, 10, 40 with an allowance row for each ---\n');
r3 = ssReplay(recT, pt, t, [], [40 10 40], [200 200 200; 0 0 0; 7 7 7]);
okRows = isequal(r3.windows, [10 40]) && isequal(r3.bias, [0 0 0; 200 200 200]) && all(r3.ratio(isfinite(r3.ratio(:, 2, 1)), 2, 1) < 1) ...
    && r3.ratio(300, 1, 1) > 1 && abs(r3.vFloorGiven(1, 1) - rB.vFloorNeed(1, 1)) < 1e-12 && r3.vFloorGiven(2, 1) > rB.vFloorGiven(2, 1) ...
    && isnan(r3.matchCount) && all(r3.armed) && isequal(r3.belowNeed(:, 1), [true; false]);
ok3 = okSet && okNeedB && okFinite && okBrute3 && okRows;
fprintf('  N - 1 tests per length %d | the increment as allowance %d | the bank empties on a bad record %d | SPF_ssMonitor %d (%.1e) | rows per length %d -> %s\n', ...
    okSet, okNeedB, okFinite, okBrute3, difBrute3, okRows, pf(ok3));

%% 4. the clean log edited by hand
L4 = L;  L4.mode(200:260) = 2;
fprintf('--- the gate log with epochs 200 to 260 logged out of NOMINAL, tOn at epoch 190 ---\n');
r4 = ssReplay(rec, pt, t, L4, [10 40], [], [t(190) t(300)]);
okHold = all(all(isnan(r4.ratio(201:261, :, 1)))) && all(isfinite(r4.ratio(262, :, 1))) && windowsAt(r4, 262) == 1 && windowsAt(r4, 270) == 9 ...
    && windowsAt(r4, 200) == 39 && r4.exactUntil == t(200) && all(isnan(r4.firstAlarm(:))) && all(isnan(r4.firstAlarmAfter(:))) ...
    && sum(r4.clean) == sum(arm(1:189)) && r4.armed(200) && r4.latch(200) && sum(r4.latch) == 1 && ~any(r4.armed(201:261)) && ~r4.tested(261) ...
    && all(r4.maxRatio(:) < 1) && max(abs(squeeze(r4.ratio(200, 1, :)) - squeeze(r1.ratio(200, 1, :)))) < 1e-12 ...
    && r4.matchLeftOut == nCst - 2 && r4.matchCount == r4.matchOf && r4.matchOf == sum(arm) - 61 - (nCst - 2);
L5 = L;  L5.ssRatio(6, 1) = 2;  L5.pl(100) = 0;  L5.inputFault(150) = true;
fprintf('--- the gate log with a shadow alarm on epoch 6, a protection level of zero on epoch 100, an input fault on epoch 150 ---\n');
r5 = ssReplay(rec, pt, t, L5, [10 40]);
okEmpty = windowsAt(r5, 6) == 5 && windowsAt(r5, 7) == 0 && windowsAt(r5, 8) == 1 ...
    && windowsAt(r5, 99) == 39 && windowsAt(r5, 100) == 0 && windowsAt(r5, 101) == 1 ...
    && windowsAt(r5, 149) == 39 && windowsAt(r5, 150) == 0 && windowsAt(r5, 151) == 0 && windowsAt(r5, 152) == 1 ...
    && r5.matchCount < r5.matchOf && isfinite(r5.matchFirstDiff) && numel(r5.matchDiffT) == r5.matchOf - r5.matchCount ...
    && sum(r5.diffLength) == numel(r5.matchDiffT) && r5.diffStart(1) == r5.matchFirstDiff && numel(r5.diffStart) >= 2 ...
    && r5.diffLower == numel(r5.matchDiffT) && r5.diffHigher == 0 && r5.difNamed == r5.difOf && r5.difOf >= 14 && r5.difFound == 0;
ok4 = okHold && okEmpty;
fprintf('  the latch epoch is tested, the hold is not, the comparison leaves the epochs after it out %d | the bank empties where the log says so %d -> %s\n', ...
    okHold, okEmpty, pf(ok4));

%% 5. a real latch, real hand-backs and a re-initialisation: the gate with authority on the ramp
kReset = 330;
[recG, ptG, LG] = runHost(z2, H2, V, propTel, P0, n, m, N, 2, kReset);
kL = LG.evLatch(1);  kB = LG.evHandback(1);
fprintf('--- the ramp through the gate with authority: latch on epoch %d, hand-backs on%s, reset on epoch %d ---\n', kL, sprintf(' %d', LG.evHandback), kReset);
rG = ssReplay(recG, ptG, t, LG, [10 40], [], [t(120) t(181)]);
okLatch = kL >= 120 && LG.mode(kL) == 2 && LG.mode(kL - 1) == 1 && rG.latch(kL) && rG.armed(kL) && rG.exactUntil == t(kL) ...
    && max(abs(squeeze(rG.ratio(kL, 1, :))' - LG.ssRatio(kL, :))) < 1e-9 && (~LG.ssAlarm(kL) || min(rG.firstAlarm(1, :)) == t(kL));
okBack = ~rG.tested(kB) && ~rG.armed(kB) && windowsAt(rG, kB) == 0 && windowsAt(rG, kB + 1) == 1 ...
    && rG.matchLeftOut > 0 && rG.matchCount == rG.matchOf && rG.matchOf > 200 && rG.matchMaxDiff < 1e-9;
okReset = LG.mode(kReset - 1) == 1 && LG.mode(kReset) == 1 && windowsAt(rG, kReset - 1) > 20 && windowsAt(rG, kReset) == 0 ...
    && windowsAt(rG, kReset + 1) == 1 && windowsAt(rG, kReset + 20) == 20 && ~rG.armed(kReset) && any(rG.armed(kReset + (1:20)));
ok5 = okLatch && okBack && okReset;
fprintf('  the latch epoch reads the log''s ssRatio %d | equal to the log outside the epochs after a hand-back %d | only the windows opened since the reset %d -> %s\n', ...
    okLatch, okBack, okReset, pf(ok5));

%% 6. a log that is not this gate's: another B, another coast covariance, other epochs
Bt = [3 2 1];  nRow = size(L.ssSig, 1);
L6 = L;  L6.ssRatio = abs(L.ssSep) ./ (kCst * L.ssSig + repmat(Bt, nRow, 1));
L7 = L;  L7.ssSig = 1.3 * L.ssSig;  L7.ssRatio = abs(L.ssSep) ./ (kCst * L7.ssSig);  L7.ssRatio(L.ssSig <= 0) = 0;
L9 = L;  kPart = 200:215;                 % one stretch written with a coast sigma 1.1 times larger
L9.ssSig(kPart, :) = 1.1 * L.ssSig(kPart, :);  L9.ssRatio(kPart, :) = abs(L.ssSep(kPart, :)) ./ (kCst * L9.ssSig(kPart, :));
L9.ssRatio(L9.ssSig <= 0) = 0;
L8 = L;
shifted = {'mode', 'armed', 'ssRatio', 'ssSep', 'ssSig', 'cpiRatio', 'pl', 'inputFault'};
for i = 1:numel(shifted)
    x = L8.(shifted{i});  L8.(shifted{i}) = [x(61:N, :); x(1:60, :); x(N + 1:end, :)];
end
fprintf('--- the gate log as a gate with B = 3 2 1 m would have written it ---\n');
r6 = ssReplay(rec, pt, t, L6, [10 40]);
fprintf('--- the gate log as a gate with a coast sigma 1.3 times larger would have written it ---\n');
r7 = ssReplay(rec, pt, t, L7, [10 40]);
fprintf('--- the gate log 60 epochs early against the records ---\n');
r8 = ssReplay(rec, pt, t, L8, [10 40]);
okBias = r6.matchCount < r6.matchOf && abs(r6.logKfa - kCst) < 1e-6 && max(abs(r6.logBias - Bt)) < 1e-6 && r6.sepCount == r6.sepOf && r6.sigCount == r6.sepOf ...
    && r6.diffHigher == numel(r6.matchDiffT) && r6.diffLower == 0;
okCov = r7.matchCount < r7.matchOf && abs(r7.logKfa - kCst) < 1e-6 && max(abs(r7.logBias)) < 1e-6 && r7.sepCount == r7.sepOf && r7.sigCount == 0;
okShift = r8.matchCount < r8.matchOf && r8.sepCount < 0.1 * r8.sepOf;
fprintf('--- the gate log with epochs %d to %d written on a coast sigma 1.1 times larger ---\n', kPart(1), kPart(end));
r9 = ssReplay(rec, pt, t, L9, [10 40]);
okPart = r9.matchOf - r9.matchCount == numel(kPart) && numel(r9.diffStart) == 1 && r9.diffStart == t(kPart(1)) && r9.diffLength == numel(kPart) ...
    && r9.diffHigher == numel(kPart) && r9.diffLower == 0 && r9.difOf >= numel(kPart) && r9.difNamed == r9.difOf && r9.difFound == r9.difNamed ...
    && r9.difSig == 0 && abs(r9.logKfa - kCst) < 1e-6 && max(abs(r9.logBias)) < 1e-6;
ok6 = okBias && okCov && okShift && okPart;
fprintf('  the log''s own B is read back %d | a coast covariance that is not the gate''s is told from it %d | a log on other epochs is told from both %d | a stretch on another sigma is named %d -> %s\n', ...
    okBias, okCov, okShift, okPart, pf(ok6));

if ok1 && ok2 && ok3 && ok4 && ok5 && ok6, fprintf('=== test_ssReplay PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d ok4 %d ok5 %d ok6 %d\n=== test_ssReplay FAIL ===\n', ok1, ok2, ok3, ok4, ok5, ok6); end
end

function [rec, pt, L] = runHost(z_all, H_all, V, propTel, P0, n, m, N, gateUse, kReset)
% the harness KF over the scenario, its records and the gate's log. gateUse 0: no gate; 1: the gate watches without
% authority; 2: the gate has authority, the host following it as recovery_nav_sim does (its update refused in COAST,
% the trial filter in PROBATION, the gate's solution taken at a latch and at a commit), with a reset request on kReset
kf_x = zeros(n, 1);  kf_P = P0;  tr_x = kf_x;  tr_P = kf_P;  mode = CST_spfMode.NOMINAL;
rec = cell(N, 1);  pt = cell(N, 1);  L = SPF_logInit(N);
for k = 1:N
    inProbation = (gateUse == 2) && (mode == CST_spfMode.PROBATION);
    updated = (gateUse < 2) || (mode == CST_spfMode.NOMINAL);
    if inProbation
        [tr_x, tr_P, y, ~, ~, xp, xpP] = kalman_update_step(tr_x, tr_P, z_all(:, k), H_all(:, :, k), propTel, V);
        post = tr_x;  postP = tr_P;
    else
        [post, postP, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z_all(:, k), H_all(:, :, k), propTel, V);
    end
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, k), V, m, xp, xpP, post, postP);
    if updated
        kf_x = post;  kf_P = postP;
    else
        [kf_x, kf_P] = SPF_insCoast(kf_x, kf_P, propTel);
    end
    if gateUse > 0
        tel = SPF_gate(kfMeas, propTel, true, k == 1 || k == kReset);
        L = SPF_logAppend(L, tel, kfMeas);
        if gateUse == 2
            mode = tel.info.mode;
            if tel.nav.applyCorrection, kf_x = tel.nav.state;  kf_P = tel.nav.covar; end
            if tel.kfCommand.startTrial, tr_x = kf_x;  tr_P = kf_P; end
        end
    end
    rec{k} = kfMeas;  pt{k} = propTel;
end
end

function [ok, difMax, needAll] = bruteForce(r, rec, pt, kFa, lengths, epochs, n)
% the allowance and the ratio of an epoch from SPF_ssMonitor itself, window by window, with the k_FA given and no B:
% set against the replay's need and, where its B is zero, its ratio
ok = true;  difMax = 0;  needAll = NaN(numel(lengths), numel(epochs), 3);
for iw = 1:numel(lengths)
    w = lengths(iw);
    for ik = 1:numel(epochs)
        k = epochs(ik);
        best = -Inf(1, 3);  bestR = -Inf(1, 3);
        for j = (k - r.windows(w) + 1):(k - 1)
            sepJ = zeros(n, 1);  covJ = SPF_coastStartCov(rec{j}.postCov);
            for i = (j + 1):k
                [sepJ, covJ, rs] = SPF_ssMonitor(sepJ, covJ, rec{i}.postState - rec{i}.priorState, ...
                    SPF_coastStartCov(rec{i}.postCov), SPF_coastPropTel(pt{i}), [0 0 0]);
            end
            for ia = 1:3
                if rs.sigmaSeparation(ia) > 0
                    best(ia)  = max(best(ia),  abs(rs.separation(ia)) - kFa(w) * rs.sigmaSeparation(ia));
                    bestR(ia) = max(bestR(ia), abs(rs.separation(ia)) / (kFa(w) * rs.sigmaSeparation(ia)));
                end
            end
        end
        for ia = 1:3
            needAll(iw, ik, ia) = best(ia);
            e = abs(best(ia) - r.need(k, w, ia));
            if r.bias(w, ia) == 0, e = max(e, abs(bestR(ia) - r.ratio(k, w, ia)) / max(1, bestR(ia))); end
            ok = ok && e < 1e-6;  difMax = max(difMax, e);
        end
    end
end
end

function [sepJ, covJ] = coastOf(rec, pt, kOpen, kNow, n)
% the separation and the coast covariance at epoch kNow of the window opened on epoch kOpen, by SPF_ssMonitor
sepJ = zeros(n, 1);  covJ = SPF_coastStartCov(rec{kOpen}.postCov);
for i = (kOpen + 1):kNow
    [sepJ, covJ] = SPF_ssMonitor(sepJ, covJ, rec{i}.postState - rec{i}.priorState, SPF_coastStartCov(rec{i}.postCov), ...
        SPF_coastPropTel(pt{i}), [0 0 0]);
end
end

function [c] = windowsAt(r, k)
% the windows the bank could test on the north axis on epoch k
c = sum(isfinite(r.sigAge(k, :, 1)));
end

function [s] = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
