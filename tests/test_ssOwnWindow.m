function test_ssOwnWindow()
%% test_ssOwnWindow.m
% The solution separation with a window of its own, and the anchor of a latch by the separation alone, through the gate
% itself (SPF_protectedNav over the harness host of generate_test_data, 480 epochs), on constants that differ from the
% repository's: a copy of CST_spfParam.m with the values asked is written to a temporary folder and put first on the path.
% 1. Equal lengths, an allowance of half a metre on both detectors, clean data: the two banks hold the same windows,
%    and tools/ssReplay gives the gate's ssRatio back on every armed epoch.
% 2. The same gate on a drag between the floors of 10 and 40 epochs: no latch while the drag is on, and the latch at
%    its step back falls back on the CPI's clean close, WINDOW_LENGTH increments back, SS_ANCHOR_OWN or not: at equal
%    lengths no window is older than the anchor's.
% 3. SS_WINDOW_LENGTH 40 with its K_FALSE_ALERT, WINDOW_LENGTH still 10, the same drag: the gate latches while the
%    drag is on, on the separation and not on the CPI, at the epoch the replay of the records without a gate names
%    for 40 epochs; and the replay at the gate's own length gives its log back on every armed epoch compared.
%    With SS_ANCHOR_OWN false the latch falls back on the CPI's clean close, which opened inside the drag and holds
%    less than a fifth of it: the drag stays in the nav. With SS_ANCHOR_OWN true it falls back on the alarming
%    window's own coast: the correction is that window's separation on every state, the one SPF_ssMonitor gives from
%    the window's open and the one the replay reads, and it takes the drag out of the nav, position and velocity.
% 4. The same constants on clean data: no alarm, the protection level of the oldest window, the separation bank
%    filled to 39 windows while the CPI's holds 9, and the log given back by the replay.
% 5. A step both detectors see on the same epoch, SS_ANCHOR_OWN true: the gate keeps the anchor.
% 6. A step the separation alone sees, 16 epochs after the arming, the CPI's deadband set above it: many windows
%    are over their threshold, among them windows opened in the warm-up, and the gate takes the oldest of those
%    opened from the arming epoch on.
% 7. A length of 3 for the separation against 10 for the CPI: the shorter bank closes its windows first, the replay
%    gives the log back, and the drag is latched at its step back, on the same epoch and with the same modes after it
%    as with equal lengths.
% Every latch of every run with authority is set against the rule, the windows recomputed one by one with
% SPF_ssMonitor from their own opens: which coast the gate fell back on, and its correction state by state.
% Run from the repo root: octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; test_ssOwnWindow"
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'tools'));  addpath(fullfile(here, '..'));
prm = kujur_params();  n = prm.n_states;  nAxes = numel(CST_spfParam.MONITORED_AXES);
nCpi = double(CST_spfParam.WINDOW_LENGTH);
k40 = sqrt(2) * erfcinv(prm.P_FA_minus / nAxes / 40);          % norminv(1 - P_FA- / nAxes / 40 / 2)
k3  = sqrt(2) * erfcinv(prm.P_FA_minus / nAxes / 3);
src = fileread(which('CST_spfParam'));                         % the copy on the path, the repository's own in the suite
B = '[0.5 0.5 0.5]';
dirA  = variantDir(src, 10, CST_spfParam.K_FALSE_ALERT, B, B, true);
dirB0 = variantDir(src, 40, k40, B, B, false);
dirB  = variantDir(src, 40, k40, B, B, true);
dirC  = variantDir(src, 3, k3, B, B, true);
dirD  = variantDir(src, 40, k40, B, '[50.0 50.0 50.0]', true);

[~, ~, H_all, ~, ~, Phi, Q, scn, z_all, V, P0] = generate_test_data(prm, 7, 0.0, 0.0, [1 0 0]);
propTel = STRUCT_SPF.setPropTel(Phi, Q);
N = scn.N_total;  m = size(z_all, 1);  t = 0.5 * (0:N-1)';
velN = CST_spfParam.COAST_VEL_STATES(1);
% a step of 20 m north in the measurements, from epoch 200 and from epoch 26, for 60 epochs
zS = z_all;  zE = z_all;
for k = 200:259, zS(:, k) = zS(:, k) + 20.0 * H_all(:, 1, k); end
for k = 26:85,   zE(:, k) = zE(:, k) + 20.0 * H_all(:, 1, k); end

%% 1 and 2. equal lengths with an allowance
addpath(dirA);  clear functions
okCstA = double(CST_spfParam.SS_WINDOW_LENGTH) == 10 && all(CST_spfParam.SS_NOMINAL_BIAS == 0.5) && all(CST_spfParam.CPI_NOMINAL_BIAS == 0.5) ...
    && CST_spfParam.SS_ANCHOR_OWN;
[recA, ptA, LA] = runHost(z_all, H_all, V, propTel, P0, n, m, N, 1);
fprintf('--- equal lengths, an allowance of 0.5 m, clean data ---\n');
rA = ssReplay(recA, ptA, t, LA, [10 40]);
vShort = rA.vFloorGiven(1, 1);  vLong = rA.vFloorGiven(2, 1);  v = sqrt(vShort * vLong);
[~, ~, H2, ~, ~, ~, ~, ~, z2] = generate_test_data(prm, 7, 0.0, v * 0.5, [1 0 0]);
[recA2, ptA2, LA2, ~, fbA] = runHost(z2, H2, V, propTel, P0, n, m, N, 2);
[okRuleA, nOwnA] = checkLatches(recA2, ptA2, LA2, fbA, n, nCpi, 10);
fprintf('--- the records of a ramp of %.3f m/s north on epochs 120 to 180, without a gate: when each length alarms ---\n', v);
[recF, ptF] = runHost(z2, H2, V, propTel, P0, n, m, N, 0);
rF = ssReplay(recF, ptF, t, [], [10 40], [0.5 0.5 0.5], [t(120) t(181)]);
rmpath(dirA);  clear functions
ok1 = okCstA && rA.matchCount == rA.matchOf && rA.matchOf > 400 && rA.matchMaxDiff < 1e-9 ...
    && abs(rA.logKfa - CST_spfParam.K_FALSE_ALERT) < 1e-6 && max(abs(rA.logBias - 0.5)) < 1e-6 && isempty(LA.evLatch);
latchA = LA2.evLatch;
ok2 = vShort > 1.5 * vLong && ~isempty(latchA) && latchA(1) > 180 && isnan(rF.firstAlarm(1, 1)) && rF.firstAlarm(2, 1) >= t(120) && rF.firstAlarm(2, 1) <= t(180) ...
    && okRuleA && nOwnA == 0 && isempty(LA2.evOwnAnchor) && fbA(1).k == latchA(1);
fprintf('  equal lengths: the replay gives the log back %d | a drag between the floors is not latched while it is on, and the latch at its step back falls back on the CPI''s clean close %d\n', ok1, ok2);

%% 3. the separation on 40 epochs, the CPI on 10: the drag, with the anchor and with the alarming window's own coast
addpath(dirB0);  clear functions
okCstB0 = double(CST_spfParam.SS_WINDOW_LENGTH) == 40 && ~CST_spfParam.SS_ANCHOR_OWN;
[recB0, ptB0, LB0, ~, fbB0] = runHost(z2, H2, V, propTel, P0, n, m, N, 2);
[okRuleB0, nOwnB0] = checkLatches(recB0, ptB0, LB0, fbB0, n, nCpi, 40);
rmpath(dirB0);  clear functions
addpath(dirB);  clear functions
okCstB = double(CST_spfParam.SS_WINDOW_LENGTH) == 40 && double(CST_spfParam.WINDOW_LENGTH) == 10 && abs(CST_spfParam.K_FALSE_ALERT - k40) < 1e-12 ...
    && CST_spfParam.SS_ANCHOR_OWN;
pool = STRUCT_SPF.zeroMonitorPool;
okSize = numel(pool.ssActive) == 40 && numel(pool.active) == 10 && size(pool.ssCoastCovariance, 3) == 40 && size(pool.innovationBuffer, 3) == 10;
[recB2, ptB2, LB2, ~, fbB] = runHost(z2, H2, V, propTel, P0, n, m, N, 2);
[okRuleB, nOwnB] = checkLatches(recB2, ptB2, LB2, fbB, n, nCpi, 40);
fprintf('--- the separation on 40 epochs, the CPI on 10, the same ramp through the gate with authority ---\n');
rB2 = ssReplay(recB2, ptB2, t, LB2, [10 40], [], [t(120) t(181)]);
aOwn = round(rB2.alarmAge(2, 1) / 0.5);
kL = 0;
if ~isempty(LB2.evLatch), kL = LB2.evLatch(1); end
kL0 = 0;
if ~isempty(LB0.evLatch), kL0 = LB0.evLatch(1); end
okLatch = okCstB0 && okCstB && okSize && kL >= 120 && kL <= 180 && t(kL) == rF.firstAlarm(2, 1) && LB2.ssAlarm(kL) && ~LB2.cpiAlarm(kL) && kL0 == kL ...
    && rB2.matchCount == rB2.matchOf && rB2.matchOf > 100 && rB2.matchMaxDiff < 1e-9 && rB2.exactUntil == t(kL);
% SS_ANCHOR_OWN false: the CPI's clean close, the one the replay reads as cpiTakes; the drag stays in the nav
okAnchor0 = okRuleB0 && nOwnB0 == 0 && isempty(LB0.evOwnAnchor) && fbB0(1).k == kL ...
    && abs(fbB0(1).correction(1) + rB2.cpiTakes(2, 1, 1)) < 1e-9 && abs(fbB0(1).correction(velN) + rB2.cpiTakes(2, 1, 2)) < 1e-9 ...
    && abs(fbB0(1).after(1)) > 0.8 * abs(fbB0(1).before(1)) && abs(fbB0(1).after(velN)) > 0.8 * abs(fbB0(1).before(velN));
% SS_ANCHOR_OWN true: the alarming window's own coast, the one the replay reads as ownTakes; the drag is taken out
okOwn = okRuleB && nOwnB >= 1 && fbB(1).k == kL && fbB(1).own && any(LB2.evOwnAnchor == kL) && aOwn > nCpi && fbB(1).anchorEpoch == kL - aOwn ...
    && abs(fbB(1).correction(1) + rB2.ownTakes(2, 1, 1)) < 1e-9 && abs(fbB(1).correction(velN) + rB2.ownTakes(2, 1, 2)) < 1e-9 ...
    && abs(fbB(1).after(1)) < 0.2 * abs(fbB(1).before(1)) && abs(fbB(1).after(velN)) < 0.2 * abs(fbB(1).before(velN)) && abs(fbB(1).before(1)) > 0.5 ...
    && abs(rB2.cpiTakes(2, 1, 1)) < 0.2 * abs(rB2.ownTakes(2, 1, 1)) && abs(rB2.cpiTakes(2, 1, 2)) < 0.2 * abs(rB2.ownTakes(2, 1, 2));
ok3 = okLatch && okAnchor0 && okOwn;
fprintf('  the longer separation latches the drag, at the epoch the replay names (%d) %d | on the anchor the nav north goes %+.2f to %+.2f m, %+.3f to %+.3f m/s %d | on the window that alarms, %.1f s old, %+.2f to %+.2f m, %+.3f to %+.3f m/s %d\n', ...
    kL, okLatch, fbB0(1).before(1), fbB0(1).after(1), fbB0(1).before(velN), fbB0(1).after(velN), okAnchor0, ...
    aOwn * 0.5, fbB(1).before(1), fbB(1).after(1), fbB(1).before(velN), fbB(1).after(velN), okOwn);

%% 4 and 5. the same constants on clean data, and on a step both detectors see
[recB, ptB, LB, poolEnd] = runHost(z_all, H_all, V, propTel, P0, n, m, N, 1);
fprintf('--- the same constants on clean data ---\n');
rB = ssReplay(recB, ptB, t, LB, [10 40]);
[recS, ptS, LS, ~, fbS] = runHost(zS, H_all, V, propTel, P0, n, m, N, 2);
[okRuleS, nOwnS, nOverS] = checkLatches(recS, ptS, LS, fbS, n, nCpi, 40);
rmpath(dirB);  clear functions
armB = logical(LB.armed(1:N)) & (LB.mode(1:N) == 1);
ok4 = isempty(LB.evLatch) && ~any(LB.ssAlarm(1:N)) && ~any(LB.cpiAlarm(1:N)) && rB.matchCount == rB.matchOf && rB.matchOf == sum(armB) ...
    && rB.matchMaxDiff < 1e-9 && sum(poolEnd.ssActive) == 39 && sum(poolEnd.active) == 9 && max(poolEnd.ssWindowAge) == 39 ...
    && max(LB.pl(armB)) > 1.2 * max(LA.pl(armB)) && abs(rB.logKfa - k40) < 1e-6;
kS = 0;
if ~isempty(LS.evLatch), kS = LS.evLatch(1); end
ok5 = okRuleS && kS >= 200 && kS <= 202 && LS.ssAlarm(kS) && LS.cpiAlarm(kS) && ~fbS(1).own && nOverS(1) > nCpi + 1 && ~any(LS.evOwnAnchor == kS);
fprintf('  clean data: silent, 39 and 9 windows, the log given back %d | a step both detectors see on epoch %d, %d windows over their threshold: the gate keeps the anchor %d\n', ...
    ok4, kS, nOverS(1), ok5);

%% 6. a step the separation alone sees, 16 epochs after the arming
addpath(dirD);  clear functions
okCstD = all(CST_spfParam.CPI_NOMINAL_BIAS == 50) && all(CST_spfParam.SS_NOMINAL_BIAS == 0.5) && CST_spfParam.SS_ANCHOR_OWN;
[recE, ptE, LE, ~, fbE] = runHost(zE, H_all, V, propTel, P0, n, m, N, 2);
[okRuleE, nOwnE, nOverE, nOlderE] = checkLatches(recE, ptE, LE, fbE, n, nCpi, 40);
rmpath(dirD);  clear functions
kArm = find(LE.armed(1:N), 1);  kE = 0;
if ~isempty(LE.evLatch), kE = LE.evLatch(1); end
ok6 = okCstD && okRuleE && nOwnE >= 1 && kE >= 26 && kE <= 28 && LE.ssAlarm(kE) && ~LE.cpiAlarm(kE) && fbE(1).own && fbE(1).anchorEpoch == kArm ...
    && kE - kArm > nCpi && nOverE(1) > kE - kArm && nOlderE(1) >= 1 ...
    && abs(fbE(1).after(1)) < 0.2 * abs(fbE(1).before(1)) && abs(fbE(1).before(1)) > 1.0;
fprintf('  a step the separation alone sees on epoch %d, armed on %d: %d windows over their threshold, %d of them from the warm-up; the gate takes the one opened on the arming epoch %d\n', ...
    kE, kArm, nOverE(1), nOlderE(1), ok6);

%% 7. a separation shorter than the CPI
addpath(dirC);  clear functions
okCstC = double(CST_spfParam.SS_WINDOW_LENGTH) == 3;
[recC, ptC, LC, poolC] = runHost(z_all, H_all, V, propTel, P0, n, m, N, 1);
[~, ~, LC2] = runHost(z2, H2, V, propTel, P0, n, m, N, 2);
fprintf('--- the separation on 3 epochs, the CPI on 10, clean data ---\n');
rC = ssReplay(recC, ptC, t, LC, [3 10]);
rmpath(dirC);  clear functions
ok7 = okCstC && sum(poolC.ssActive) == 2 && sum(poolC.active) == 9 && isempty(LC.evLatch) && rC.matchCount == rC.matchOf && rC.matchMaxDiff < 1e-9 ...
    && isequal(LC.mode(1:N), LA.mode(1:N)) && isequal(LC2.evLatch, LA2.evLatch) && isequal(LC2.mode(1:N), LA2.mode(1:N)) && ~isempty(LC2.evLatch) ...
    && isempty(LC2.evOwnAnchor);
fprintf('  a separation shorter than the CPI: 2 and 9 windows, the log given back, the drag latched at its step back as with equal lengths %d\n', ok7);

rmdir(dirA, 's');  rmdir(dirB0, 's');  rmdir(dirB, 's');  rmdir(dirC, 's');  rmdir(dirD, 's');
okBack = double(CST_spfParam.SS_WINDOW_LENGTH) == double(CST_spfParam.WINDOW_LENGTH) && all(CST_spfParam.SS_NOMINAL_BIAS == 0) && ~CST_spfParam.SS_ANCHOR_OWN;
if ok1 && ok2 && ok3 && ok4 && ok5 && ok6 && ok7 && okBack, fprintf('=== test_ssOwnWindow PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d ok4 %d ok5 %d ok6 %d ok7 %d back %d\n=== test_ssOwnWindow FAIL ===\n', ok1, ok2, ok3, ok4, ok5, ok6, ok7, okBack); end
end

function [d] = variantDir(src, ssLength, kFa, ssBias, bias, ownAnchor)
% a folder holding a copy of CST_spfParam.m with the separation's window, its threshold, the two allowances and the
% anchor switch asked
txt = regexprep(src, 'SS_WINDOW_LENGTH = uint8\(\d+\);', sprintf('SS_WINDOW_LENGTH = uint8(%d);', ssLength), 'once');
txt = regexprep(txt, 'K_FALSE_ALERT = [0-9.]+;', sprintf('K_FALSE_ALERT = %.15f;', kFa), 'once');
txt = regexprep(txt, 'SS_NOMINAL_BIAS = \[[0-9. ]+\];', ['SS_NOMINAL_BIAS = ' ssBias ';'], 'once');
txt = regexprep(txt, '(\s)CPI_NOMINAL_BIAS = \[[0-9. ]+\];', ['$1CPI_NOMINAL_BIAS = ' bias ';'], 'once');
if ownAnchor, flag = 'true'; else, flag = 'false'; end
txt = regexprep(txt, 'SS_ANCHOR_OWN = (true|false);', ['SS_ANCHOR_OWN = ' flag ';'], 'once');
d = tempname();  mkdir(d);
fid = fopen(fullfile(d, 'CST_spfParam.m'), 'w');  fwrite(fid, txt);  fclose(fid);
end

function [rec, pt, L, pool, fb] = runHost(z_all, H_all, V, propTel, P0, n, m, N, gateUse)
% the harness KF over the scenario, its records and the gate's log. gateUse 0: no gate; 1: the gate watches without
% authority; 2: the gate has authority, the host following it as recovery_nav_sim does. The gate is SPF_protectedNav
% with its state kept here, so that the pool can be read at the end. fb: one entry per latch, its epoch, the
% correction, the nav before and after it (the truth of the scenario is zero, so the nav is its own error), whether
% the fall-back was on a separation window's own coast, and the epoch stamp of the coast fallen back on
kf_x = zeros(n, 1);  kf_P = P0;  tr_x = kf_x;  tr_P = kf_P;  mode = CST_spfMode.NOMINAL;
rec = cell(N, 1);  pt = cell(N, 1);  L = SPF_logInit(N);
sys = STRUCT_SPF.zeroSys;  sys.coastCov = P0;
fb = struct('k', {}, 'correction', {}, 'before', {}, 'after', {}, 'own', {}, 'anchorEpoch', {});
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
        [sys, tel] = SPF_protectedNav(sys, kfMeas, propTel, k);
        L = SPF_logAppend(L, tel, kfMeas);
        if gateUse == 2
            mode = tel.info.mode;
            if tel.info.eventLatched
                fb(end + 1) = struct('k', k, 'correction', tel.nav.correction, 'before', post, 'after', tel.nav.state, ...
                    'own', tel.info.eventOwnAnchor, 'anchorEpoch', double(tel.info.eventAnchorEpoch)); %#ok<AGROW>
            end
            if tel.nav.applyCorrection, kf_x = tel.nav.state;  kf_P = tel.nav.covar; end
            if tel.kfCommand.startTrial, tr_x = kf_x;  tr_P = kf_P; end
        end
    end
    rec{k} = kfMeas;  pt{k} = propTel;
end
pool = sys.pool;
if isempty(fb), fb(1).k = 0;  fb(1).correction = zeros(n, 1);  fb(1).before = zeros(n, 1);  fb(1).after = zeros(n, 1);  fb(1).own = false;  fb(1).anchorEpoch = 0; end
end

function [ok, nOwn, nOver, nOlder] = checkLatches(rec, pt, L, fb, n, nCpi, ssLength)
% every latch of a run against the rule, with the constants on the path. The separation windows the gate held on the
% latch epoch are recomputed one by one with SPF_ssMonitor from their own opens: those opened from the arming or the
% last hand-back epoch on, and for the count the older ones as well. The gate must have fallen back on the own coast
% of the oldest of the first that is over its threshold, when SS_ANCHOR_OWN is true, that window has more than
% WINDOW_LENGTH increments and the CPI did not alarm on that epoch; its correction is then that window's separation on
% every state and the epoch stamp its open. Otherwise the correction is the separation of the coast WINDOW_LENGTH
% increments back, the CPI's clean close, when that coast lies inside the armed stretch.
% nOwn: the latches that fell back on a window's own coast. nOver: per latch, the windows over their threshold.
% nOlder: per latch, those of them opened before the arming or the hand-back
ok = true;  nOwn = 0;  nOver = zeros(1, numel(fb));  nOlder = zeros(1, numel(fb));
ownOn = logical(CST_spfParam.SS_ANCHOR_OWN);
bias = double(CST_spfParam.SS_NOMINAL_BIAS);
count = double(L.count);
kArmAll = find(diff([false; logical(L.armed(1:count))]) > 0);      % the arming epochs, logged armed
for i = 1:numel(fb)
    k = fb(i).k;
    if k == 0, continue; end
    kArm = kArmAll(find(kArmAll <= k, 1, 'last'));
    kHb = max([0, L.evHandback(L.evHandback < k)]);
    kTrust = max([kArm, kHb]);
    isReturn = any(L.evReturn == k);
    jOwn = 0;  sepOwn = zeros(n, 1);
    for j = max(1, k - (ssLength - 1)):(k - 1)
        [sepJ, ~, alarmJ] = coastOf(rec, pt, j, k, n, bias);
        if alarmJ
            nOver(i) = nOver(i) + 1;
            if j < kTrust
                nOlder(i) = nOlder(i) + 1;
            elseif jOwn == 0
                jOwn = j;  sepOwn = sepJ;                         % the oldest the gate may take
            end
        end
    end
    expectOwn = ownOn && (jOwn > 0) && (k - jOwn > nCpi) && ~L.cpiAlarm(k) && ~isReturn;
    if expectOwn
        nOwn = nOwn + 1;
        ok = ok && fb(i).own && fb(i).anchorEpoch == jOwn && max(abs(fb(i).correction + sepOwn)) < 1e-9 && any(L.evOwnAnchor == k);
    else
        ok = ok && ~fb(i).own && ~any(L.evOwnAnchor == k);
        if ~isReturn && (k - nCpi >= kTrust + nCpi)               % the anchor is then a clean close of the armed stretch
            sepCpi = coastOf(rec, pt, k - nCpi, k, n, bias);
            ok = ok && max(abs(fb(i).correction + sepCpi)) < 1e-9;
        end
    end
end
end

function [sepJ, covJ, alarmJ] = coastOf(rec, pt, kOpen, kNow, n, bias)
% the separation and the coast covariance at epoch kNow of the window opened on epoch kOpen, by SPF_ssMonitor, and
% whether its test alarms there with the allowance given
sepJ = zeros(n, 1);  covJ = SPF_coastStartCov(rec{kOpen}.postCov);  alarmJ = false;
for i = (kOpen + 1):kNow
    [sepJ, covJ, rs] = SPF_ssMonitor(sepJ, covJ, rec{i}.postState - rec{i}.priorState, SPF_coastStartCov(rec{i}.postCov), ...
        SPF_coastPropTel(pt{i}), bias);
    alarmJ = rs.anyAlarm;
end
end
