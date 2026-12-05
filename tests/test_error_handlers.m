%% test_error_handlers.m
% Numerical exception handlers of the gate (audit of every division,
% solve, sqrt, index and NaN path on the runtime path):
%   1. SPF_cpiMonitor: a rank-deficient S gives a finite statistic, a
%      non-finite S is flagged (solveFault), a PD S alarms on a bias and
%      matches the explicit f'(S\g) form.
%   2. SPF_revalidation: an indefinite residual covariance cannot pass
%      (q < 0); a PD one reproduces r'(S\r) and the REVAL_MIN_MEAS floor.
%   3. numMeas > MAX_MEAS is clamped in both kfMeas builders and flagged.
%   4. a non-finite input epoch resets the gate (inputFault), nothing
%      enters the persistent state, and the gate runs on cleanly.
%   5. warm-up arming: the monitors stay disarmed (no latch possible) for
%      the first ARM_EPOCHS qualifying epochs, arm afterwards, and a gross
%      spoof once armed latches onto an anchor stamped with a real epoch
%      (eventAnchorEpoch >= 1, never the 'none' sentinel 0).
%   6. the hold limit and the reset flag: coastBudgetExceeded is false
%      before the latch and through a hold until the hold counter passes
%      COAST_BUDGET_EPOCHS, and rises exactly one epoch past it. The limit
%      alone raises it: with a coast covariance that grows fast,
%      K_MD * max(sigma_C), the level the gate reports in
%      nav.sigmaPosition, passes ARM_PL_MAX early in the hold and the flag
%      stays down; with a Q too small to grow sigma_C at all it rises at
%      the same epoch.
%   7. re-validation dwell in COAST: an epoch with too few rows to test (no
%      GNSS, or baro only) holds the count, a failed test resets it, and the
%      dwell still opens PROBATION after REVAL_DWELL_REQUIRED passes.
% Run from the repo root (MATLAB, or Octave with tools/octave_shim).

n    = CST_gnssHybrid.NO_STATES;
mMax = double(CST_spfParam.MAX_MEAS);
N    = double(CST_spfParam.WINDOW_LENGTH);
rng(7);

%% 1. SPF_cpiMonitor with a singular / PD innovation covariance
fprintf('SPF_cpiMonitor exception handler (non-PD S) ...\n');
m = 4;  P = eye(n);
H = zeros(m, n); H(:, 1:3) = randn(m, 3); H(4, :) = H(3, :);      % rows 3 and 4 identical
innBuf = zeros(mMax, N); sBuf = zeros(mMax, mMax, N); hBuf = zeros(mMax, n, N);
numBuf = uint8(m) * ones(N, 1, 'uint8');
bias = zeros(n, 1); bias(1) = 5.0;                                 % 5 m along axis 1
for k = 1:N
    Rsing = diag([1 1 0 0]);                                       % zero noise on the duplicated rows
    S = H * P * H' + Rsing;
    innBuf(1:m, k) = H * bias + 0.1 * randn(m, 1);
    sBuf(1:m, 1:m, k) = S;  hBuf(1:m, :, k) = H;
end
[alarmSing, qSing, ~, faultSing] = SPF_cpiMonitor(innBuf, sBuf, hBuf, numBuf, 1, 0.0);
% with the SVD pseudo-inverse a rank-deficient S is not an error: the
% statistic must simply stay finite (no NaN/Inf) whether or not it alarms
okSing = isfinite(qSing) && (qSing >= 0);
fprintf('  singular S (duplicated row, zero noise): q = %.2f finite, alarm = %d, solveFault = %d -> %s\n', ...
    qSing, alarmSing, faultSing, pf(okSing));
sNan = sBuf; sNan(1, 1, 1) = NaN;                                  % an unusable S must be flagged
[~, qNan, ~, faultNan] = SPF_cpiMonitor(innBuf, sNan, hBuf, numBuf, 1, 0.0);
okNan = faultNan && isfinite(qNan);
fprintf('  non-finite S: solveFault = %d, q finite = %d -> %s\n', faultNan, isfinite(qNan), pf(okNan));
okSing = okSing && okNan;

qRef = 0;
for k = 1:N
    S = H * P * H' + eye(m);  sBuf(1:m, 1:m, k) = S;
    g = innBuf(1:m, k); f = H(:, 1);
    qRef = qRef + (f' * (S \ g))^2 / (f' * (S \ f));               % explicit Eq. 17/20/29 form
end
[alarmPD, qPD, ~, faultPD] = SPF_cpiMonitor(innBuf, sBuf, hBuf, numBuf, 1, 0.0);
okPD = alarmPD && ~faultPD && abs(qPD - qRef) < 1e-9 * max(1, qRef);
fprintf('  PD S, 5 m bias: alarm = %d, |q_matrixInv - q_explicit| = %.1e -> %s\n\n', alarmPD, abs(qPD - qRef), pf(okPD));
ok1 = okSing && okPD;

%% 2. SPF_revalidation with an indefinite / PD residual covariance
fprintf('SPF_revalidation exception handler (non-PD residual covariance) ...\n');
m = 5;
Hr = zeros(mMax, n); Hr(1:m, 1:3) = randn(m, 3);
Rr = zeros(mMax); Rr(1:m, 1:m) = eye(m);
inn = zeros(mMax, 1); inn(1:m) = 0.5 * randn(m, 1);
Pc = eye(n); Pc(1, 1) = -50;                                       % negative variance along state 1
Hbad = zeros(mMax, n); Hbad(1:m, 1) = 1.0;                         % every row observes state 1 -> diag < 0
[passBad, qBad, faultBad] = SPF_revalidation(inn, Hbad, Rr, m, zeros(n, 1), Pc);
okBad = ~passBad && faultBad;                                      % negative variance: flagged, never a pass
fprintf('  indefinite P_C: passed = %d (q = %g, solveFault = %d) -> %s\n', passBad, qBad, faultBad, pf(okBad));
Pc = 4 * eye(n);
Sr = Hr(1:m, :) * Pc * Hr(1:m, :)' + eye(m);
qRefR = inn(1:m)' * (Sr \ inn(1:m));
[passGood, qGood, faultGood] = SPF_revalidation(inn, Hr, Rr, m, zeros(n, 1), Pc);
okGood = passGood && ~faultGood && abs(qGood - qRefR) < 1e-9 * max(1, qRefR);
[passFew, ~, ~] = SPF_revalidation(inn, Hr, Rr, 1, zeros(n, 1), Pc);    % pressure-only style epoch
okFew = ~passFew;
fprintf('  PD P_C: passed = %d, |q_matrixInv - q_explicit| = %.1e -> %s | numMeas = 1 cannot pass -> %s\n\n', ...
    passGood, abs(qGood - qRefR), pf(okGood), pf(okFew));
ok2 = okBad && okGood && okFew;

%% 3. numMeas beyond MAX_MEAS
fprintf('numMeas > MAX_MEAS clamp ...\n');
mBig = mMax + 1;
yBig = randn(mBig, 1); Hbig = randn(mBig, n); Rbig = eye(mBig);
kfMeasBig = STRUCT_SPF.kfMeasFromUpdate(yBig, Hbig, Rbig, mBig, zeros(n, 1), eye(n), zeros(n, 1), eye(n));
okFrom = (kfMeasBig.numMeas == CST_spfParam.MAX_MEAS) && kfMeasBig.numMeasClamped ...
    && isequal(size(kfMeasBig.innovation), [mMax 1]) && isequal(size(kfMeasBig.obsMatrix), [mMax n]) ...
    && isequal(size(kfMeasBig.innovationCov), [mMax mMax]);
kfMeasSet = STRUCT_SPF.setKfMeas(zeros(mMax, 1), eye(mMax), zeros(mMax, n), eye(mMax), mMax + 5, zeros(n, 1), zeros(n, 1), eye(n));
okSet = (kfMeasSet.numMeas == CST_spfParam.MAX_MEAS) && kfMeasSet.numMeasClamped;
propTelI = STRUCT_SPF.zeroPropTel;
tel = SPF_gate(kfMeasBig, propTelI, true, true);           % must run, and report the clamp
okRun = tel.info.numMeasClamped && (tel.info.mode == CST_spfMode.NOMINAL);
ok3 = okFrom && okSet && okRun;
fprintf('  kfMeasFromUpdate(%d rows) -> numMeas %d, clamped %d, fixed layout %d | setKfMeas(%d) -> %d | gate runs, flags %d -> %s\n\n', ...
    mBig, kfMeasBig.numMeas, kfMeasBig.numMeasClamped, okFrom, mMax + 5, kfMeasSet.numMeas, tel.info.numMeasClamped, pf(ok3));

%% 4./5. non-finite input epoch, and the warm-up arming
fprintf('Non-finite input and warm-up arming ...\n');
prm_boot = kujur_params();
[~, ~, H_all, ~, ~, Phi, Q, ~, z_all, V, P0] = generate_test_data(prm_boot, 5, 0.0, 0.0, [0 0 1]);
propTel = STRUCT_SPF.setPropTel(Phi, Q);
mm = size(z_all, 1);
kf_x = zeros(n, 1); kf_P = P0;
faultSeen = false; alarmsAfter = 0; finiteOK = true; modeOK = true;
for k = 1:60
    [kf_x, kf_P, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z_all(:, k), H_all(:, :, k), propTel, V);
    if k == 21, y(3) = NaN; end                                    % one corrupted epoch
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, k), V, mm, xp, xpP, kf_x, kf_P);
    tel = SPF_gate(kfMeas, propTel, true, k == 1);
    if k == 21
        faultSeen = tel.info.inputFault && (tel.info.mode == CST_spfMode.NOMINAL) && ~tel.nav.applyCorrection;
    elseif k > 21
        alarmsAfter = alarmsAfter + (tel.info.ssAlarm || tel.info.cpiAlarm);
        finiteOK = finiteOK && isfinite(tel.info.maxProtectionLevel) && all(isfinite(tel.nav.sigmaPosition)) && ~tel.info.inputFault;
        modeOK = modeOK && (tel.info.mode == CST_spfMode.NOMINAL);
    end
end
ok4 = faultSeen && (alarmsAfter == 0) && finiteOK && modeOK;
fprintf('  NaN at epoch 21: inputFault = %d | epochs 22-60: alarms %d, finite %d, NOMINAL %d -> %s\n', ...
    faultSeen, alarmsAfter, finiteOK, modeOK, pf(ok4));

nArm = double(CST_spfParam.ARM_EPOCHS);
% 5a. unarmed: a gross spoof at epoch 4 can neither alarm nor latch
kf_x = zeros(n, 1); kf_P = P0; kSpoofEarly = 4;
armedEarly = false; earlyAlarm = false; earlyLatch = false;
for k = 1:(nArm - 1)
    z = z_all(:, k); if k == kSpoofEarly, z = z + 50.0; end
    [kf_x, kf_P, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H_all(:, :, k), propTel, V);
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, k), V, mm, xp, xpP, kf_x, kf_P);
    tel = SPF_gate(kfMeas, propTel, true, k == 1);
    armedEarly = armedEarly || tel.info.armed;
    earlyAlarm = earlyAlarm || tel.info.ssAlarm || tel.info.cpiAlarm;
    earlyLatch = earlyLatch || tel.info.eventLatched || (tel.info.mode ~= CST_spfMode.NOMINAL);
end
ok5a = ~armedEarly && ~earlyAlarm && ~earlyLatch;
fprintf('  50 m spoof at epoch %d, epochs 1-%d (unarmed): armed %d, alarm %d, latch %d (expect 0 0 0) -> %s\n', ...
    kSpoofEarly, nArm - 1, armedEarly, earlyAlarm, earlyLatch, pf(ok5a));
% 5b. clean start, armed from epoch ARM_EPOCHS, gross spoof once armed latches
kf_x = zeros(n, 1); kf_P = P0; anchorEpoch = -1; latched = false; latchEpoch = -1;
kSpoof = nArm + 4; armedLate = true; cleanLatch = false; inhibitUnarmed = false; inhibitArmed = true; inhibitAfter = true;
for k = 1:(nArm + 10)
    z = z_all(:, k); if k >= kSpoof, z = z + 50.0; end
    [kf_x, kf_P, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H_all(:, :, k), propTel, V);
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, k), V, mm, xp, xpP, kf_x, kf_P);
    tel = SPF_gate(kfMeas, propTel, true, k == 1);
    if k < nArm
        armedLate = armedLate && ~tel.info.armed;                  % disarmed before ARM_EPOCHS
    elseif k < kSpoof
        armedLate = armedLate && tel.info.armed;                   % armed from epoch ARM_EPOCHS on
        cleanLatch = cleanLatch || tel.info.eventLatched;          % clean data: no latch
    end
    if tel.info.eventLatched && ~latched
        latched = true; anchorEpoch = double(tel.info.eventAnchorEpoch); latchEpoch = k;
    end
    if k < nArm
        inhibitUnarmed = inhibitUnarmed || tel.info.resetInhibit;   % warm-up: the gate cannot judge, the host may reset
    elseif ~latched
        inhibitArmed = inhibitArmed && tel.info.resetInhibit;       % armed and clean: the discrepancy is the gate's to judge
    else
        inhibitAfter = inhibitAfter && tel.info.resetInhibit;       % latch + coast: held off
    end
end
ok5b = armedLate && ~cleanLatch && latched && (anchorEpoch >= 1) && (latchEpoch >= kSpoof) ...
    && ~inhibitUnarmed && inhibitArmed && inhibitAfter;
fprintf('  clean start: armed exactly from epoch %d: %d, no clean latch: %d | 50 m spoof from epoch %d: latched = %d at epoch %d, eventAnchorEpoch = %d (expect >= 1) | resetInhibit in the warm-up %d, armed and clean %d, from latch %d (expect 0 1 1) -> %s\n\n', ...
    nArm, armedLate, ~cleanLatch, kSpoof, latched, latchEpoch, anchorEpoch, inhibitUnarmed, inhibitArmed, inhibitAfter, pf(ok5b));
% 5c. a row dropout with the PL inside pauses the count (arm one epoch
%     later); a PL above ARM_PL_MAX restarts it (arm ARM_EPOCHS after it)
armAtPause = -1; armAtRestart = -1;
for variant = 1:2
    kf_x = zeros(n, 1); kf_P = P0; armAt = -1;
    for k = 1:(2 * nArm + 5)
        [kf_x, kf_P, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z_all(:, k), H_all(:, :, k), propTel, V);
        kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, k), V, mm, xp, xpP, kf_x, kf_P);
        if k == 5
            if variant == 1
                kfMeas.numMeas = uint8(1);                         % dropout, PL still inside
            else
                kfMeas.postCov = kfMeas.postCov + 1e6 * eye(n);    % PL far outside the limit
            end
        end
        tel = SPF_gate(kfMeas, propTel, true, k == 1);
        if tel.info.armed && (armAt < 0), armAt = k; end
    end
    if variant == 1, armAtPause = armAt; else, armAtRestart = armAt; end
end
ok5c = (armAtPause == nArm + 1) && (armAtRestart == nArm + 5);
fprintf('  dropout at epoch 5 -> armed at %d (expect %d) | PL outside at epoch 5 -> armed at %d (expect %d) -> %s\n\n', ...
    armAtPause, nArm + 1, armAtRestart, nArm + 5, pf(ok5c));
ok5 = ok5a && ok5b && ok5c;

%% 6. the hold limit alone raises the reset flag
fprintf('Hold limit and the reset flag (coastEpochs vs COAST_BUDGET_EPOCHS; the coast PL frees nothing) ...\n');
kMd = CST_spfParam.K_MISSED_DETECTION; plMax = CST_spfParam.ARM_PL_MAX;
belt = double(CST_spfParam.COAST_BUDGET_EPOCHS);
nz = size(z_all, 2);
% 6a. a coast covariance that grows fast: the coast's protection level passes
%     ARM_PL_MAX early in the hold and the flag stays down; it is the hold
%     counter on every epoch of the hold, up to the limit
propTelBig = STRUCT_SPF.setPropTel(Phi, 1e3 * Q);               % fast-growing coast covariance
kf_x = zeros(n, 1); kf_P = P0; latched = false; budgetBefore = false;
flipEpoch = -1; flipCoast = -1; firstOutside = -1; modeAtFlip = CST_spfMode.NOMINAL; consistent = true;
for k = 1:(nArm + belt + 20)
    kc = mod(k - 1, nz) + 1;
    z = z_all(:, kc); if k >= kSpoof, z = z + 50.0; end           % spoof keeps re-validation failing
    if latched, pt = propTelBig; else, pt = propTel; end
    [kf_x, kf_P, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H_all(:, :, kc), pt, V);
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, kc), V, mm, xp, xpP, kf_x, kf_P);
    tel = SPF_gate(kfMeas, pt, true, k == 1);
    latched = latched || tel.info.eventLatched;
    outside = (kMd * max(tel.nav.sigmaPosition) > plMax);
    if ~latched
        budgetBefore = budgetBefore || tel.info.coastBudgetExceeded;
    else
        consistent = consistent && (tel.info.coastBudgetExceeded == (double(tel.info.coastEpochs) > belt));   % flag IS the hold limit
        if outside && (firstOutside < 0), firstOutside = k; end
        if tel.info.coastBudgetExceeded && (flipEpoch < 0)
            flipEpoch = k; flipCoast = double(tel.info.coastEpochs); modeAtFlip = tel.info.mode;
        end
    end
    if (flipEpoch > 0), break; end
end
ok6a = latched && ~budgetBefore && (firstOutside > 0) && (flipEpoch > firstOutside + 100) && (flipCoast == belt + 1) ...
    && (modeAtFlip ~= CST_spfMode.NOMINAL) && consistent;
fprintf('  before latch: flag %d (expect 0) | fast Q: coast PL past %.0f m at epoch %d, flag raised at epoch %d with coastEpochs = %d (expect %d), mode %d, flag == hold limit on every epoch %d -> %s\n\n', ...
    budgetBefore, plMax, firstOutside, flipEpoch, flipCoast, belt + 1, modeAtFlip, consistent, pf(ok6a));
% 6b. a Q too small never lets sigma_C reach ARM_PL_MAX; the flag rises at
%     the same place, exactly when coastEpochs passes COAST_BUDGET_EPOCHS
propTelTight = STRUCT_SPF.setPropTel(Phi, 1e-6 * Q);           % coast covariance barely grows
kf_x = zeros(n, 1); kf_P = P0; latched = false; plOutside = false; beltFlip = -1; beltCoast = -1; stayedOff = true;
for k = 1:(nArm + belt + 20)
    kc = mod(k - 1, nz) + 1;
    z = z_all(:, kc); if k >= kSpoof, z = z + 50.0; end
    if latched, pt = propTelTight; else, pt = propTel; end
    [kf_x, kf_P, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H_all(:, :, kc), pt, V);
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, kc), V, mm, xp, xpP, kf_x, kf_P);
    tel = SPF_gate(kfMeas, pt, true, k == 1);
    latched = latched || tel.info.eventLatched;
    plOutside = plOutside || (kMd * max(tel.nav.sigmaPosition) > plMax);
    if tel.info.coastBudgetExceeded && (beltFlip < 0)
        beltFlip = k; beltCoast = double(tel.info.coastEpochs);
    elseif (beltFlip < 0)
        stayedOff = stayedOff && ~tel.info.coastBudgetExceeded;
    end
    if (beltFlip > 0) && (k >= beltFlip + 3), break; end
end
ok6b = latched && ~plOutside && stayedOff && (beltFlip > 0) && (beltCoast == belt + 1);
fprintf('  tight Q: PL never outside %d | flag raised at epoch %d with coastEpochs = %d (expect %d) -> %s\n\n', ...
    ~plOutside, beltFlip, beltCoast, belt + 1, pf(ok6b));
ok6 = ok6a && ok6b;

%% 7. re-validation dwell: too few rows holds the count, a fail resets it
fprintf('Re-validation dwell on epochs without rows ...\n');
kf_x = zeros(n, 1); kf_P = P0; latched = false; prevDwell = 0;
holdAt0 = -1; holdAt1 = -1; failAt = -1; probAt = -1;
for k = 1:(nArm + 150)
    kc = mod(k - 1, nz) + 1;
    z = z_all(:, kc);
    spoofed = (k >= kSpoof) && (k < kSpoof + 6);                   % six spoofed epochs: latch, then clean
    if latched && (prevDwell == 6) && (failAt < 0), spoofed = true; failAt = k; end   % one failing epoch
    if spoofed, z = z + 50.0; end
    [kf_x, kf_P, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H_all(:, :, kc), propTel, V);
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, kc), V, mm, xp, xpP, kf_x, kf_P);
    if latched && (prevDwell == 3) && (holdAt0 < 0), kfMeas.numMeas = uint8(0); holdAt0 = k; end   % no rows
    if latched && (prevDwell == 4) && (holdAt1 < 0), kfMeas.numMeas = uint8(1); holdAt1 = k; end   % baro only
    tel = SPF_gate(kfMeas, propTel, true, k == 1);
    latched = latched || tel.info.eventLatched;
    dw = double(tel.info.dwellCount);
    if k == holdAt0, dwellHold0 = dw; end
    if k == holdAt1, dwellHold1 = dw; end
    if k == failAt,  dwellFail  = dw; end
    if (tel.info.mode == CST_spfMode.PROBATION) && (probAt < 0), probAt = k; end
    if probAt > 0, break; end
    prevDwell = dw;
end
ok7 = latched && (holdAt0 > 0) && (dwellHold0 == 3) && (holdAt1 > 0) && (dwellHold1 == 4) ...
    && (failAt > 0) && (dwellFail == 0) && (probAt > failAt);           % PROBATION opens only after a full dwell
fprintf('  no rows at dwell 3 -> dwell %d (expect 3) | baro only at dwell 4 -> %d (expect 4) | fail at dwell 6 -> %d (expect 0) | PROBATION opened at epoch %d after the fail at %d -> %s\n\n', ...
    dwellHold0, dwellHold1, dwellFail, probAt, failAt, pf(ok7));

if ok1 && ok2 && ok3 && ok4 && ok5 && ok6 && ok7
    fprintf('=== test_error_handlers PASS ===\n');
else
    fprintf('=== test_error_handlers FAIL ===\n');
end

function s = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
