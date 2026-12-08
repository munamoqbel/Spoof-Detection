function test_cpiAnchorBefore()
%% test_cpiAnchorBefore.m
% The coast a latch with the CPI alarming falls back on, CST_spfParam.CPI_ANCHOR_BEFORE, through the gate itself
% (SPF_protectedNav over the harness host of generate_test_data, with authority), on constants that differ from the
% repository's: a copy of CST_spfParam.m with the values asked is written to a temporary folder and put first on the path.
% 1. A drag the CPI latches later than one of its windows after the onset. The harness host states its measurement
%    noise at 100 times the rows' sigma, so its nav follows a drag slowly, as a host with a low gain does; the CPI
%    has an allowance of half a metre and the separation's is set above the drag, so the CPI alarms alone, 11 to 18
%    epochs into the drag. With the switch off the gate falls back on the anchor, WINDOW_LENGTH increments back, a
%    coast that started inside the drag: more than a tenth of the drag and of its velocity stays in the nav, and the
%    nav is further off when the drag ends than it was at the latch. With the switch on, the separation on 20 epochs,
%    it falls back on the coast that started before the alarming window, 2 * WINDOW_LENGTH - 1 increments back: the
%    correction is that window's separation on every state and the coast covariance that window's, the ones
%    SPF_ssMonitor gives from the window's open; the drag is taken out of the nav, position and velocity, to less than
%    a twentieth, and the nav is still there when the drag ends. On the harness the clean GNSS is handed back after
%    both: what the anchor keeps is inside the bound of the re-admission there. The long coasts of the return path
%    move with the nav through the correction of either latch: the oldest one, read from the log after the latch, is
%    the nav's separation from that coast's start plus the correction.
% 2. tools/latchReplay over the records of that run gives the latch back, with either setting on the path, armed
%    since the same record and with the logged margins, and reads what each of the two coasts takes out of the nav as
%    the gate's two corrections, their difference being what the run on the anchor left in the nav beyond the run on
%    the older coast; carried on by the logged Phi to two epochs of the hold, the difference is the nav of the run on
%    the anchor minus the nav of the run on the older coast there. Started 60 records in and without a log, it
%    latches on the same record, on the same coast. With an empty record and one that is not finite some epochs before the latch, the gate starts again
%    after them, latches on the same record on the anchor, and the table says the older coast cannot be read.
%    Started after the hand-back with the log, which holds no later latch, it reads none. And the second latch of
%    a run is read with its log from a start after the hand-back before it (part 4).
% 3. A separation window of 19 epochs, one short of 2 * WINDOW_LENGTH: the switch has no effect, the log of the run
%    with it is the log of the run without it, every field, and its latch is the anchor's. A separation window of 40:
%    the coast taken is the same one, the window 20 epochs old among the 40.
% 4. The window must have opened in armed NOMINAL. Both detectors at the repository's zero allowance, the separation
%    on 40 epochs, both switches on. A step 18 epochs after the arming: the anchor serves. A step 19 epochs after it:
%    the coast that started on the arming epoch. The same after a hand-back: 18 epochs after it the anchor, 19 epochs
%    after it the coast that started on the hand-back epoch.
% 5. A step both detectors see late in the armed stretch, SS_ANCHOR_OWN on as well: windows up to 40 epochs old are
%    over their threshold, and the gate takes the coast from before the CPI's window, not the oldest of them.
% 6. A latch by the separation alone, the CPI's allowance set above the drag, both switches on: the gate takes the
%    alarming window's own coast, as without the new switch, and not the one from before the CPI's window, which is
%    open and in the trusted stretch as well. The same latch with SS_ANCHOR_OWN off: the anchor. The coast from
%    before the CPI's window needs the CPI's alarm.
% 7. What the switch does not do. At the step back of a drag the nav followed to its end, both coasts started inside
%    the drag and ride it: the nav is left on the drag's track by either. And when the nav has wandered far enough for
%    the return check, the return keeps the long coast, here with the CPI alarming.
% Every latch of every run whose records are kept is set against the rule, the windows recomputed one by one with
% SPF_ssMonitor from their own opens: which coast the gate fell back on, and its correction state by state. Which
% detector alarmed and whether a latch was a return are taken from the gate's log.
% Run from the repo root: octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; test_cpiAnchorBefore"
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'tools'));  addpath(fullfile(here, '..'));
prm = kujur_params();  n = prm.n_states;  nAxes = numel(CST_spfParam.MONITORED_AXES);
nCpi = double(CST_spfParam.WINDOW_LENGTH);  nBack = 2 * nCpi - 1;
k19 = sqrt(2) * erfcinv(prm.P_FA_minus / nAxes / 19);          % norminv(1 - P_FA- / nAxes / 19 / 2)
k20 = sqrt(2) * erfcinv(prm.P_FA_minus / nAxes / 20);
k40 = sqrt(2) * erfcinv(prm.P_FA_minus / nAxes / 40);
src = fileread(which('CST_spfParam'));                         % the copy on the path, the repository's own in the suite
Z = '[0.0 0.0 0.0]';  B = '[0.5 0.5 0.5]';  HIGH = '[500.0 500.0 500.0]';
dirOn    = variantDir(src, 20, k20, HIGH, B, false, true);     % the CPI alone, the coast from before its window
dirOff   = variantDir(src, 20, k20, HIGH, B, false, false);    % the CPI alone, the anchor
dir19On  = variantDir(src, 19, k19, HIGH, B, false, true);
dir19Off = variantDir(src, 19, k19, HIGH, B, false, false);
dir40On  = variantDir(src, 40, k40, HIGH, B, false, true);
dirBoth  = variantDir(src, 40, k40, Z, Z, true, true);         % both detectors, both switches
dirOwn   = variantDir(src, 40, k40, B, HIGH, true, true);      % the separation alone, both switches
dirSsOnly = variantDir(src, 20, k20, B, HIGH, false, true);    % the separation alone, the new switch alone

[~, ~, H_all, ~, ~, Phi, Q, scn, z_all, V, P0] = generate_test_data(prm, 7, 0.0, 0.0, [1 0 0]);
propTel = STRUCT_SPF.setPropTel(Phi, Q);
N = scn.N_total;  m = size(z_all, 1);  t = 0.5 * (0:N-1)';
velN = CST_spfParam.COAST_VEL_STATES(1);
K_ON = 120;  K_OFF = 180;                                      % the harness drag: on from epoch 120, stepped back after 180
vLate = 0.16;  vSlow = 0.05;  vFar = 0.30;                     % m per epoch
[~, ~, H1, ~, ~, ~, ~, ~, z1] = generate_test_data(prm, 7, 0.0, vLate, [1 0 0]);
[~, ~, H7, ~, ~, ~, ~, ~, z7] = generate_test_data(prm, 7, 0.0, vSlow, [1 0 0]);
[~, ~, H8, ~, ~, ~, ~, ~, z8] = generate_test_data(prm, 7, 0.0, vFar, [1 0 0]);
V100 = 1.0e4 * V;                                              % the noise stated at 100 times the rows' sigma

%% 1. the drag latched late by the CPI: the anchor against the coast from before the alarming window
addpath(dirOff);  clear functions
okCstOff = double(CST_spfParam.SS_WINDOW_LENGTH) == 20 && ~CST_spfParam.CPI_ANCHOR_BEFORE && all(CST_spfParam.NOMINAL_BIAS == 0.5) ...
    && all(CST_spfParam.SS_NOMINAL_BIAS == 500);
[recOff, ptOff, LOff, fbOff, navOff] = runHost(z1, H1, V100, propTel, P0, n, m, 260, [0 0]);
okRuleOff = checkLatches(recOff, ptOff, LOff, fbOff, n, nCpi, 20);
fprintf('--- the records of the drag of %.2f m per epoch, the gate with the switch off on the path ---\n', vLate);
rOff = latchReplay(recOff, ptOff, t, LOff);
rmpath(dirOff);  clear functions
addpath(dirOn);  clear functions
okCstOn = double(CST_spfParam.SS_WINDOW_LENGTH) == 20 && CST_spfParam.CPI_ANCHOR_BEFORE && abs(CST_spfParam.K_FALSE_ALERT - k20) < 1e-12;
[recOn, ptOn, LOn, fbOn, navOn] = runHost(z1, H1, V100, propTel, P0, n, m, 260, [0 0]);
[okRuleOn, nBefOn] = checkLatches(recOn, ptOn, LOn, fbOn, n, nCpi, 20);
kL = fbOn(1).k;
[sepB, covB] = coastOf(recOn, ptOn, max(kL - nBack, 1), max(kL, 2), n, double(CST_spfParam.SS_NOMINAL_BIAS));
sepA = coastOf(recOn, ptOn, max(kL - nCpi, 1), max(kL, 2), n, double(CST_spfParam.SS_NOMINAL_BIAS));
kLong = max(kL, 2) - LOn.longAge(max(kL, 2));                  % the start of the oldest long coast at the latch
sepLong = coastOf(recOn, ptOn, max(kLong, 1), max(kL, 2), n, double(CST_spfParam.SS_NOMINAL_BIAS));
fprintf('--- the same records, the gate with the switch on on the path, the difference carried to epochs %d and %d ---\n', K_OFF - 20, K_OFF);
rOn = latchReplay(recOff, ptOff, t, LOff, [], [t(K_OFF) t(K_OFF - 20)]);
fprintf('--- the same, started on record 60 and without the log ---\n');
rLate = latchReplay(recOff, ptOff, t, [], 60);
fprintf('--- the same with the log, record %d empty and record %d not finite ---\n', max(kL, 20) - 15, max(kL, 20) - 14);
recBad = recOff;  recBad{max(kL, 20) - 15} = [];  recBad{max(kL, 20) - 14}.postState(1) = NaN;
rBad = latchReplay(recBad, ptOff, t, LOff);
fprintf('--- the same with the log, started after the hand-back ---\n');
rNone = latchReplay(recOff, ptOff, t, LOff, min(max([LOff.evHandback, 1]) + 1, 260));
rmpath(dirOn);  clear functions
covB = (covB + covB') / 2;
okLatch = okCstOff && okCstOn && kL == fbOff(1).k && kL >= K_ON + nCpi + 1 && kL <= K_ON + nBack - 1 && LOn.cpiAlarm(kL) && ~LOn.ssAlarm(kL);
okOff = okRuleOff && ~fbOff(1).bef && ~fbOff(1).own && isempty(LOff.evAnchorBefore) && max(abs(fbOff(1).correction + sepA)) < 1e-9;
okOn = okRuleOn && nBefOn == 1 && fbOn(1).bef && ~fbOn(1).own && fbOn(1).anchorEpoch == kL - nBack && isequal(LOn.evAnchorBefore, kL) ...
    && max(abs(fbOn(1).correction + sepB)) < 1e-9 && max(abs(fbOn(1).covar(:) - covB(:))) < 1e-9 * max(abs(covB(:)));
% what each coast leaves in the nav at the latch and at the drag's end (the truth of the scenario is zero)
fprintf('  latch on epoch %d, %d epochs into the drag, by the CPI alone; the nav north %+.3f m, %+.4f m/s\n', kL, kL - K_ON, fbOn(1).before(1), fbOn(1).before(velN));
fprintf('    on the anchor, from epoch %d:            %+.3f m, %+.4f m/s at the latch; %+.3f m when the drag ends; hand-back on epoch %s\n', ...
    kL - nCpi, fbOff(1).after(1), fbOff(1).after(velN), navOff(K_OFF), sprintf('%d ', LOff.evHandback));
fprintf('    on the coast from before, from epoch %d: %+.3f m, %+.4f m/s at the latch; %+.3f m when the drag ends; hand-back on epoch %s\n', ...
    kL - nBack, fbOn(1).after(1), fbOn(1).after(velN), navOn(K_OFF), sprintf('%d ', LOn.evHandback));
dragPos = abs(fbOn(1).before(1));  dragVel = abs(fbOn(1).before(velN));   % what the nav had followed of the drag at the latch
okTakes = dragPos > 1.0 && abs(fbOff(1).after(1)) > 0.1 * dragPos && abs(fbOff(1).after(velN)) > 0.1 * dragVel && abs(navOff(K_OFF)) > abs(fbOff(1).after(1)) ...
    && abs(fbOn(1).after(1)) < 0.05 * dragPos && abs(fbOn(1).after(velN)) < 0.05 * dragVel && abs(navOn(K_OFF)) < 0.05 * dragPos;
okHold = numel(LOn.evLatch) == 1 && numel(LOn.evHandback) == 1 && LOn.evHandback(1) > K_OFF && numel(LOff.evHandback) == 1 && LOff.evHandback(1) > K_OFF;
% the long coasts moved with the nav: the oldest, logged after the latch, is the separation from its start plus the correction
axH = double(CST_spfParam.MONITORED_AXES(1:2));
okLong = kLong >= 1 && kL - kLong > nBack && max(abs(LOn.longSep(kL, :) - (sepLong(axH) + fbOn(1).correction(axH))')) < 1e-9 ...
    && max(abs(LOff.longSep(kL, :) - (sepLong(axH) + fbOff(1).correction(axH))')) < 1e-9 && max(abs(fbOn(1).correction(axH) - fbOff(1).correction(axH))) > 0.1;
ok1 = okLatch && okOff && okOn && okTakes && okHold && okLong;
fprintf('  the drag is latched by the CPI later than a window after its onset %d | switch off: the anchor %d | switch on: the coast from before the window, its separation and its covariance %d | it takes the drag out where the anchor keeps it %d | both hand the clean GNSS back %d | the long coast from epoch %d moved with either correction %d\n', ...
    okLatch, okOff, okOn, okTakes, okHold, kLong, okLong);

%% 2. the replay of the latch from the records
armOff = find(LOff.armed(1:double(LOff.count)), 1);
okSame = rOff.latched && rOn.latched && rOff.k == kL && rOn.k == kL && strcmp(rOff.coast, 'anchor') && strcmp(rOn.coast, 'before') ...
    && rOff.logLatch == kL && rOn.kRead == kL && rOn.armedSince == armOff && rOn.logArmedSince == armOff && rOff.sameMargins && rOn.sameMargins ...
    && rOn.anchorEpoch == kL - nBack && rOn.kBefore == kL - nBack && rOn.kAnchor == kL - nCpi ...
    && max(abs(rOff.correction - fbOff(1).correction)) < 1e-12 && max(abs(rOn.correction - fbOn(1).correction)) < 1e-12 ...
    && max(abs(rOn.takesBefore + fbOn(1).correction)) < 1e-9 && max(abs(rOn.takesAnchor + fbOff(1).correction)) < 1e-9 ...
    && max(abs(rOff.takesBefore - rOn.takesBefore)) < 1e-12 && rOn.cpiAlarm && ~rOn.ssAlarm && rOn.alarmPerAxis(1) ...
    && max(abs(rOn.anchorKeeps - (fbOff(1).after - fbOn(1).after))) < 1e-9 && abs(rOn.anchorKeeps(1)) > 0.1 ...   % what stays in the nav on the anchor
    && isequal(rOn.kCarry, [K_OFF, K_OFF - 20]) && abs(rOn.carried(1, 1) - (navOff(K_OFF) - navOn(K_OFF))) < 1e-9 ...   % and through the hold:
    && abs(rOn.carried(1, 2) - (navOff(K_OFF - 20) - navOn(K_OFF - 20))) < 1e-9 && abs(rOn.carried(1, 1)) > 2 * abs(rOn.anchorKeeps(1)) ...   % the two runs' navs
    && isempty(rOff.tCarry) && isempty(rOff.carried);
okLate = rLate.latched && rLate.k == kL && strcmp(rLate.coast, 'before') && rLate.armedSince > 60 && isnan(rLate.logLatch) && rLate.kRead == kL ...
    && max(abs(rLate.correction - fbOn(1).correction)) < 1e-9 && max(abs(rLate.takesBefore - rOn.takesBefore)) < 1e-12;
okBad = rBad.latched && rBad.k == kL && strcmp(rBad.coast, 'anchor') && rBad.armedSince > kL - 14 && rBad.armedSince < kL ...
    && all(isnan(rBad.takesBefore)) && max(abs(rBad.takesAnchor - rOn.takesAnchor)) < 1e-12 && max(abs(rBad.correction - fbOff(1).correction)) < 1e-9;
okNone = ~rNone.latched && isnan(rNone.logLatch) && isnan(rNone.kRead) && isnan(rNone.k);
ok2 = okSame && okLate && okBad && okNone;
fprintf('  latchReplay gives the latch back from the records with either setting, and the two coasts as the gate''s two corrections %d | started later and without the log, the same latch on the same coast %d | past an empty and a not finite record: started again, the anchor, the older coast not read %d | after the hand-back: no latch to read %d\n', ...
    okSame, okLate, okBad, okNone);

%% 3. a separation window one short of 2 * WINDOW_LENGTH, and a longer one
addpath(dir19Off);  clear functions
[~, ~, L19Off, fb19Off] = runHost(z1, H1, V100, propTel, P0, n, m, kL + 12, [0 0]);
rmpath(dir19Off);  clear functions
addpath(dir19On);  clear functions
okCst19 = double(CST_spfParam.SS_WINDOW_LENGTH) == 19 && CST_spfParam.CPI_ANCHOR_BEFORE;
[rec19, pt19, L19On, fb19On] = runHost(z1, H1, V100, propTel, P0, n, m, kL + 12, [0 0]);
okRule19 = checkLatches(rec19, pt19, L19On, fb19On, n, nCpi, 19);
rmpath(dir19On);  clear functions
same19 = isequaln(L19On, L19Off) && isequaln(fb19On, fb19Off) && double(L19On.count) == kL + 12;   % the whole log, every field, and every latch
addpath(dir40On);  clear functions
okCst40 = double(CST_spfParam.SS_WINDOW_LENGTH) == 40 && CST_spfParam.CPI_ANCHOR_BEFORE;
[rec40, pt40, L40, fb40] = runHost(z1, H1, V100, propTel, P0, n, m, kL + 2, [0 0]);
okRule40 = checkLatches(rec40, pt40, L40, fb40, n, nCpi, 40);
rmpath(dir40On);  clear functions
ok19 = okCst19 && okRule19 && same19 && fb19On(1).k == kL && ~fb19On(1).bef && isempty(L19On.evAnchorBefore) && max(abs(fb19On(1).correction - fbOff(1).correction)) < 1e-12;
ok40 = okCst40 && okRule40 && fb40(1).k == kL && fb40(1).bef && fb40(1).anchorEpoch == kL - nBack && max(abs(fb40(1).correction - fbOn(1).correction)) < 1e-12;
ok3 = ok19 && ok40;
fprintf('  the separation on 19 epochs: the switch changes nothing, the latch is the anchor''s %d | on 40 epochs: the same coast as on 20 %d\n', ok19, ok40);

%% 4 and 5. the window must have opened in armed NOMINAL: after the arming, after a hand-back, and late in the stretch
addpath(dirBoth);  clear functions
okCstBoth = double(CST_spfParam.SS_WINDOW_LENGTH) == 40 && CST_spfParam.CPI_ANCHOR_BEFORE && CST_spfParam.SS_ANCHOR_OWN ...
    && all(CST_spfParam.NOMINAL_BIAS == 0) && all(CST_spfParam.SS_NOMINAL_BIAS == 0);
STEP = 20.0;  kArm = double(CST_spfParam.ARM_EPOCHS);         % the harness arms on its tenth epoch
zA = z_all;  zB = z_all;  zC = z_all;
for k = (kArm + nBack - 1):(kArm + nBack + 58), zA(:, k) = zA(:, k) + STEP * H_all(:, 1, k); end   % 18 epochs after the arming
for k = (kArm + nBack):(kArm + nBack + 59),     zB(:, k) = zB(:, k) + STEP * H_all(:, 1, k); end   % 19 epochs after it
for k = 200:259,                                zC(:, k) = zC(:, k) + STEP * H_all(:, 1, k); end
[recA, ptA, LA, fbA, ~, kSecA] = runHost(zA, H_all, V, propTel, P0, n, m, 170, [nBack STEP]);       % then 19 epochs after the hand-back
[okRuleA, nBefA] = checkLatches(recA, ptA, LA, fbA, n, nCpi, 40);
[recB, ptB, LB, fbB, ~, kSecB] = runHost(zB, H_all, V, propTel, P0, n, m, 170, [nBack - 1 STEP]);   % then 18 epochs after the hand-back
[okRuleB, nBefB] = checkLatches(recB, ptB, LB, fbB, n, nCpi, 40);
[recC, ptC, LC, fbC] = runHost(zC, H_all, V, propTel, P0, n, m, 202, [0 0]);
[okRuleC, nBefC, nOverC, ageOverC] = checkLatches(recC, ptC, LC, fbC, n, nCpi, 40);
armA = find(LA.armed(1:double(LA.count)), 1);  armB = find(LB.armed(1:double(LB.count)), 1);
hbA = 0;  hbB = 0;
if ~isempty(LA.evHandback), hbA = LA.evHandback(1); end
if ~isempty(LB.evHandback), hbB = LB.evHandback(1); end
fbA = padLatches(fbA, 2, n);  fbB = padLatches(fbB, 2, n);
% where the anchor serves, it is the CPI's clean close, WINDOW_LENGTH increments back
sepA1 = coastOf(recA, ptA, max(fbA(1).k - nCpi, 1), max(fbA(1).k, 2), n, double(CST_spfParam.SS_NOMINAL_BIAS));
sepB2 = coastOf(recB, ptB, max(fbB(2).k - nCpi, 1), max(fbB(2).k, 2), n, double(CST_spfParam.SS_NOMINAL_BIAS));
fprintf('--- the second latch of a run, read with its log from a start after the hand-back ---\n');
rLater = latchReplay(recA, ptA, t, LA, min(hbA + 1, 170));
rmpath(dirBoth);  clear functions
okArm = okCstBoth && armA == kArm && armB == kArm && okRuleA && okRuleB ...
    && fbA(1).k == kArm + nBack - 1 && ~fbA(1).bef && ~fbA(1).own && LA.cpiAlarm(fbA(1).k) && max(abs(fbA(1).correction + sepA1)) < 1e-9 ...
    && fbB(1).k == kArm + nBack && fbB(1).bef && ~fbB(1).own && fbB(1).anchorEpoch == kArm && LB.cpiAlarm(fbB(1).k);
okHb = hbA > 0 && hbB > 0 && kSecA == hbA + nBack && kSecB == hbB + nBack - 1 ...
    && fbA(2).k == hbA + nBack && fbA(2).bef && fbA(2).anchorEpoch == hbA && LA.cpiAlarm(fbA(2).k) ...
    && fbB(2).k == hbB + nBack - 1 && ~fbB(2).bef && ~fbB(2).own && LB.cpiAlarm(fbB(2).k) && max(abs(fbB(2).correction + sepB2)) < 1e-9 ...
    && nBefA == 1 && nBefB == 1;
% the replay of the second latch arms 9 epochs before it, so its own fall-back is the anchor; the table, read from
% the records at the logged latch, holds the coast the run took
okLater = rLater.logLatch == fbA(2).k && rLater.kRead == fbA(2).k && rLater.latched && rLater.k == fbA(2).k && strcmp(rLater.coast, 'anchor') ...
    && rLater.armedSince > hbA && rLater.logArmedSince == kArm && max(abs(rLater.takesBefore + fbA(2).correction)) < 1e-9;
ok4 = okArm && okHb && okLater;
fprintf('  a step %d epochs after the arming: the anchor; %d epochs after it: the coast from the arming epoch %d | the same after a hand-back, on epochs %d and %d: %d epochs after it the coast from the hand-back epoch, %d epochs after it the anchor %d | the second latch read with its log, the table holding the coast the run took %d\n', ...
    nBack - 1, nBack, okArm, hbA, hbB, nBack, nBack - 1, okHb, okLater);
kC = fbC(1).k;
ok5 = okRuleC && nBefC == 1 && kC >= 200 && kC <= 202 && LC.ssAlarm(kC) && LC.cpiAlarm(kC) && fbC(1).bef && ~fbC(1).own && isempty(LC.evOwnAnchor) ...
    && fbC(1).anchorEpoch == kC - nBack && nOverC(1) > nBack && ageOverC(1) > nBack + 1;
fprintf('  a step both detectors see on epoch %d: %d windows over their threshold, the oldest %d epochs old; the gate takes the coast from before the CPI''s window, from epoch %d %d\n', ...
    kC, nOverC(1), ageOverC(1), fbC(1).anchorEpoch, ok5);

%% 6. a latch by the separation alone keeps the alarming window's own coast
addpath(dirOwn);  clear functions
okCstOwn = CST_spfParam.CPI_ANCHOR_BEFORE && CST_spfParam.SS_ANCHOR_OWN && all(CST_spfParam.NOMINAL_BIAS == 500) && all(CST_spfParam.SS_NOMINAL_BIAS == 0.5);
[recD, ptD, LD, fbD] = runHost(z7, H7, V, propTel, P0, n, m, 150, [0 0]);
[okRuleD, nBefD, ~, ~, nOwnD] = checkLatches(recD, ptD, LD, fbD, n, nCpi, 40);
rmpath(dirOwn);  clear functions
kD = fbD(1).k;
okOwn = okCstOwn && okRuleD && nBefD == 0 && nOwnD >= 1 && kD >= K_ON && kD <= K_OFF && LD.ssAlarm(kD) && ~LD.cpiAlarm(kD) && fbD(1).own && ~fbD(1).bef ...
    && isempty(LD.evAnchorBefore) && any(LD.evOwnAnchor == kD) && kD - fbD(1).anchorEpoch > nCpi && fbD(1).anchorEpoch ~= kD - nBack ...
    && kD - nBack >= kArm;
addpath(dirSsOnly);  clear functions
okCstSs = CST_spfParam.CPI_ANCHOR_BEFORE && ~CST_spfParam.SS_ANCHOR_OWN && all(CST_spfParam.NOMINAL_BIAS == 500) && double(CST_spfParam.SS_WINDOW_LENGTH) == 20;
[recG, ptG, LG, fbG] = runHost(z7, H7, V, propTel, P0, n, m, 150, [0 0]);
[okRuleG, nBefG] = checkLatches(recG, ptG, LG, fbG, n, nCpi, 20);
kG = fbG(1).k;
sepAG = coastOf(recG, ptG, max(kG - nCpi, 1), max(kG, 2), n, double(CST_spfParam.SS_NOMINAL_BIAS));
rmpath(dirSsOnly);  clear functions
okSsOnly = okCstSs && okRuleG && nBefG == 0 && kG >= K_ON && kG <= K_OFF && LG.ssAlarm(kG) && ~LG.cpiAlarm(kG) && ~fbG(1).bef && ~fbG(1).own ...
    && isempty(LG.evAnchorBefore) && kG - nBack >= kArm && max(abs(fbG(1).correction + sepAG)) < 1e-9;
ok6 = okOwn && okSsOnly;
fprintf('  a latch by the separation alone on epoch %d, both switches on: the alarming window''s own coast, from epoch %d, %d increments back, not the one from epoch %d %d | the same on epoch %d with SS_ANCHOR_OWN off: the anchor, not the coast from epoch %d %d\n', ...
    kD, fbD(1).anchorEpoch, kD - fbD(1).anchorEpoch, kD - nBack, okOwn, kG, kG - nBack, okSsOnly);

%% 7. what the switch does not do: the step back of a followed drag, and a return
addpath(dirOn);  clear functions
[recE, ptE, LE, fbE] = runHost(z7, H7, V, propTel, P0, n, m, K_OFF + 3, [0 0]);
[okRuleE, nBefE] = checkLatches(recE, ptE, LE, fbE, n, nCpi, 20);
kE = fbE(1).k;
sepAE = coastOf(recE, ptE, max(kE - nCpi, 1), max(kE, 2), n, double(CST_spfParam.SS_NOMINAL_BIAS));
[recF, ptF, LF, fbF] = runHost(z8, H8, V, propTel, P0, n, m, K_OFF + 3, [0 0]);
okRuleF = checkLatches(recF, ptF, LF, fbF, n, nCpi, 20);
rmpath(dirOn);  clear functions
dragEnd = vSlow * (K_OFF - K_ON + 1);                          % what the drag had reached
afterAnchorE = fbE(1).before - sepAE;
okRide = okRuleE && nBefE == 1 && kE == K_OFF + 1 && LE.cpiAlarm(kE) && fbE(1).bef && isempty(LE.evReturn) ...
    && fbE(1).after(1) > 0.9 * dragEnd && afterAnchorE(1) > 0.9 * dragEnd && abs(fbE(1).after(1) - afterAnchorE(1)) < 0.05 * dragEnd;
kF = fbF(1).k;
okReturn = okRuleF && kF == K_OFF + 1 && LF.cpiAlarm(kF) && any(LF.evReturn == kF) && ~fbF(1).bef && ~fbF(1).own && isempty(LF.evAnchorBefore) ...
    && kF - fbF(1).anchorEpoch > nBack && abs(fbF(1).after(1)) < 0.1 * abs(fbF(1).before(1));
ok7 = okRide && okReturn;
fprintf('  the step back of a drag followed to %.2f m: the nav is left at %+.2f m on the coast from before, %+.2f m on the anchor %d | a drag followed to %.1f m: a return, the long coast from epoch %d, the nav %+.2f to %+.2f m %d\n', ...
    dragEnd, fbE(1).after(1), afterAnchorE(1), okRide, vFar * (K_OFF - K_ON + 1), fbF(1).anchorEpoch, fbF(1).before(1), fbF(1).after(1), okReturn);

rmdir(dirOn, 's');  rmdir(dirOff, 's');  rmdir(dir19On, 's');  rmdir(dir19Off, 's');  rmdir(dir40On, 's');  rmdir(dirBoth, 's');  rmdir(dirOwn, 's');
rmdir(dirSsOnly, 's');
okBack = double(CST_spfParam.SS_WINDOW_LENGTH) == double(CST_spfParam.WINDOW_LENGTH) && ~CST_spfParam.CPI_ANCHOR_BEFORE && ~CST_spfParam.SS_ANCHOR_OWN;
if ok1 && ok2 && ok3 && ok4 && ok5 && ok6 && ok7 && okBack, fprintf('=== test_cpiAnchorBefore PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d ok4 %d ok5 %d ok6 %d ok7 %d back %d\n=== test_cpiAnchorBefore FAIL ===\n', ok1, ok2, ok3, ok4, ok5, ok6, ok7, okBack); end
end

function [d] = variantDir(src, ssLength, kFa, ssBias, bias, ownAnchor, before)
% a folder holding a copy of CST_spfParam.m with the separation's window, its threshold, the two allowances and the
% two anchor switches asked
txt = regexprep(src, 'SS_WINDOW_LENGTH = uint8\(\d+\);', sprintf('SS_WINDOW_LENGTH = uint8(%d);', ssLength), 'once');
txt = regexprep(txt, 'K_FALSE_ALERT = [0-9.]+;', sprintf('K_FALSE_ALERT = %.15f;', kFa), 'once');
txt = regexprep(txt, 'SS_NOMINAL_BIAS = \[[0-9. ]+\];', ['SS_NOMINAL_BIAS = ' ssBias ';'], 'once');
txt = regexprep(txt, '(\s)NOMINAL_BIAS = \[[0-9. ]+\];', ['$1NOMINAL_BIAS = ' bias ';'], 'once');
if ownAnchor, flag = 'true'; else, flag = 'false'; end
txt = regexprep(txt, 'SS_ANCHOR_OWN = (true|false);', ['SS_ANCHOR_OWN = ' flag ';'], 'once');
if before, flag = 'true'; else, flag = 'false'; end
txt = regexprep(txt, 'CPI_ANCHOR_BEFORE = (true|false);', ['CPI_ANCHOR_BEFORE = ' flag ';'], 'once');
d = tempname();  mkdir(d);
fid = fopen(fullfile(d, 'CST_spfParam.m'), 'w');  fwrite(fid, txt);  fclose(fid);
end

function [rec, pt, L, fb, navN, kSecond] = runHost(z_all, H_all, V, propTel, P0, n, m, nRun, secondStep)
% the harness KF over the first nRun epochs of the scenario with the gate in authority, the host following it as
% recovery_nav_sim does; its records, the gate's log and the nav's north state per epoch (the truth of the scenario
% is zero, so the nav is its own error). secondStep [epochs size]: a step of that size north put into the
% measurements from that many epochs after the first hand-back on, to the end of the run (size zero: none); kSecond
% is its first epoch. fb: one entry per latch, its epoch, the correction and the covariance handed to the host, the
% nav before and after, whether the fall-back was on a separation window's own coast or on the coast from before the
% CPI's alarming window, and the epoch stamp of the coast fallen back on
kf_x = zeros(n, 1);  kf_P = P0;  tr_x = kf_x;  tr_P = kf_P;  mode = CST_spfMode.NOMINAL;
rec = cell(nRun, 1);  pt = cell(nRun, 1);  L = SPF_logInit(nRun);  navN = zeros(nRun, 1);  kSecond = 0;
sys = STRUCT_SPF.zeroSys;  sys.coastCov = P0;
fb = struct('k', {}, 'correction', {}, 'covar', {}, 'before', {}, 'after', {}, 'own', {}, 'bef', {}, 'anchorEpoch', {});
for k = 1:nRun
    z = z_all(:, k);
    if (kSecond > 0) && (k >= kSecond), z = z + secondStep(2) * H_all(:, 1, k); end
    if mode == CST_spfMode.PROBATION
        [tr_x, tr_P, y, ~, ~, xp, xpP] = kalman_update_step(tr_x, tr_P, z, H_all(:, :, k), propTel, V);
        post = tr_x;  postP = tr_P;
    else
        [post, postP, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H_all(:, :, k), propTel, V);
    end
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, k), V, m, xp, xpP, post, postP);
    if mode == CST_spfMode.NOMINAL
        kf_x = post;  kf_P = postP;
    else
        [kf_x, kf_P] = SPF_insCoast(kf_x, kf_P, propTel);
    end
    [sys, tel] = SPF_protectedNav(sys, kfMeas, propTel, k);
    L = SPF_logAppend(L, tel, kfMeas);
    mode = tel.info.mode;
    if tel.info.eventLatched
        fb(end + 1) = struct('k', k, 'correction', tel.nav.correction, 'covar', tel.nav.covar, 'before', post, 'after', tel.nav.state, ...
            'own', tel.info.eventOwnAnchor, 'bef', tel.info.eventAnchorBefore, 'anchorEpoch', double(tel.info.eventAnchorEpoch)); %#ok<AGROW>
    end
    if tel.nav.applyCorrection, kf_x = tel.nav.state;  kf_P = tel.nav.covar; end
    if tel.kfCommand.startTrial, tr_x = kf_x;  tr_P = kf_P; end
    if tel.info.eventHandback && (kSecond == 0) && (secondStep(2) ~= 0), kSecond = k + secondStep(1); end
    rec{k} = kfMeas;  pt{k} = propTel;  navN(k) = kf_x(1);
end
fb = padLatches(fb, 1, n);
end

function [fb] = padLatches(fb, count, n)
% the list of latches filled up to count entries with empty ones, epoch zero, so that a run that latched less than
% expected fails its comparison instead of the indexing
for i = (numel(fb) + 1):count
    fb(i).k = 0;  fb(i).correction = zeros(n, 1);  fb(i).covar = zeros(n);  fb(i).before = zeros(n, 1);  fb(i).after = zeros(n, 1);
    fb(i).own = false;  fb(i).bef = false;  fb(i).anchorEpoch = 0;
end
end

function [ok, nBefore, nOver, ageOver, nOwn] = checkLatches(rec, pt, L, fb, n, nCpi, ssLength)
% every latch of a run against the rule, with the constants on the path. The separation windows the gate held on the
% latch epoch are recomputed one by one with SPF_ssMonitor from their own opens. The trusted stretch starts on the
% arming or the last hand-back epoch. The gate must have fallen back:
%   on the long coast, when the log names the latch a return;
%   on the own coast of the oldest window of the trusted stretch that is over its threshold, when SS_ANCHOR_OWN is
%     true, that window has more than WINDOW_LENGTH increments and the CPI did not alarm on that epoch: the
%     correction is then that window's separation on every state and the epoch stamp its open;
%   on the coast that started 2 * WINDOW_LENGTH - 1 epochs back, when CPI_ANCHOR_BEFORE is true, the CPI alarmed on
%     that epoch, the separation's bank is at least 2 * WINDOW_LENGTH long and that start lies in the trusted stretch:
%     the correction is then that window's separation on every state, the covariance handed over its coast covariance
%     and the epoch stamp that start;
%   on the anchor otherwise: the correction is the separation of the coast WINDOW_LENGTH increments back, the CPI's
%     clean close, compared where that coast started WINDOW_LENGTH epochs or more into the trusted stretch (right
%     after an arming or a hand-back the anchor is the one seeded there; the main body compares those it needs).
%   The epoch of each latch, which detector alarmed on it and whether it was a return are the log's.
% nBefore, nOwn: the latches that fell back on the coast from before the CPI's window, and on a window's own coast.
% nOver: per latch, the windows over their threshold. ageOver: per latch, the age of the oldest of them in epochs,
% its open counted
ok = true;  nBefore = 0;  nOwn = 0;  nOver = zeros(1, numel(fb));  ageOver = zeros(1, numel(fb));
ownOn = logical(CST_spfParam.SS_ANCHOR_OWN);  beforeOn = logical(CST_spfParam.CPI_ANCHOR_BEFORE);
bias = double(CST_spfParam.SS_NOMINAL_BIAS);
nBack = 2 * nCpi - 1;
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
            if ageOver(i) == 0, ageOver(i) = k - j + 1; end
            if (j >= kTrust) && (jOwn == 0)
                jOwn = j;  sepOwn = sepJ;                         % the oldest the gate may take
            end
        end
    end
    expectOwn = ownOn && (jOwn > 0) && (k - jOwn > nCpi) && ~L.cpiAlarm(k) && ~isReturn;
    expectBefore = beforeOn && L.cpiAlarm(k) && ~isReturn && (ssLength >= 2 * nCpi) && (k - nBack >= kTrust);
    if isReturn
        ok = ok && ~fb(i).own && ~fb(i).bef && ~any(L.evOwnAnchor == k) && ~any(L.evAnchorBefore == k);
    elseif expectOwn
        nOwn = nOwn + 1;
        ok = ok && fb(i).own && ~fb(i).bef && fb(i).anchorEpoch == jOwn && max(abs(fb(i).correction + sepOwn)) < 1e-9 ...
            && any(L.evOwnAnchor == k) && ~any(L.evAnchorBefore == k);
    elseif expectBefore
        nBefore = nBefore + 1;
        [sepB, covB] = coastOf(rec, pt, k - nBack, k, n, bias);
        covB = (covB + covB') / 2;
        ok = ok && fb(i).bef && ~fb(i).own && fb(i).anchorEpoch == k - nBack && max(abs(fb(i).correction + sepB)) < 1e-9 ...
            && max(abs(fb(i).covar(:) - covB(:))) < 1e-9 * max(abs(covB(:))) && any(L.evAnchorBefore == k) && ~any(L.evOwnAnchor == k);
    else
        ok = ok && ~fb(i).own && ~fb(i).bef && ~any(L.evOwnAnchor == k) && ~any(L.evAnchorBefore == k);
        if (k - nCpi >= kTrust + nCpi)                            % the anchor is then a clean close well inside the trusted stretch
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
