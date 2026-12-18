function test_cpiAnchorBefore()
%% test_cpiAnchorBefore.m
% The coast a latch with the CPI alarming falls back on, CST_spfParam.CPI_ANCHOR_BEFORE, through the gate itself
% (SPF_protectedNav over the harness host of generate_test_data, with authority), on constants that differ from the
% repository's: a copy of CST_spfParam.m with the values asked is written to a temporary folder and put first on the path.
% The rule: with the switch on, a latch with the CPI alarming falls back on the coast that started before the alarming
% window, 2 * WINDOW_LENGTH - 1 increments back, where the alarm crept up, and on the anchor, WINDOW_LENGTH back, where
% it did not. It crept up where the CPI alarms on an axis its last clean close, the anchor's own window, is marked
% crept on: the reading beyond the allowance on one side on all the window's epochs but one at most, and larger on
% average over the later half of those epochs than over the earlier half.
% 0. The creep read of a window, SPF_cpiMonitor on readings set by hand, against numbers worked out by hand and
%    against the same read in plain code (plainRead): the epochs beyond the allowance on the side that holds more of
%    them, the side of the latest one where the two hold as many, and the mean size of the reading over the earlier
%    and the later half of them. An epoch inside the allowance, one on the other side, wherever it stands, and one
%    without rows are not counted; with a zero allowance every epoch with a reading counts on its side.
% 1. A drag the CPI latches later than one of its windows after the onset. The harness host states its measurement
%    noise at 100 times the rows' sigma, so its nav follows a drag slowly, as a host with a low gain does; the CPI
%    has an allowance of half a metre and the separation's is set above the drag, so the CPI alarms alone, 11 to 18
%    epochs into the drag. The anchor's window is marked crept on the drag's axis, with the switch off as with it on.
%    With the switch off the gate falls back on the anchor, WINDOW_LENGTH increments back, a coast that started inside
%    the drag: more than a tenth of the drag and of its velocity stays in the nav, and the nav is further off when the
%    drag ends than it was at the latch. With the switch on, the separation on 20 epochs, it falls back on the coast
%    that started before the alarming window, 2 * WINDOW_LENGTH - 1 increments back: the correction is that window's
%    separation on every state and the coast covariance that window's, the ones SPF_ssMonitor gives from the window's
%    open; the drag is taken out of the nav, position and velocity, to less than a twentieth, and the nav is still
%    there when the drag ends. On the harness the clean GNSS is handed back after both: what the anchor keeps is
%    inside the bound of the re-admission there. The hand-back seeds a new anchor, which carries no mark. The long
%    coasts of the return path move with the nav through the correction of either latch: the oldest one, read from the
%    log after the latch, is the nav's separation from that coast's start plus the correction.
% 2. tools/latchReplay over the records of that run gives the latch back, with either setting on the path, armed
%    since the same record and with the logged margins, and reads what each of the two coasts takes out of the nav as
%    the gate's two corrections, their difference being what the run on the anchor left in the nav beyond the run on
%    the older coast; carried on by the logged Phi to two epochs of the hold, the difference is the nav of the run on
%    the anchor minus the nav of the run on the older coast there. It gives the read the choice was made on, the mark
%    and the count behind it, and the armed epochs before the latch on which the anchor carried the mark, as the log
%    of the run holds them. Started 60 records in and without a log, it latches on the same record, on the same coast.
%    With an empty record and one that is not finite some epochs before the latch, the gate starts again after them,
%    latches on the same record on the anchor, and the table says the older coast cannot be read. Started after the
%    hand-back with the log, which holds no later latch, it reads none. And the second latch of a run is read with its
%    log from a start after the hand-back before it (part 4).
% 3. A separation window of 19 epochs, one short of 2 * WINDOW_LENGTH: the switch has no effect, the log of the run
%    with it is the log of the run without it, every field, and its latch is the anchor's. A separation window of 40:
%    the coast taken is the same one, the window 20 epochs old among the 40.
% 4. The window must have opened in armed NOMINAL. The readings on north are set epoch by epoch (shapeAxis): a creep
%    of WINDOW_LENGTH epochs, beyond the allowance and growing, its sum below the threshold, and then a jump that
%    alarms on a chosen epoch. The jump 18 epochs after the arming: the anchor serves, mark or no mark. 19 epochs
%    after it: the coast that started on the arming epoch. The same after a hand-back: 18 epochs after it the anchor,
%    19 epochs after it the coast that started on the hand-back epoch.
% 5. What keeps the anchor with the switch on, the older coast being there. A step out of quiet data, both detectors
%    at the repository's zero allowance, SS_ANCHOR_OWN on as well: windows up to 40 epochs old are over their
%    threshold, the anchor carries no mark, and the gate takes the anchor, neither the coast from before the CPI's
%    window nor the oldest of the separation's. And readings set epoch by epoch, the CPI alone: a jump of the reading
%    that falls for the rest of the window, as clean data has it when the set of range rows changes, followed by a
%    step: the window holds all its epochs but one beyond the allowance and reads smaller late than early, no mark,
%    the anchor. The same with a small reading beyond the allowance ahead of the jump, smaller than the one the fall
%    ends on, so that the window's two end epochs alone would read as growth: no mark, the anchor. A creep with two
%    of its epochs inside the allowance: no mark, the anchor. A creep with one: the mark, the older coast. A creep
%    with one epoch beyond the allowance on the other side, in its middle or as its last: the same. A creep on the
%    minus side: the same. A creep that stops, and a step ten epochs after it: the mark is set through the creep;
%    through the ten epochs after it the filter comes back from what it followed, the reading beyond the allowance
%    on the other side and shrinking, and the mark is gone at the step: the anchor. A creep on north and then a jump
%    on east: north carries the mark, the CPI alarms on east alone, the anchor. The same with the filter's north state
%    moved on the jump's epoch, so that the separation alarms on north as well: the anchor still, the mark answers to
%    the CPI's own alarm.
% 6. A latch by the separation alone, the CPI's allowance set above the drag, both switches on: the gate takes the
%    alarming window's own coast, as without the new switch, and not the one from before the CPI's window, which is
%    open and in the trusted stretch as well. The same latch with SS_ANCHOR_OWN off: the anchor. The coast from
%    before the CPI's window needs the CPI's alarm.
% 7. What the switch does not do. At the step back of a drag the nav followed to its end, the reading stayed inside
%    the allowance through the drag: no mark, the anchor; and both coasts started inside the drag and ride it, the nav
%    is left on the drag's track by either. And when the nav has wandered far enough for the return check, the return
%    keeps the long coast, here with the CPI alarming; with the last window before the step back set to a creep, so
%    that the anchor carries the mark and the older coast is there, the return keeps the long coast all the same.
% Every latch of every run whose records are kept is set against the rule, the windows recomputed one by one from
% their own opens, the separation's with SPF_ssMonitor and the CPI's in plain code from the records (plainRead):
% which coast the gate fell back on, its correction state by state, the mark the anchor carried and the read the gate
% logged behind it, and the CPI's margin on the latch epoch. Which detector alarmed and whether a latch was a return
% are taken from the gate's log.
% Not run here: another WINDOW_LENGTH, other MONITORED_AXES, allowances that differ from axis to axis.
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
dirCreep = variantDir(src, 40, k40, HIGH, B, true, true);      % the CPI alone, both switches: the readings set by hand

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

%% 0. the creep read of a window: SPF_cpiMonitor on readings set by hand, their sigma one metre, the allowance two
up = 3.0 + 0.5 * (0:nCpi-1);                                   % beyond the allowance on every epoch, growing: 3.0 to 7.5 m
rIn = up;  rIn(1) = 1.0;                                       % the first epoch inside the allowance
rOther = up;  rOther(5) = -6.0;                                % one epoch beyond it on the other side, in the middle
rLastOther = up;  rLastOther(nCpi) = -3.0;                     % and as the last epoch of the window
rMinus = up;  rMinus(nCpi - 2) = -3.0;  rMinus(nCpi - 1) = -4.0;  rMinus(nCpi) = 1.0;   % the two latest beyond it on the minus side
rTie = [3 4 5 6 7 -3 -4 -5 -6 -7];                             % as many on either side: the side of the latest one
rOne = ones(1, nCpi);  rOne(6) = 5.0;                          % a single epoch beyond it
rZero = 0.1 * (1:nCpi);  rZero(2) = -0.2;                      % a zero allowance: every epoch with a reading is beyond it
cases = {up, 2.0, []; rIn, 2.0, []; rOther, 2.0, []; rLastOther, 2.0, []; rMinus, 2.0, []; rTie, 2.0, []; rOne, 2.0, []; ...
    ones(1, nCpi), 2.0, []; up, 2.0, 4; rZero, 0.0, []};       % the ninth: the fourth epoch without rows
byHand = [10 4.0 6.5; 9 4.25 6.75; 9 3.75 6.75; 9 3.75 6.25; 7 3.5 5.5; 5 3.5 6.5; 1 5.0 5.0; 0 0 0; 9 3.875 6.75; 9 0.325 0.85];   % count, early, late
got = zeros(size(cases, 1), 3);  plain = zeros(size(cases, 1), 3);
okQ = true;
for i = 1:size(cases, 1)
    [got(i, 1), got(i, 2), got(i, 3), qI, aI] = creepRead(cases{i, 1}, cases{i, 2}, cases{i, 3});
    d = cases{i, 1}(:);  d(cases{i, 3}) = NaN;                 % no rows: no reading
    [plain(i, 1), plain(i, 2), plain(i, 3), ~, qP] = plainRead(d, ones(nCpi, 1), cases{i, 2}, nCpi);
    okQ = okQ && abs(qI - qP) < 1e-9 && (aI == (qP > CST_spfParam.CPI_THRESHOLD));
end
ok0 = nCpi == 10 && max(abs(got(:) - byHand(:))) < 1e-12 && max(abs(plain(:) - byHand(:))) < 1e-12 && okQ;
fprintf('  the creep read of a window, count and the means of the earlier and the later half: every epoch beyond the allowance %d, %.2f, %.2f | the first inside it %d | one on the other side in the middle %d, as the last %d | the two latest on the minus side %d | a tie %d | a single one %d | none %d | one without rows %d | a zero allowance %d: %d\n', ...
    got(1, 1), got(1, 2), got(1, 3), got(2, 1), got(3, 1), got(4, 1), got(5, 1), got(6, 1), got(7, 1), got(8, 1), got(9, 1), got(10, 1), ok0);

%% 1. the drag latched late by the CPI: the anchor against the coast from before the alarming window
addpath(dirOff);  clear functions
okCstOff = double(CST_spfParam.SS_WINDOW_LENGTH) == 20 && ~CST_spfParam.CPI_ANCHOR_BEFORE && all(CST_spfParam.CPI_NOMINAL_BIAS == 0.5) ...
    && all(CST_spfParam.SS_NOMINAL_BIAS == 500);
[recOff, ptOff, LOff, fbOff, navOff] = runHost(z1, H1, V100, propTel, P0, n, m, 260, [], [], 0, []);
okRuleOff = checkLatches(recOff, ptOff, LOff, fbOff, n, nCpi, 20);
fprintf('--- the records of the drag of %.2f m per epoch, the gate with the switch off on the path ---\n', vLate);
rOff = latchReplay(recOff, ptOff, t, LOff);
rmpath(dirOff);  clear functions
addpath(dirOn);  clear functions
okCstOn = double(CST_spfParam.SS_WINDOW_LENGTH) == 20 && CST_spfParam.CPI_ANCHOR_BEFORE && abs(CST_spfParam.K_FALSE_ALERT - k20) < 1e-12;
[recOn, ptOn, LOn, fbOn, navOn] = runHost(z1, H1, V100, propTel, P0, n, m, 260, [], [], 0, []);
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
% the mark: the anchor's window, the CPI's clean close of the epoch before the latch, read the drag creeping up on
% north, with the switch off as with it on; the anchor seeded at the hand-back carries none
kLm = max(kL, 2);  hbOn = max([LOn.evHandback, 1]);
okMark = isequal(logical(LOn.anchorCrept(kLm, :)), [true false false]) && isequal(logical(LOff.anchorCrept(kLm, :)), [true false false]) ...
    && LOn.creepCount(kLm - 1, 1) >= nCpi - 1 && LOn.creepLate(kLm - 1, 1) > LOn.creepEarly(kLm - 1, 1) && LOn.creepEarly(kLm - 1, 1) > 0.5 ...
    && ~any(LOn.anchorCrept(K_ON - 1, :)) && ~any(LOn.anchorCrept(hbOn, :)) && isequal(LOn.anchorCrept(1:kLm, :), LOff.anchorCrept(1:kLm, :));
% what each coast leaves in the nav at the latch and at the drag's end (the truth of the scenario is zero)
fprintf('  latch on epoch %d, %d epochs into the drag, by the CPI alone; the nav north %+.3f m, %+.4f m/s; the anchor''s window on north: %d of %d epochs beyond the allowance, %.3f m on average over the earlier half and %.3f m over the later\n', ...
    kL, kL - K_ON, fbOn(1).before(1), fbOn(1).before(velN), LOn.creepCount(kLm - 1, 1), nCpi, LOn.creepEarly(kLm - 1, 1), LOn.creepLate(kLm - 1, 1));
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
ok1 = okLatch && okOff && okOn && okMark && okTakes && okHold && okLong;
fprintf('  the drag is latched by the CPI later than a window after its onset %d | switch off: the anchor %d | switch on: the coast from before the window, its separation and its covariance %d | the anchor''s window marked crept on north with either setting, no mark before the drag nor on the anchor of the hand-back %d | it takes the drag out where the anchor keeps it %d | both hand the clean GNSS back %d | the long coast from epoch %d moved with either correction %d\n', ...
    okLatch, okOff, okOn, okMark, okTakes, okHold, kLong, okLong);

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
% the read behind the choice, and the armed epochs before the latch on which the anchor carried the mark, as the run logged them
okRead = isequal(rOn.crept, [true false false]) && isequal(rOff.crept, [true false false]) && isequal(rOn.cpiAlarmPerAxis, [true false false]) ...
    && rOn.creepCount(1) == LOn.creepCount(kLm - 1, 1) && abs(rOn.creepEarly(1) - LOn.creepEarly(kLm - 1, 1)) < 1e-12 ...
    && abs(rOn.creepLate(1) - LOn.creepLate(kLm - 1, 1)) < 1e-12 && isequal(rOn.creepCount, rOff.creepCount) ...
    && rOn.armedEpochs == kL - armOff - 1 && isequal(rOn.markedEpochs, sum(logical(LOn.anchorCrept(1:kLm - 1, :)), 1)) && rOn.markedEpochs(1) >= 1 ...
    && isequal(rOn.markedEpochs, rOff.markedEpochs);
okLate = rLate.latched && rLate.k == kL && strcmp(rLate.coast, 'before') && rLate.armedSince > 60 && isnan(rLate.logLatch) && rLate.kRead == kL ...
    && max(abs(rLate.correction - fbOn(1).correction)) < 1e-9 && max(abs(rLate.takesBefore - rOn.takesBefore)) < 1e-12 && isequal(rLate.crept, rOn.crept);
okBad = rBad.latched && rBad.k == kL && strcmp(rBad.coast, 'anchor') && rBad.armedSince > kL - 14 && rBad.armedSince < kL ...
    && all(isnan(rBad.takesBefore)) && max(abs(rBad.takesAnchor - rOn.takesAnchor)) < 1e-12 && max(abs(rBad.correction - fbOff(1).correction)) < 1e-9 ...
    && rBad.armedEpochs == kL - rBad.armedSince - 1 && all(rBad.markedEpochs <= rBad.armedEpochs);   % the count starts again with the gate
okNone = ~rNone.latched && isnan(rNone.logLatch) && isnan(rNone.kRead) && isnan(rNone.k) && ~any(rNone.crept) && all(isnan(rNone.creepCount));
ok2 = okSame && okRead && okLate && okBad && okNone;
fprintf('  latchReplay gives the latch back from the records with either setting, and the two coasts as the gate''s two corrections %d | the read behind the choice and the %d armed epochs marked on north, as the run logged them %d | started later and without the log, the same latch on the same coast %d | past an empty and a not finite record: started again, the anchor, the older coast not read %d | after the hand-back: no latch to read %d\n', ...
    okSame, rOn.markedEpochs(1), okRead, okLate, okBad, okNone);

%% 3. a separation window one short of 2 * WINDOW_LENGTH, and a longer one
addpath(dir19Off);  clear functions
[~, ~, L19Off, fb19Off] = runHost(z1, H1, V100, propTel, P0, n, m, kL + 12, [], [], 0, []);
rmpath(dir19Off);  clear functions
addpath(dir19On);  clear functions
okCst19 = double(CST_spfParam.SS_WINDOW_LENGTH) == 19 && CST_spfParam.CPI_ANCHOR_BEFORE;
[rec19, pt19, L19On, fb19On] = runHost(z1, H1, V100, propTel, P0, n, m, kL + 12, [], [], 0, []);
okRule19 = checkLatches(rec19, pt19, L19On, fb19On, n, nCpi, 19);
rmpath(dir19On);  clear functions
same19 = isequaln(L19On, L19Off) && isequaln(fb19On, fb19Off) && double(L19On.count) == kL + 12;   % the whole log, every field, and every latch
addpath(dir40On);  clear functions
okCst40 = double(CST_spfParam.SS_WINDOW_LENGTH) == 40 && CST_spfParam.CPI_ANCHOR_BEFORE;
[rec40, pt40, L40, fb40] = runHost(z1, H1, V100, propTel, P0, n, m, kL + 2, [], [], 0, []);
okRule40 = checkLatches(rec40, pt40, L40, fb40, n, nCpi, 40);
rmpath(dir40On);  clear functions
ok19 = okCst19 && okRule19 && same19 && fb19On(1).k == kL && ~fb19On(1).bef && isempty(L19On.evAnchorBefore) && max(abs(fb19On(1).correction - fbOff(1).correction)) < 1e-12;
ok40 = okCst40 && okRule40 && fb40(1).k == kL && fb40(1).bef && fb40(1).anchorEpoch == kL - nBack && max(abs(fb40(1).correction - fbOn(1).correction)) < 1e-12;
ok3 = ok19 && ok40;
fprintf('  the separation on 19 epochs: the switch changes nothing, the latch is the anchor''s %d | on 40 epochs: the same coast as on 20 %d\n', ok19, ok40);

%% 4. the window must have opened in armed NOMINAL: a creep that alarms 18 and 19 epochs after the arming and after a hand-back
addpath(dirCreep);  clear functions
okCstCreep = double(CST_spfParam.SS_WINDOW_LENGTH) == 40 && CST_spfParam.CPI_ANCHOR_BEFORE && CST_spfParam.SS_ANCHOR_OWN ...
    && all(CST_spfParam.CPI_NOMINAL_BIAS == 0.5) && all(CST_spfParam.SS_NOMINAL_BIAS == 500);
kArm = double(CST_spfParam.ARM_EPOCHS);                       % the harness arms on its tenth epoch
CREEP = 0.3 + 0.25 * (0:nCpi-1);  JUMP = 8.0;                 % the reading, in its own sigmas beyond the allowance: a window of
okShape = sum(CREEP .^ 2) < 0.6 * CST_spfParam.CPI_THRESHOLD && JUMP ^ 2 > 1.2 * CST_spfParam.CPI_THRESHOLD;   % CREEP stays silent, JUMP alarms alone
R4 = 110;
xiA = NaN(1, R4);  xiA((kArm + nBack - 1 - nCpi):(kArm + nBack - 1)) = [CREEP JUMP];   % the jump 18 epochs after the arming
xiB = NaN(1, R4);  xiB((kArm + nBack - nCpi):(kArm + nBack)) = [CREEP JUMP];           % 19 epochs after it
[recA, ptA, LA, fbA, ~, kSecA] = runHost(z_all, H_all, V100, propTel, P0, n, m, R4, xiA, [CREEP JUMP], nBack - nCpi, []);       % then 19 epochs after the hand-back
[okRuleA, nBefA] = checkLatches(recA, ptA, LA, fbA, n, nCpi, 40);
[recB, ptB, LB, fbB, ~, kSecB] = runHost(z_all, H_all, V100, propTel, P0, n, m, R4, xiB, [CREEP JUMP], nBack - 1 - nCpi, []);   % then 18 epochs after it
[okRuleB, nBefB] = checkLatches(recB, ptB, LB, fbB, n, nCpi, 40);
armA = find(LA.armed(1:double(LA.count)), 1);  armB = find(LB.armed(1:double(LB.count)), 1);
hbA = 0;  hbB = 0;
if ~isempty(LA.evHandback), hbA = LA.evHandback(1); end
if ~isempty(LB.evHandback), hbB = LB.evHandback(1); end
fbA = padLatches(fbA, 2, n);  fbB = padLatches(fbB, 2, n);
% where the anchor serves, it is the CPI's clean close, WINDOW_LENGTH increments back
sepA1 = coastOf(recA, ptA, max(fbA(1).k - nCpi, 1), max(fbA(1).k, 2), n, double(CST_spfParam.SS_NOMINAL_BIAS));
sepB2 = coastOf(recB, ptB, max(fbB(2).k - nCpi, 1), max(fbB(2).k, 2), n, double(CST_spfParam.SS_NOMINAL_BIAS));
fprintf('--- the second latch of a run, read with its log from a start after the hand-back ---\n');
rLater = latchReplay(recA, ptA, t, LA, min(hbA + 1, R4));
kA1 = max(fbA(1).k, 2);  kA2 = max(fbA(2).k, 2);  kB1 = max(fbB(1).k, 2);  kB2 = max(fbB(2).k, 2);
okArm = okCstCreep && okShape && armA == kArm && armB == kArm && okRuleA && okRuleB ...
    && fbA(1).k == kArm + nBack - 1 && ~fbA(1).bef && ~fbA(1).own && LA.cpiAlarm(kA1) && ~LA.ssAlarm(kA1) && LA.anchorCrept(kA1, 1) ...   % marked, and the anchor all the same
    && LA.creepCount(kA1 - 1, 1) == nCpi && max(abs(fbA(1).correction + sepA1)) < 1e-9 ...
    && fbB(1).k == kArm + nBack && fbB(1).bef && ~fbB(1).own && fbB(1).anchorEpoch == kArm && LB.cpiAlarm(kB1) && LB.anchorCrept(kB1, 1);
okHb = hbA > 0 && hbB > 0 && kSecA == hbA + nBack - nCpi && kSecB == hbB + nBack - 1 - nCpi ...
    && fbA(2).k == hbA + nBack && fbA(2).bef && fbA(2).anchorEpoch == hbA && LA.cpiAlarm(kA2) && LA.anchorCrept(kA2, 1) ...
    && fbB(2).k == hbB + nBack - 1 && ~fbB(2).bef && ~fbB(2).own && LB.cpiAlarm(kB2) && LB.anchorCrept(kB2, 1) && max(abs(fbB(2).correction + sepB2)) < 1e-9 ...
    && nBefA == 1 && nBefB == 1 && ~any(LA.anchorCrept(max(hbA, 1), :)) && ~any(LB.anchorCrept(max(hbB, 1), :));
% the replay of the second latch arms 9 epochs before it, so its own fall-back is the anchor; the table, read from
% the records at the logged latch, holds the coast the run took
okLater = rLater.logLatch == fbA(2).k && rLater.kRead == fbA(2).k && rLater.latched && rLater.k == fbA(2).k && strcmp(rLater.coast, 'anchor') ...
    && rLater.armedSince > hbA && rLater.logArmedSince == kArm && max(abs(rLater.takesBefore + fbA(2).correction)) < 1e-9 && rLater.crept(1);
ok4 = okArm && okHb && okLater;
fprintf('  a creep that alarms %d epochs after the arming: the anchor; %d epochs after it: the coast from the arming epoch %d | the same after a hand-back, on epochs %d and %d: %d epochs after it the coast from the hand-back epoch, %d epochs after it the anchor %d | the second latch read with its log, the table holding the coast the run took %d\n', ...
    nBack - 1, nBack, okArm, hbA, hbB, nBack, nBack - 1, okHb, okLater);

%% 5. what keeps the anchor with the switch on: readings set by hand, the CPI alone
K5 = kArm + nBack + 12;  R5 = K5 + 2;                          % the alarm, well after the older coast became available
FALL = 2.6 - 0.3 * (0:nCpi-2);                                % a jump of the reading and its fall, one epoch short of a window
xiF = NaN(1, R5);  xiF((K5 - nCpi + 1):K5) = [FALL JUMP];     % the window before the alarm: a quiet epoch, the jump, the fall
xiS = NaN(1, R5);  xiS((K5 - nCpi):K5) = [0.05 FALL JUMP];    % the same with a small reading beyond the allowance ahead of the jump
dip1 = CREEP;  dip1(4) = 0.0;                                 % 0: the reading set to zero, inside the allowance
dip2 = dip1;   dip2(7) = 0.0;
other1 = CREEP;  other1(4) = -CREEP(4);                       % one epoch beyond the allowance on the other side, in the middle
otherLast = CREEP;  otherLast(nCpi) = -CREEP(1);              % and as the last epoch of the window
xiD1 = NaN(1, R5);  xiD1((K5 - nCpi):K5) = [dip1 JUMP];
xiD2 = NaN(1, R5);  xiD2((K5 - nCpi):K5) = [dip2 JUMP];
xiO1 = NaN(1, R5);  xiO1((K5 - nCpi):K5) = [other1 JUMP];
xiOL = NaN(1, R5);  xiOL((K5 - nCpi):K5) = [otherLast JUMP];
xiM  = NaN(1, R5);  xiM((K5 - nCpi):K5)  = -[CREEP JUMP];     % the creep and the jump on the minus side
xiQ  = NaN(1, R5);  xiQ((K5 - 2 * nCpi):(K5 - nCpi - 1)) = CREEP;  xiQ(K5) = JUMP;   % a creep, ten epochs left alone, a step
xiE  = NaN(3, R5);  xiE(1, (K5 - nCpi):(K5 - 1)) = CREEP;  xiE(2, K5) = JUMP;        % a creep on north, then a jump on east
[recF, ptF, LF, fbF] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiF, [], 0, []);
okRuleF = checkLatches(recF, ptF, LF, fbF, n, nCpi, 40);
[recS, ptS, LS, fbS] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiS, [], 0, []);
okRuleS = checkLatches(recS, ptS, LS, fbS, n, nCpi, 40);
[recD1, ptD1, LD1, fbD1] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiD1, [], 0, []);
[okRuleD1, nBefD1] = checkLatches(recD1, ptD1, LD1, fbD1, n, nCpi, 40);
[recD2, ptD2, LD2, fbD2] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiD2, [], 0, []);
okRuleD2 = checkLatches(recD2, ptD2, LD2, fbD2, n, nCpi, 40);
[recO1, ptO1, LO1, fbO1] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiO1, [], 0, []);
[okRuleO1, nBefO1] = checkLatches(recO1, ptO1, LO1, fbO1, n, nCpi, 40);
[recOL, ptOL, LOL, fbOL] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiOL, [], 0, []);
[okRuleOL, nBefOL] = checkLatches(recOL, ptOL, LOL, fbOL, n, nCpi, 40);
[recM, ptM, LM, fbM] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiM, [], 0, []);
[okRuleM, nBefM] = checkLatches(recM, ptM, LM, fbM, n, nCpi, 40);
[recQ, ptQ, LQ, fbQ] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiQ, [], 0, []);
okRuleQ = checkLatches(recQ, ptQ, LQ, fbQ, n, nCpi, 40);
[recE1, ptE1, LE1, fbE1] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiE, [], 0, []);
okRuleE1 = checkLatches(recE1, ptE1, LE1, fbE1, n, nCpi, 40);
[recE2, ptE2, LE2, fbE2] = runHost(z_all, H_all, V100, propTel, P0, n, m, R5, xiE, [], 0, [K5 1 600.0]);   % the filter's north state moved 600 m on that epoch
okRuleE2 = checkLatches(recE2, ptE2, LE2, fbE2, n, nCpi, 40);
sepF = coastOf(recF, ptF, K5 - nCpi, K5, n, double(CST_spfParam.SS_NOMINAL_BIAS));
sepS = coastOf(recS, ptS, K5 - nCpi, K5, n, double(CST_spfParam.SS_NOMINAL_BIAS));
sepD2 = coastOf(recD2, ptD2, K5 - nCpi, K5, n, double(CST_spfParam.SS_NOMINAL_BIAS));
sepQ = coastOf(recQ, ptQ, K5 - nCpi, K5, n, double(CST_spfParam.SS_NOMINAL_BIAS));
sepE1 = coastOf(recE1, ptE1, K5 - nCpi, K5, n, double(CST_spfParam.SS_NOMINAL_BIAS));
sepE2 = coastOf(recE2, ptE2, K5 - nCpi, K5, n, double(CST_spfParam.SS_NOMINAL_BIAS));
dS = readingsOf(recS, K5 - 1, nCpi, double(CST_spfParam.MONITORED_AXES(1)));   % the small reading ahead of the jump, and the fall
rmpath(dirCreep);  clear functions
okFall = okRuleF && fbF(1).k == K5 && LF.cpiAlarm(K5) && ~LF.ssAlarm(K5) && ~fbF(1).bef && ~fbF(1).own && isempty(LF.evAnchorBefore) ...
    && LF.creepCount(K5 - 1, 1) == nCpi - 1 && LF.creepLate(K5 - 1, 1) < LF.creepEarly(K5 - 1, 1) && ~any(LF.anchorCrept(K5, :)) ...
    && max(abs(fbF(1).correction + sepF)) < 1e-9 && K5 - nBack > kArm;
% the two end epochs of that window alone would read as growth; its two halves do not
okSmall = okRuleS && fbS(1).k == K5 && LS.cpiAlarm(K5) && ~fbS(1).bef && ~fbS(1).own && LS.creepCount(K5 - 1, 1) == nCpi ...
    && abs(dS(nCpi)) > abs(dS(1)) && LS.creepLate(K5 - 1, 1) < LS.creepEarly(K5 - 1, 1) && ~any(LS.anchorCrept(K5, :)) ...
    && max(abs(fbS(1).correction + sepS)) < 1e-9;
okDips = okRuleD1 && okRuleD2 && fbD1(1).k == K5 && fbD2(1).k == K5 && LD1.cpiAlarm(K5) && LD2.cpiAlarm(K5) ...
    && LD1.creepCount(K5 - 1, 1) == nCpi - 1 && LD1.anchorCrept(K5, 1) && fbD1(1).bef && fbD1(1).anchorEpoch == K5 - nBack && nBefD1 == 1 ...
    && LD2.creepCount(K5 - 1, 1) == nCpi - 2 && LD2.creepLate(K5 - 1, 1) > LD2.creepEarly(K5 - 1, 1) && ~any(LD2.anchorCrept(K5, :)) ...
    && ~fbD2(1).bef && ~fbD2(1).own && max(abs(fbD2(1).correction + sepD2)) < 1e-9;
okSide = okRuleO1 && okRuleOL && okRuleM && fbO1(1).k == K5 && fbOL(1).k == K5 && fbM(1).k == K5 ...
    && LO1.creepCount(K5 - 1, 1) == nCpi - 1 && LO1.anchorCrept(K5, 1) && fbO1(1).bef && nBefO1 == 1 ...
    && LOL.creepCount(K5 - 1, 1) == nCpi - 1 && LOL.anchorCrept(K5, 1) && fbOL(1).bef && fbOL(1).anchorEpoch == K5 - nBack && nBefOL == 1 ...
    && LM.creepCount(K5 - 1, 1) == nCpi && LM.anchorCrept(K5, 1) && fbM(1).bef && fbM(1).anchorEpoch == K5 - nBack && nBefM == 1;
% the mark goes with the window: set through the creep, gone ten epochs after it. Those ten read the filter coming
% back from what it had followed: beyond the allowance on the other side on every one of them, and shrinking
okGone = okRuleQ && fbQ(1).k == K5 && LQ.cpiAlarm(K5) && all(LQ.anchorCrept((K5 - nCpi - 2):(K5 - nCpi), 1)) && ~any(LQ.anchorCrept(K5 - 1, :)) ...
    && ~any(LQ.anchorCrept(K5, :)) && LQ.creepCount(K5 - 1, 1) == nCpi && LQ.creepLate(K5 - 1, 1) < LQ.creepEarly(K5 - 1, 1) ...
    && ~fbQ(1).bef && ~fbQ(1).own && max(abs(fbQ(1).correction + sepQ)) < 1e-9;
% the mark answers to the CPI's alarm on its own axis: north marked, the CPI alarming on east alone, and the same
% with the separation alarming on north as well
okAxis = okRuleE1 && okRuleE2 && fbE1(1).k == K5 && fbE2(1).k == K5 ...
    && isequal(logical(LE1.anchorCrept(K5, :)), [true false false]) && LE1.cpiRatio(K5, 2) > 1 && LE1.cpiRatio(K5, 1) < 1 && ~LE1.ssAlarm(K5) ...
    && ~fbE1(1).bef && ~fbE1(1).own && max(abs(fbE1(1).correction + sepE1)) < 1e-9 ...
    && isequal(logical(LE2.anchorCrept(K5, :)), [true false false]) && LE2.cpiRatio(K5, 2) > 1 && LE2.cpiRatio(K5, 1) < 1 ...
    && LE2.ssAlarm(K5) && LE2.alarmAxis(K5, 1) && ~fbE2(1).bef && ~fbE2(1).own && max(abs(fbE2(1).correction + sepE2)) < 1e-9;
fprintf('  readings set by hand, the alarm on epoch %d: a jump that falls through the window, %d of %d epochs beyond the allowance, %.3f m over the earlier half and %.3f m over the later: no mark, the anchor %d | the same behind a small reading, %.3f m at the first epoch and %.3f m at the last, %.3f m and %.3f m over the halves: no mark, the anchor %d\n', ...
    K5, LF.creepCount(K5 - 1, 1), nCpi, LF.creepEarly(K5 - 1, 1), LF.creepLate(K5 - 1, 1), okFall, abs(dS(1)), abs(dS(nCpi)), LS.creepEarly(K5 - 1, 1), LS.creepLate(K5 - 1, 1), okSmall);
fprintf('  a creep with one epoch inside the allowance: the mark, the older coast; with two: no mark, the anchor %d | with one epoch on the other side, in the middle or as the last, and a creep on the minus side: the mark, the older coast %d | a creep that stops and a step ten epochs after it, the filter coming back in between: the mark gone, the anchor %d | north marked and the CPI alarming on east alone, the separation silent or alarming on north: the anchor %d\n', ...
    okDips, okSide, okGone, okAxis);
% a step out of quiet data, both detectors at a zero allowance, both switches
addpath(dirBoth);  clear functions
okCstBoth = double(CST_spfParam.SS_WINDOW_LENGTH) == 40 && CST_spfParam.CPI_ANCHOR_BEFORE && CST_spfParam.SS_ANCHOR_OWN ...
    && all(CST_spfParam.CPI_NOMINAL_BIAS == 0) && all(CST_spfParam.SS_NOMINAL_BIAS == 0);
STEP = 20.0;
zC = z_all;
for k = 200:259, zC(:, k) = zC(:, k) + STEP * H_all(:, 1, k); end
[recC, ptC, LC, fbC] = runHost(zC, H_all, V, propTel, P0, n, m, 202, [], [], 0, []);
[okRuleC, nBefC, nOverC, ageOverC] = checkLatches(recC, ptC, LC, fbC, n, nCpi, 40);
kC = max(fbC(1).k, 2);
sepC = coastOf(recC, ptC, max(kC - nCpi, 1), kC, n, double(CST_spfParam.SS_NOMINAL_BIAS));
rmpath(dirBoth);  clear functions
okStep = okCstBoth && okRuleC && nBefC == 0 && fbC(1).k >= 200 && fbC(1).k <= 202 && LC.ssAlarm(kC) && LC.cpiAlarm(kC) && ~fbC(1).bef && ~fbC(1).own ...
    && isempty(LC.evOwnAnchor) && isempty(LC.evAnchorBefore) && ~any(LC.anchorCrept(kC, :)) && nOverC(1) > nBack && ageOverC(1) > nBack + 1 ...
    && max(abs(fbC(1).correction + sepC)) < 1e-9;
ok5 = okFall && okSmall && okDips && okSide && okGone && okAxis && okStep;
fprintf('  a step both detectors see on epoch %d, out of quiet data: %d windows over their threshold, the oldest %d epochs old, no mark on the anchor; the gate takes the anchor, from epoch %d %d\n', ...
    fbC(1).k, nOverC(1), ageOverC(1), fbC(1).anchorEpoch, okStep);

%% 6. a latch by the separation alone keeps the alarming window's own coast
addpath(dirOwn);  clear functions
okCstOwn = CST_spfParam.CPI_ANCHOR_BEFORE && CST_spfParam.SS_ANCHOR_OWN && all(CST_spfParam.CPI_NOMINAL_BIAS == 500) && all(CST_spfParam.SS_NOMINAL_BIAS == 0.5);
[recD, ptD, LD, fbD] = runHost(z7, H7, V, propTel, P0, n, m, 150, [], [], 0, []);
[okRuleD, nBefD, ~, ~, nOwnD] = checkLatches(recD, ptD, LD, fbD, n, nCpi, 40);
rmpath(dirOwn);  clear functions
kD = fbD(1).k;
okOwn = okCstOwn && okRuleD && nBefD == 0 && nOwnD >= 1 && kD >= K_ON && kD <= K_OFF && LD.ssAlarm(kD) && ~LD.cpiAlarm(kD) && fbD(1).own && ~fbD(1).bef ...
    && isempty(LD.evAnchorBefore) && any(LD.evOwnAnchor == kD) && kD - fbD(1).anchorEpoch > nCpi && fbD(1).anchorEpoch ~= kD - nBack ...
    && kD - nBack >= kArm;
addpath(dirSsOnly);  clear functions
okCstSs = CST_spfParam.CPI_ANCHOR_BEFORE && ~CST_spfParam.SS_ANCHOR_OWN && all(CST_spfParam.CPI_NOMINAL_BIAS == 500) && double(CST_spfParam.SS_WINDOW_LENGTH) == 20;
[recG, ptG, LG, fbG] = runHost(z7, H7, V, propTel, P0, n, m, 150, [], [], 0, []);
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
[recE, ptE, LE, fbE] = runHost(z7, H7, V, propTel, P0, n, m, K_OFF + 3, [], [], 0, []);
[okRuleE, nBefE] = checkLatches(recE, ptE, LE, fbE, n, nCpi, 20);
kE = max(fbE(1).k, nBack + 1);
sepAE = coastOf(recE, ptE, kE - nCpi, kE, n, double(CST_spfParam.SS_NOMINAL_BIAS));
sepBE = coastOf(recE, ptE, kE - nBack, kE, n, double(CST_spfParam.SS_NOMINAL_BIAS));
[recR, ptR, LR, fbR] = runHost(z8, H8, V, propTel, P0, n, m, K_OFF + 3, [], [], 0, []);
okRuleR = checkLatches(recR, ptR, LR, fbR, n, nCpi, 20);
xiR = NaN(1, K_OFF + 3);  xiR((K_OFF - nCpi + 1):K_OFF) = 0.3 + 0.25 * (0:nCpi-1);   % the last window before the step back: a creep
[recR2, ptR2, LR2, fbR2] = runHost(z8, H8, V, propTel, P0, n, m, K_OFF + 3, xiR, [], 0, []);
okRuleR2 = checkLatches(recR2, ptR2, LR2, fbR2, n, nCpi, 20);
rmpath(dirOn);  clear functions
dragEnd = vSlow * (K_OFF - K_ON + 1);                          % what the drag had reached
afterAnchorE = fbE(1).before - sepAE;  afterBeforeE = fbE(1).before - sepBE;   % where either coast leaves the nav
okRide = okRuleE && nBefE == 0 && fbE(1).k == K_OFF + 1 && LE.cpiAlarm(kE) && ~fbE(1).bef && ~fbE(1).own && isempty(LE.evReturn) ...
    && ~any(LE.anchorCrept(kE, :)) && LE.creepCount(kE - 1, 1) == 0 && max(abs(fbE(1).after - afterAnchorE)) < 1e-9 ...
    && afterAnchorE(1) > 0.9 * dragEnd && afterBeforeE(1) > 0.9 * dragEnd && abs(afterBeforeE(1) - afterAnchorE(1)) < 0.05 * dragEnd;
kR = fbR(1).k;
okReturn = okRuleR && kR == K_OFF + 1 && LR.cpiAlarm(kR) && any(LR.evReturn == kR) && ~fbR(1).bef && ~fbR(1).own && isempty(LR.evAnchorBefore) ...
    && kR - fbR(1).anchorEpoch > nBack && abs(fbR(1).after(1)) < 0.1 * abs(fbR(1).before(1));
% the same return with the anchor marked and the older coast there: the long coast all the same
kR2 = max(fbR2(1).k, 2);
okReturn2 = okRuleR2 && fbR2(1).k == K_OFF + 1 && LR2.cpiAlarm(kR2) && LR2.cpiRatio(kR2, 1) > 1 && LR2.anchorCrept(kR2, 1) && any(LR2.evReturn == kR2) ...
    && ~fbR2(1).bef && ~fbR2(1).own && isempty(LR2.evAnchorBefore) && kR2 - fbR2(1).anchorEpoch > nBack && kR2 - nBack > max([LR2.evHandback, 10]) ...
    && abs(fbR2(1).after(1)) < 0.1 * abs(fbR2(1).before(1));
ok7 = okRide && okReturn && okReturn2;
fprintf('  the step back of a drag followed to %.2f m, the reading inside the allowance through it: no mark, the anchor; the nav is left at %+.2f m on the anchor, and would be at %+.2f m on the coast from before %d | a drag followed to %.1f m: a return, the long coast from epoch %d, the nav %+.2f to %+.2f m %d | the same with the anchor marked crept: a return still %d\n', ...
    dragEnd, afterAnchorE(1), afterBeforeE(1), okRide, vFar * (K_OFF - K_ON + 1), fbR(1).anchorEpoch, fbR(1).before(1), fbR(1).after(1), okReturn, okReturn2);

rmdir(dirOn, 's');  rmdir(dirOff, 's');  rmdir(dir19On, 's');  rmdir(dir19Off, 's');  rmdir(dir40On, 's');  rmdir(dirBoth, 's');  rmdir(dirOwn, 's');
rmdir(dirSsOnly, 's');  rmdir(dirCreep, 's');
okBack = double(CST_spfParam.SS_WINDOW_LENGTH) == double(CST_spfParam.WINDOW_LENGTH) && ~CST_spfParam.CPI_ANCHOR_BEFORE && ~CST_spfParam.SS_ANCHOR_OWN;
if ok0 && ok1 && ok2 && ok3 && ok4 && ok5 && ok6 && ok7 && okBack, fprintf('=== test_cpiAnchorBefore PASS ===\n');
else, fprintf('ok0 %d ok1 %d ok2 %d ok3 %d ok4 %d ok5 %d ok6 %d ok7 %d back %d\n=== test_cpiAnchorBefore FAIL ===\n', ok0, ok1, ok2, ok3, ok4, ok5, ok6, ok7, okBack); end
end

function [d] = variantDir(src, ssLength, kFa, ssBias, bias, ownAnchor, before)
% a folder holding a copy of CST_spfParam.m with the separation's window, its threshold, the two allowances and the
% two anchor switches asked
txt = regexprep(src, 'SS_WINDOW_LENGTH = uint8\(\d+\);', sprintf('SS_WINDOW_LENGTH = uint8(%d);', ssLength), 'once');
txt = regexprep(txt, 'K_FALSE_ALERT = [0-9.]+;', sprintf('K_FALSE_ALERT = %.15f;', kFa), 'once');
txt = regexprep(txt, 'SS_NOMINAL_BIAS = \[[0-9. ]+\];', ['SS_NOMINAL_BIAS = ' ssBias ';'], 'once');
txt = regexprep(txt, '(\s)CPI_NOMINAL_BIAS = \[[0-9. ]+\];', ['$1CPI_NOMINAL_BIAS = ' bias ';'], 'once');
if ownAnchor, flag = 'true'; else, flag = 'false'; end
txt = regexprep(txt, 'SS_ANCHOR_OWN = (true|false);', ['SS_ANCHOR_OWN = ' flag ';'], 'once');
if before, flag = 'true'; else, flag = 'false'; end
txt = regexprep(txt, 'CPI_ANCHOR_BEFORE = (true|false);', ['CPI_ANCHOR_BEFORE = ' flag ';'], 'once');
d = tempname();  mkdir(d);
fid = fopen(fullfile(d, 'CST_spfParam.m'), 'w');  fwrite(fid, txt);  fclose(fid);
end

function [cnt, early, late, q, alarm] = creepRead(readings, bias, noRows)
% SPF_cpiMonitor on one window whose reading on the first monitored axis is set by hand: four rows that see that axis
% alone and S four times the identity, so the reading of an epoch is the value given and its sigma one metre. noRows:
% the epochs of the window left without rows
mMax = double(CST_spfParam.MAX_MEAS);  nSt = double(CST_gnssHybrid.NO_STATES);  nWin = double(CST_spfParam.WINDOW_LENGTH);
ax = double(CST_spfParam.MONITORED_AXES(1));
innB = zeros(mMax, nWin);  covB = zeros(mMax, mMax, nWin);  obsB = zeros(mMax, nSt, nWin);  numB = zeros(nWin, 1);
for i = 1:nWin
    obsB(1:4, ax, i) = 1.0;  covB(1:4, 1:4, i) = 4.0 * eye(4);  innB(1:4, i) = readings(i);  numB(i) = 4;
    if any(noRows == i), numB(i) = 0; end
end
[alarm, q, ~, ~, cnt, early, late] = SPF_cpiMonitor(innB, covB, obsB, numB, ax, bias);
end

function [cnt, early, late, crept, q] = plainRead(d, sig, bias, nWin)
% the creep read and the CPI sum of one window in plain code, none of the gate's functions: d the reading per epoch
% (m, signed, NaN without one), sig its sigma. The epochs beyond the allowance on the side that holds more of them,
% the side of the latest one where the two hold as many; the mean size of the reading over the earlier and the later
% half of them, the middle one left out of an odd count; crept with all the window's epochs but one at most and the
% later mean above the earlier; q the sum of the squares of the part beyond the allowance over its sigma
d = d(:);  sig = sig(:);
has = isfinite(d);  beyond = has & (abs(d) > bias);
iPlus = find(beyond & d > 0);  iMinus = find(beyond & d < 0);
if numel(iPlus) > numel(iMinus), pick = iPlus;
elseif numel(iMinus) > numel(iPlus), pick = iMinus;
elseif isempty(iPlus), pick = [];
elseif max(iPlus) > max(iMinus), pick = iPlus;
else, pick = iMinus;
end
cnt = numel(pick);  early = 0;  late = 0;
if cnt > 0
    h = max(floor(cnt / 2), 1);
    early = mean(abs(d(pick(1:h))));  late = mean(abs(d(pick(cnt - h + 1:cnt))));
end
crept = (cnt >= nWin - 1) && (late > early);
xi = zeros(size(d));  xi(beyond) = (abs(d(beyond)) - bias) ./ sig(beyond);
q = sum(xi .^ 2);
end

function [d, sig] = readingsOf(rec, kEnd, nCpi, axisState)
% the reading the CPI takes on one axis on each of the nCpi records that end on kEnd, in plain code from the records:
% f' S^-1 y over f' S^-1 f on the live rows, f the axis' column of H, and its sigma, one over the root of f' S^-1 f;
% NaN for a record without rows
d = NaN(nCpi, 1);  sig = NaN(nCpi, 1);
for i = 1:nCpi
    r = rec{kEnd - nCpi + i};  mm = double(r.numMeas);
    if mm > 0
        S = r.innovationCov(1:mm, 1:mm);  f = r.obsMatrix(1:mm, axisState);  y = r.innovation(1:mm);
        w = f' * (S \ f);
        if w > 0, d(i) = (f' * (S \ y)) / w;  sig(i) = 1 / sqrt(w); end
    end
end
end

function [rec, pt, L, fb, navN, kSecond] = runHost(z_all, H_all, V, propTel, P0, n, m, nRun, xiAbs, xiHb, hbOffset, postShift)
% the harness KF over the first nRun epochs of the scenario with the gate in authority, the host following it as
% recovery_nav_sim does; its records, the gate's log and the nav's north state per epoch (the truth of the scenario
% is zero, so the nav is its own error). xiAbs: per epoch, NaN to leave the measurements as they are, else the reading
% the CPI takes is set there (shapeAxis): one row for north, or one row per monitored axis, one axis per epoch; [] for
% none. xiHb: the same on north for consecutive epochs from hbOffset epochs after the first hand-back on ([] for
% none); kSecond is the first of them. postShift [epoch axis metres]: on that epoch the filter's state of that
% monitored axis is moved by that much after its update, an increment the innovations do not hold ([] for none).
% fb: one entry per latch, its epoch, the correction and the covariance handed to the host, the nav before and
% after, whether the fall-back was on a separation window's own coast or on the coast from before the CPI's
% alarming window, and the epoch stamp of the coast fallen back on
kf_x = zeros(n, 1);  kf_P = P0;  tr_x = kf_x;  tr_P = kf_P;  mode = CST_spfMode.NOMINAL;
rec = cell(nRun, 1);  pt = cell(nRun, 1);  L = SPF_logInit(nRun);  navN = zeros(nRun, 1);  kSecond = 0;
sys = STRUCT_SPF.zeroSys;  sys.coastCov = P0;
axAll = double(CST_spfParam.MONITORED_AXES);  biasAll = double(CST_spfParam.CPI_NOMINAL_BIAS);
fb = struct('k', {}, 'correction', {}, 'covar', {}, 'before', {}, 'after', {}, 'own', {}, 'bef', {}, 'anchorEpoch', {});
for k = 1:nRun
    z = z_all(:, k);
    xiK = NaN(size(xiAbs, 1), 1);
    if k <= size(xiAbs, 2), xiK = xiAbs(:, k); end
    if (kSecond > 0) && (k >= kSecond) && (k - kSecond < numel(xiHb)), xiK = xiHb(k - kSecond + 1); end
    for a = 1:numel(xiK)
        if isfinite(xiK(a))
            if mode == CST_spfMode.PROBATION
                z = shapeAxis(z, H_all(:, :, k), V, propTel, tr_x, tr_P, xiK(a), biasAll(axAll(a)), axAll(a));
            else
                z = shapeAxis(z, H_all(:, :, k), V, propTel, kf_x, kf_P, xiK(a), biasAll(axAll(a)), axAll(a));
            end
        end
    end
    if mode == CST_spfMode.PROBATION
        [tr_x, tr_P, y, ~, ~, xp, xpP] = kalman_update_step(tr_x, tr_P, z, H_all(:, :, k), propTel, V);
        post = tr_x;  postP = tr_P;
    else
        [post, postP, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H_all(:, :, k), propTel, V);
    end
    if ~isempty(postShift) && (k == postShift(1))
        post(axAll(postShift(2))) = post(axAll(postShift(2))) + postShift(3);
        if mode == CST_spfMode.PROBATION, tr_x = post; end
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
    if tel.info.eventHandback && (kSecond == 0) && ~isempty(xiHb), kSecond = k + hbOffset; end
    rec{k} = kfMeas;  pt{k} = propTel;  navN(k) = kf_x(1);
end
fb = padLatches(fb, 1, n);
end

function [z] = shapeAxis(z, H, V, propTel, x, P, xi, bias, axState)
% the measurements of one epoch shifted along one position axis so that the reading the CPI takes on that axis there,
% f' S^-1 y over f' S^-1 f with f the axis' column of H and S = H P- H' + V of the filter about to be updated, is the
% one asked: the allowance plus |xi| sigmas of that reading, on the side of xi's sign, and zero for xi = 0. A shift
% c f of the measurements moves that reading by c, whatever S; the readings of the other axes move with it by their
% share of f
xp = propTel.accumPhi * x;  Pp = propTel.accumPhi * P * propTel.accumPhi' + propTel.accumQ;
S = H * Pp * H' + V;  S = (S + S') / 2;  f = H(:, axState);
sig = 1 / sqrt(f' * (S \ f));
now = (f' * (S \ (z - H * xp))) * sig * sig;
if xi == 0, target = 0; else, target = sign(xi) * (bias + abs(xi) * sig); end
z = z + (target - now) * f;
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
% latch epoch are recomputed one by one with SPF_ssMonitor from their own opens, the CPI's window that alarmed and
% the one that closed the epoch before, the anchor's, with SPF_cpiMonitor from the records. The trusted stretch
% starts on the arming or the last hand-back epoch. The gate must have fallen back:
%   on the long coast, when the log names the latch a return;
%   on the own coast of the oldest window of the trusted stretch that is over its threshold, when SS_ANCHOR_OWN is
%     true, that window has more than WINDOW_LENGTH increments and the CPI did not alarm on that epoch: the
%     correction is then that window's separation on every state and the epoch stamp its open;
%   on the coast that started 2 * WINDOW_LENGTH - 1 epochs back, when CPI_ANCHOR_BEFORE is true, the CPI alarmed on
%     an axis the anchor's window is marked crept on, the separation's bank is at least 2 * WINDOW_LENGTH long and
%     that start lies in the trusted stretch: the correction is then that window's separation on every state, the
%     covariance handed over its coast covariance and the epoch stamp that start;
%   on the anchor otherwise: the correction is the separation of the coast WINDOW_LENGTH increments back, the CPI's
%     clean close, compared where that coast started WINDOW_LENGTH epochs or more into the trusted stretch (right
%     after an arming or a hand-back the anchor is the one seeded there; the main body compares those it needs).
% The mark: crept on an axis where the anchor's window has the reading beyond the allowance on one side on all its
% epochs but one at most, and larger on average over the later half of them than over the earlier half; read in
% plain code from the records (readingsOf, plainRead). Where that window lies in the trusted stretch the mark the
% gate logged on the latch epoch must be this one, the read it logged on the epoch before this read, and the CPI's
% margin on the latch epoch the alarming window's sum over the threshold.
%   The epoch of each latch, which detector alarmed on it and whether it was a return are the log's.
% nBefore, nOwn: the latches that fell back on the coast from before the CPI's window, and on a window's own coast.
% nOver: per latch, the windows over their threshold. ageOver: per latch, the age of the oldest of them in epochs,
% its open counted
ok = true;  nBefore = 0;  nOwn = 0;  nOver = zeros(1, numel(fb));  ageOver = zeros(1, numel(fb));
ownOn = logical(CST_spfParam.SS_ANCHOR_OWN);  beforeOn = logical(CST_spfParam.CPI_ANCHOR_BEFORE);
bias = double(CST_spfParam.SS_NOMINAL_BIAS);
axesAll = double(CST_spfParam.MONITORED_AXES);  biasCpi = double(CST_spfParam.CPI_NOMINAL_BIAS);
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
    crept = false(1, numel(axesAll));  cpiAxis = false(1, numel(axesAll));
    if (k - nCpi >= kTrust) && (k - nCpi >= 1)                    % the anchor's window lies in the trusted stretch
        for a = 1:numel(axesAll)
            [dA, sA] = readingsOf(rec, k - 1, nCpi, axesAll(a));  % the anchor's window, the clean close of the epoch before
            [cnt, early, late, crept(a)] = plainRead(dA, sA, biasCpi(axesAll(a)), nCpi);
            [dK, sK] = readingsOf(rec, k, nCpi, axesAll(a));      % the window that closes on the latch epoch
            [~, ~, ~, ~, qK] = plainRead(dK, sK, biasCpi(axesAll(a)), nCpi);
            cpiAxis(a) = qK > CST_spfParam.CPI_THRESHOLD;
            ok = ok && L.creepCount(k - 1, a) == cnt && abs(L.creepEarly(k - 1, a) - early) < 1e-9 * max(1, early) ...
                && abs(L.creepLate(k - 1, a) - late) < 1e-9 * max(1, late) ...
                && abs(L.cpiRatio(k, a) - qK / CST_spfParam.CPI_THRESHOLD) < 1e-9 * max(1, qK / CST_spfParam.CPI_THRESHOLD);
        end
        ok = ok && isequal(crept, logical(L.anchorCrept(k, :))) && (any(cpiAxis) == logical(L.cpiAlarm(k)));
    end
    expectOwn = ownOn && (jOwn > 0) && (k - jOwn > nCpi) && ~L.cpiAlarm(k) && ~isReturn;
    expectBefore = beforeOn && L.cpiAlarm(k) && ~isReturn && (ssLength >= 2 * nCpi) && (k - nBack >= kTrust) && any(crept & cpiAxis);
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
