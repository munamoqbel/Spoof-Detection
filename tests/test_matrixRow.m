function test_matrixRow()
%% test_matrixRow.m
% tools/matrixRow and tools/matrixTable on a synthetic gate log and nav run: a 20 m north step at 100 to 130 s that
% latches 2.5 s in on the SS N monitor, coasts, is vetoed once, hands back 9 s after tOff, with one false latch at
% 49.5 s and a nav error that follows the step; the same log read for a scenario at 150 s that nothing answered
% (NOMINAL, no latch) and without the run; the coast's own PL just before the hand-back from the log's coastSig, on the
% synthetic log and on the log SPF_logAppend fills from the gate itself (the synthetic host of test_coastBound without
% noise: a 30 m north step latched, held and handed back). The CPI against the coast read on the epochs the gate ran
% in COAST up to the hold limit: the latch epoch, the trial's and a veto epoch left out, the epoch a probation opens
% on read, on the synthetic log and on the gate's own. And the printout itself: a head for every section in its
% order, the heads of the columns, the numbers of the run in the lines and the columns of the tables, the course by
% the mode each line was run in, no line longer than 120 characters. The re-latches, each with the hold it started:
% the spoof's end after a hand-back into the spoof, a latch inside the spoof, a hold still open, a return, and more
% than the three printed. Run from the repo root (MATLAB, or Octave with tools/octave_shim).
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'tools'));
K = 400;  tKf = 0.5 * (0:K-1)';
L = SPF_logInit(K);  L.count = K;
L.mode(:) = 1;  L.armed(31:end) = true;
L.mode(100:105) = 2;  L.mode(106:109) = 3;                                   % a false latch at 49.5 s, handed back at 54.5 s
L.mode(206:260) = 2;  L.mode(261:278) = 3;                                   % the latch at 102.5 s, probation, hand-back at 139 s
L.evLatch = [100 206];  L.evProbStart = [106 261];  L.evVeto = 240;  L.evHandback = [110 279];
L.ssRatio = 0.3 + 0.1 * rand(K, 3);  L.cpiRatio = 0.2 + 0.1 * rand(K, 3);
L.ssRatio(203:206, 1) = [0.8 1.0 1.2 1.3];  L.ssAlarm(206) = true;  L.alarmAxis(206, 1) = true;
L.ssRatio(100, 2) = 1.1;  L.ssAlarm(100) = true;  L.alarmAxis(100, 2) = true;
L.cpiRatio(230, 1) = 0.9;  L.cpiRatio(203, 2) = 0.34;                       % the largest CPI of the span is on E, the largest SS on N
L.sigmaPos(:, :) = 3;  L.sigmaPos(279, :) = [12 11 20];  L.pl(:) = 10;  L.pl(279) = 25;
L.numMeas(:) = 14;  L.numMeas(206:250) = 9;                                 % the host rejects rows through the coast
L.revalDone(206:278) = true;  L.revalThr(206:278) = 36;  L.qReval(206:250) = 100;  L.qReval(251:278) = 10;   % 10 passes from 125 s
L.dwell(251:260) = 1:10;
L.inputFault(300) = true;
% the nav run: truth stationary, the nav 2 m north and 1 m east of it, pulled 20 m further north by the spoof
t = (0:0.01:199.99)';
lat0 = 0.43;  lon0 = 0.81;  h0 = 43;
a = 6378137;  e2 = 6.69437999014e-3;
Rm = a * (1 - e2) / (1 - e2 * sin(lat0)^2)^1.5;  Rn = a / sqrt(1 - e2 * sin(lat0)^2);
errN = 2 + 20 * min(max((t - 100) / 3, 0), 1) .* (t < 139);                 % ramps to 20 m over 3 s, back at the hand-back
errE = 1 * ones(size(t));
run = struct('t', t, 'navPos', [lat0 + errN / (Rm + h0), lon0 + errE / ((Rn + h0) * cos(lat0)), h0 * ones(size(t))], ...
    'tTrue', [0; 200], 'truePos', [lat0 lon0 h0; lat0 lon0 h0]);
scn = struct('kind', 'step', 'tOn', 100, 'tOff', 130, 'size', 20, 'dirNed', [1 0 0]);
fprintf('--- latched run ---\n');
r1 = matrixRow(L, tKf, run, scn, 'run 3');
scn2 = struct('kind', 'step', 'tOn', 150, 'tOff', 180, 'size', 5, 'dirNed', [1 0 0]);
fprintf('--- nothing answered ---\n');
r2 = matrixRow(L, tKf, run, scn2);
fprintf('--- without the run ---\n');
r3 = matrixRow(L, tKf, [], scn, 'run 3 gate');
fprintf('--- the table ---\n');
matrixTable([r1 r2 r3]);
matrixTable({r1, r2});
% the table numbers its lines: 1, 2, ... in the order given, or the numbers handed over, whole and one per row
txtT1 = evalc('matrixTable([r1 r2 r3]);');
txtT2 = evalc('matrixTable({r1, r2}, [3 9]);');
txtT3 = evalc('matrixTable(r3, []);');                                      % an empty list of numbers: numbered in order, as with none
nlT = find(txtT1 == sprintf('\n'));
okT = has(txtT1, '^row run\s+scenario\s+latch') && numel(nlT) == 5 && numel(unique(diff([0 nlT]))) == 1 ...   % two head lines and a line per row, all of one length
   && has(txtT1, '\n  1 run 3\s') && has(txtT1, '\n  2 step 5\s') && has(txtT1, '\n  3 run 3 gate\s') ...
   && has(txtT2, '\n  3 run 3\s') && has(txtT2, '\n  9 step 5\s') && ~has(txtT2, '\n  1 ') && ~has(txtT2, '\n  2 ') ...
   && has(txtT3, '\n  1 run 3 gate\s');
idT = {'', '', ''};
try, matrixTable([r1 r2 r3], [1 2]); catch errT, idT{1} = errT.identifier; end      % a number short
try, matrixTable([r1 r2], [1 2.5]); catch errT, idT{2} = errT.identifier; end       % not a whole number
try, matrixTable([r1 r2], {1, 2}); catch errT, idT{3} = errT.identifier; end        % not numbers
okT = okT && all(strcmp(idT, 'matrixTable:numbers'));
fprintf('the table numbers its lines, in order or as handed over, and refuses a list that does not fit: %s\n', pf(okT));
ok1 = abs(r1.latchDelay - 2.5) < 1e-9 && strcmp(r1.monitor, 'SS') && strcmp(r1.axis, 'N') && abs(r1.ratioAtLatch - 1.3) < 1e-9 ...
   && abs(r1.handbackDelay - 9) < 1e-9 && abs(r1.coastLen - 36.5) < 1e-9 && r1.nVeto == 1 && r1.falseAlarms == 1 && abs(r1.tFalse - 49.5) < 1e-9 ...
   && abs(r1.maxSsIn - 1.3) < 1e-9 && r1.maxCpiIn < 0.35 && abs(r1.maxSsClean - 1.1) < 1e-9 && r1.maxCpiClean < 0.35 ...   % the false latch is on the clean epochs; the 0.9 at epoch 230 is the coast's
   && abs(r1.errAtLatch(1) - 20 * (2.25 / 3)) < 1.5 && abs(r1.errAtLatch(2)) < 1e-6 && abs(r1.maxHorizIn - 20) < 1e-6 ...
   && abs(r1.errAtOff(1) - 20) < 1e-6 && abs(r1.meanErrIn(1) - 20) < 1e-6 && abs(r1.errAtHandback(1) - 20) < 0.5 ...
   && isequal(r1.sigmaAtHandback, [12 11 20]) && isequal(r1.faults, [1 0 0 0]) && ~isempty(strfind(r1.timeline, 'C 102.5')) ...
   && ~isempty(strfind(r1.timeline, 'P 130.0')) && ~isempty(strfind(r1.timeline, 'N 139.0'));
base2 = mean(errN(t >= 90 & t < 150));                                      % the minute before 150 s still holds the first spoof
ok2 = isnan(r2.latchDelay) && strcmp(r2.monitor, 'none') && isnan(r2.handbackDelay) && r2.maxSsIn < 0.5 && r2.falseAlarms == 2 ...
   && abs(r2.meanErrIn(1) - (2 - base2)) < 1e-6 && abs(r2.errAtOff(1) - (2 - base2)) < 1e-6 && strcmp(r2.name, 'step 5') ...
   && abs(r2.maxSsClean - 1.3) < 1e-9;
ok3 = abs(r3.latchDelay - 2.5) < 1e-9 && all(isnan(r3.errAtLatch)) && isnan(r3.maxHorizIn) && isequal(r3.sigmaAtHandback, [12 11 20]);
okC = r1.revalComputed == 73 && r1.revalPassed == 28 && r1.rowsCoast == 9 && r1.rowsBefore == 14 && abs(r1.tFirstPass - tKf(251)) < 1e-9 ...
   && ~r1.probationInSpoof && abs(r1.qRatioCoast - 100 / 36) < 1e-9 && isnan(r2.revalPassed);
% the same log read for a scenario that ends after the probation: a hand-back into the spoof, with fewer rows
scn3 = struct('kind', 'step', 'tOn', 100, 'tOff', 160, 'size', 20, 'dirNed', [1 0 0]);
fprintf('--- the probation opening while the spoof is on ---\n');
r4 = matrixRow(L, tKf, [], scn3, 'into the spoof');
% the latch read as an onset and a return in COAST at 112 s; the course table carries the landing column
L.returnWander(206) = 1;  L.returnLanding(206) = 40;  L.returnYardstick(206) = 52.5;  L.returnLanding(208) = 31.5;
L.evReturn = 225;  L.returnWander(225) = 22;  L.returnLanding(225) = 4;
fprintf('--- a return in COAST ---\n');
r5 = matrixRow(L, tKf, [], scn, 'run 3 return');
matrixTable([r1 r5]);
okC = okC && abs(r5.tReturn - tKf(225)) < 1e-9 && isnan(r1.tReturn) && isnan(r4.tReturn) ...
   && r4.probationInSpoof && abs(r4.handbackDelay - (139 - 160)) < 1e-9 && r4.plAtHandback == 25 && r1.plAtHandback == 25 ...
   && isfinite(r1.coastCpiMin) && r1.coastCpiMin < 0.35 && r1.coastCpiMed < 0.35 && isnan(r2.coastCpiMin);
% the coast the latch fell back on, named from the log's events: the anchor, the alarming separation window's own coast
% (evOwnAnchor), the coast from before the CPI's alarming window (evAnchorBefore), none where no anchor was usable
% (evNoAnchor), the long INS coast at a latch read as a return (evReturn); named also where the return check did not
% run at the latch, which then prints no reading
LA = L;  LO = L;  LB = L;  LO.evOwnAnchor = 206;  LB.evAnchorBefore = 206;
LV = L;  LV.evNoAnchor = 206;
LR = L;  LR.evReturn = [206 225];  LR.returnWander(206) = 30;  LR.returnLanding(206) = 3;
LU = L;  LU.returnWander(206) = NaN;  LU.returnLanding(206) = NaN;  LU.returnYardstick(206) = NaN;
rR = [];
txtA = evalc('matrixRow(LA, tKf, [], scn, ''on the anchor'');');
txtO = evalc('matrixRow(LO, tKf, [], scn, ''on the own coast'');');
txtB = evalc('matrixRow(LB, tKf, [], scn, ''on the coast from before'');');
txtV = evalc('matrixRow(LV, tKf, [], scn, ''no anchor'');');
txtR = evalc('rR = matrixRow(LR, tKf, [], scn, ''a return at the latch'');');
txtU = evalc('matrixRow(LU, tKf, [], scn, ''no return check'');');
okCoast = has(txtA, 'read as\s+an onset\n') && has(txtA, 'coast taken\s+the anchor\n') && has(txtA, 'yardstick\s+52\.5 m\n') ...
    && has(txtO, 'coast taken\s+the alarming separation window''s own coast\n') && ~has(txtO, 'coast taken\s+the anchor') ...
    && has(txtB, 'coast taken\s+the older coast, from before the CPI''s alarming window\n') && ~has(txtB, 'coast taken\s+the anchor') ...
    && has(txtV, 'coast taken\s+none: no usable anchor, the solution frozen as it stood\n') ...
    && has(txtR, 'read as\s+a return\n') && has(txtR, 'coast taken\s+the long INS coast: the nav corrected back to it\n') ...
    && has(txtR, 'nav wandered\s+30\.0 m from') && has(txtR, 'GNSS landed\s+3\.0 m from') && abs(rR.tReturn - tKf(206)) < 1e-9 ...
    && has(txtR, '102\.50\s+3\.0\s+30\.0\s+52\.5\n\s+112\.00\s+4\.0\s+22\.0\s+-\n') ...   % both returns in their table, the yardstick where logged
    && has(txtR, '102\.50\s+N\s[^\n]*latch, return\n') ...
    && has(txtU, 'coast taken\s+the anchor\n') && ~has(txtU, 'read as') && ~has(txtU, 'nav wandered');
% the read behind the choice of the coast, printed at a latch with the CPI alarming: a drag that crept up on east; marks
% and alarms on different axes, where the alarm crept up on the one axis that has both, or on none; a jump; a log an
% older gate filled, which holds no read; and a latch on the epoch after a hand-back or after the arming, whose anchor
% is a seed. A gate logs the hand-back epoch NOMINAL after the probation's last epoch
LK = LB;  LK.cpiAlarm(206) = true;  LK.cpiRatio(206, :) = [0.3 1.6 0.2];  LK.anchorCrept(206, 2) = true;
LK.creepCount(205, :) = [0 10 2];  LK.creepEarly(205, :) = [0 13.4 9.5];  LK.creepLate(205, :) = [0 21.0 9.1];
LM = LK;  LM.anchorCrept(206, :) = [false true true];  LM.cpiRatio(206, :) = [1.4 1.6 0.2];
LX = LK;  LX.anchorCrept(206, :) = [false false true];  LX.cpiRatio(206, :) = [1.4 0.3 0.2];
LJ = LA;  LJ.cpiAlarm(206) = true;  LJ.cpiRatio(206, 1) = 30;
LN = LJ;                                                                    % the read left as SPF_logInit made it: not given
LJ.creepCount(205, :) = 0;  LJ.creepEarly(205, :) = 0;  LJ.creepLate(205, :) = 0;
LS = LJ;  LS.mode(200:204) = 3;                                             % a probation to 204, its hand-back on 205, the latch on 206
LW = LJ;  LW.armed(1:204) = false;                                          % armed on 205, the latch on 206
txtK = evalc('matrixRow(LK, tKf, [], scn, ''crept up'');');
txtM = evalc('matrixRow(LM, tKf, [], scn, ''mark and alarm apart'');');
txtX = evalc('matrixRow(LX, tKf, [], scn, ''mark without its alarm'');');
txtJ = evalc('matrixRow(LJ, tKf, [], scn, ''a jump'');');
txtN = evalc('matrixRow(LN, tKf, [], scn, ''an older gate'');');
txtS = evalc('matrixRow(LS, tKf, [], scn, ''a seed of a hand-back'');');
txtW = evalc('matrixRow(LW, tKf, [], scn, ''a seed of the arming'');');
okCoast = okCoast && has(txtK, 'epochs beyond\s+0\s+10\s+2\s') && has(txtK, 'earlier half, m\s+-\s+13\.40\s+9\.50\s') ...   % the table, a column per axis
    && has(txtK, 'later half, m\s+-\s+21\.00\s+9\.10\n') && has(txtK, 'marked crept\s+no\s+yes\s+no\s') && has(txtK, 'CPI alarm on it\s+no\s+yes\s+no\n') ...
    && has(txtK, 'verdict\s+crept up on E\n') && has(txtK, 'CPI margin\s+0\.30\s+1\.60\s+0\.20\n') ...
    && has(txtM, 'marked crept\s+no\s+yes\s+yes\s') && has(txtM, 'CPI alarm on it\s+yes\s+yes\s+no\n') && has(txtM, 'verdict\s+crept up on E\n') ...
    && has(txtX, 'marked crept\s+no\s+no\s+yes\s') && has(txtX, 'CPI alarm on it\s+yes\s+no\s+no\n') && has(txtX, 'verdict\s+did not creep up\n') ...
    && has(txtJ, 'epochs beyond\s+0\s+0\s+0\s') && has(txtJ, 'earlier half, m\s+-\s+-\s+-\s') && has(txtJ, 'verdict\s+did not creep up\n') ...
    && ~has(txtJ, 'crept up on') && ~has(txtA, 'CREEP UP') ...                 % no CPI alarm at that latch: no read printed
    && ~has(txtN, 'CREEP UP') && ~has(txtN, 'epochs beyond') ...
    && has(txtS, 'CREEP UP\?\s+the anchor is the one seeded at the arming or the hand-back\n') && ~has(txtS, 'epochs beyond') ...
    && has(txtW, 'CREEP UP\?\s+the anchor is the one seeded at the arming or the hand-back\n') && ~has(txtW, 'epochs beyond') ...
    && has(txtJ, 'CREEP UP\?\s+the anchor''s window') && has(txtK, '\nDID THE CPI''S ALARM CREEP UP\?');
fprintf('the coast of the latch named from the log, the anchor, the window''s own, the one from before the CPI''s window, none, the long coast, and the read behind the choice: %s\n', pf(okCoast));
% the CPI against the coast is read on the epochs the gate ran in COAST: the mode COAST on the epoch before. The latch
% epoch, 206, is logged COAST and was run in NOMINAL; the epoch the probation opens on, 236, is logged PROBATION and was
% run in COAST, with the ratio that let the dwell complete; 237 to 239 are the trial's; the veto epoch, 240, is logged
% COAST and was run in PROBATION; 261, the last probation's opening, falls on tOff, where the spoof is off. The latch's
% ratio, the trial's and the veto's are below the smallest against the coast here, 0.9 on 236. A ratio of zero is no
% reading: no window closed on the first nine epochs of the coast
LC = L;  LC.cpiRatio(207:260, :) = 2 + rand(54, 3);  LC.cpiRatio(206, :) = [0.5 0.3 0.3];
LC.mode(236:239) = 3;  LC.evProbStart = [106 236 261];  LC.cpiRatio(236, :) = [0.9 0.3 0.3];
LC.cpiRatio(237:239, :) = 0.1;  LC.cpiRatio(240, :) = [0.4 0.3 0.3];  LC.cpiRatio(207:215, :) = 0;
rC = [];  rH = [];
txtC = evalc('rC = matrixRow(LC, tKf, [], scn, ''the coast''''s own CPI'');');  fprintf('%s', txtC);
inCoast = [216:236, 241:260];                                               % ran in COAST while the spoof was on, a ratio above zero
okCpi = abs(rC.coastCpiMin - 0.9) < 1e-12 && abs(rC.coastCpiMed - median(max(LC.cpiRatio(inCoast, :), [], 2))) < 1e-12 ...
    && has(txtC, 'smallest\s+0\.90, at 117\.50 s\n') && has(txtC, 'epochs\s+41 run in COAST, each with a ratio above zero\n') ...
    && has(txtC, sprintf('median\\s+%.2f\\n', rC.coastCpiMed)) && ~has(txtC, 'past the hold limit\s+\d+ more') ...
    && has(txtC, '102\.50\s+N\s+9\s+100\.0\s+36\.0\s+-\s+0\s+0\.50\s[^\n]*latch\n') ...   % the lines of the course by the mode they were run in
    && has(txtC, '103\.00\s+C\s+9\s+100\.0\s+36\.0\s+-\s+0\s+0\s') ...                 % a plain 0 where the ratio is zero
    && has(txtC, '117\.50\s+C\s[^\n]*\s0\.90\s[^\n]*probation opens\n') && has(txtC, '119\.50\s+P\s[^\n]*\s0\.40\s[^\n]*veto\n') ...
    && has(txtC, '139\.00\s+P\s[^\n]*hand-back\n') && has(txtC, 'ran in: the mode the gate ran the epoch in') ...
    && has(txtC, '- cpi on an N line: the monitors'' on the host''s filter; on a C line: against the coast; on a P line: the trial''s\n') ...
    && has(txtC, '- cpi 0: no window closed on that epoch, or every reading within the allowance\n') && has(txtC, '- q, pass on a P line: the same test') ...
    && has(txtC, 'first probation\s+117\.50 s, 12\.5 s BEFORE tOff\n') && has(txtC, 'vetoes\s+1\n') ...   % the first of the two probations
    && abs(rC.maxCpiIn - 0.5) < 1e-12 && rC.nVeto == 1 && rC.probationInSpoof;
% past the hold limit the ratio is on the coast's own covariance and holds no dwell: those epochs are counted apart and
% not read. Here the limit is passed from 237 on, and a ratio of 0.05 on 250 is not the smallest
LH = LC;  LH.coastEpochs(207:260) = (1:54)' + (double(CST_spfParam.COAST_BUDGET_EPOCHS) - 30);  LH.cpiRatio(250, :) = [0.05 0.01 0.01];
txtH = evalc('rH = matrixRow(LH, tKf, [], scn, ''past the hold limit'');');
okCpi = okCpi && abs(rH.coastCpiMin - 0.9) < 1e-12 && has(txtH, 'epochs\s+21 run in COAST') && has(txtH, 'past the hold limit\s+20 more epochs, not read');
fprintf('the CPI against the coast on the epochs run in COAST up to the hold limit: the latch, the trial and the veto left out, the probation''s opening read: %s\n', pf(okCpi));
% the record read to tEnd only: the input fault at 149.5 s is beyond a cut at 145 s and is not counted; a cut before
% tOff is refused, and so is a scenario outside the records
fprintf('--- the record cut at 145 s ---\n');
r6 = matrixRow(L, tKf, [], scn, 'run 3 cut', 145);
okCut = r1.faults(1) == 1 && r6.faults(1) == 0 && abs(r6.tEnd - 145) < 1e-9 && abs(r6.latchDelay - 2.5) < 1e-9;
try
    matrixRow(L, tKf, [], scn, 'bad cut', 120);  okCut = false;
catch err
    okCut = okCut && ~isempty(strfind(err.message, 'tOff'));
end
try
    matrixRow(L, tKf, [], struct('kind', 'step', 'tOn', 500, 'tOff', 530, 'size', 20, 'dirNed', [1 0 0]), 'outside');  okCut = false;
catch err
    okCut = okCut && ~isempty(strfind(err.message, 'outside the records'));
end
fprintf('cut at 145 s drops the fault at 149.5 s and keeps the latch; a cut before tOff and a scenario outside the records are refused: %s\n', pf(okCut));
% the coast's own PL just before the hand-back: K_MISSED_DETECTION times the largest coastSig of the last coast epoch,
% 278 here; the log so far carries none there and the rows above read the monitors' PL of the hand-back epoch, 25 m.
% The nav error at the hand-back, 20 m north, sits inside a coast of 10 m sigma north and outside one of 3 m
kMd = CST_spfParam.K_MISSED_DETECTION;
L2 = L;  L2.coastSig(278, :) = [10 12 8];  r7 = [];  r8 = [];
fprintf('--- the coast''s PL from the log''s coast sigma ---\n');
txt7 = evalc('r7 = matrixRow(L2, tKf, run, scn, ''run 3 coast PL'');');  fprintf('%s', txt7);
L2.coastSig(278, :) = [3 3 3];
txt8 = evalc('r8 = matrixRow(L2, tKf, run, scn, ''run 3 thin coast'');');  fprintf('%s', txt8);
okPl = abs(r7.plAtHandback - kMd * 12) < 1e-9 && abs(r8.plAtHandback - kMd * 3) < 1e-9 && r6.plAtHandback == 25 ...
    && ~isempty(strfind(txt7, 'inside the coast''s PL')) && isempty(strfind(txt7, 'OUTSIDE')) && ~isempty(strfind(txt8, 'OUTSIDE the coast''s PL')) ...
    && ~isempty(strfind(txt7, 'coast PL')) && isequal(fieldnames(r7), fieldnames(r1));
fprintf('the coast''s PL read from coastSig at the last coast epoch, the monitors'' PL without it, the same row fields: %s\n', pf(okPl));
% the printout is sections of short lines and tables: a head for every section in its order, the heads of the tables'
% columns, no line longer than the command window is wide, and the numbers of the run where the eye looks for them.
% The margins are set against the log read here: in the span the NOMINAL epochs 201 to 205, the latch and the
% hand-back epoch; clean the armed NOMINAL epochs before tOn with the false latch, and the last record
heads = {'THE RUN', 'THE LATCH', 'THE HOLD', 'THE MODES', 'THE RETURNS', 'THE MARGINS', 'THE CPI AGAINST THE COAST', 'THE RE-VALIDATION', ...
    'THE COURSE OF THE HOLD', 'THE NAV ERROR', 'FALSE ALARMS AND FAULTS'};
at = zeros(1, numel(heads));  okShape = true;
for i = 1:numel(heads)
    found = strfind(txt7, sprintf('\n%s', heads{i}));
    okShape = okShape && numel(found) == 1;
    if numel(found) == 1, at(i) = found; end
end
[cpiIn, iIn] = max(max(L2.cpiRatio([201:206, 279], :), [], 1));  ned = 'NED';
cpiClean = max(max(L2.cpiRatio([31:100, 110:200, 400], :)));
okShape = okShape && all(diff(at) > 0) && longest(txt7) <= 120 && longest(txt8) <= 120 && longest(txtK) <= 120 && longest(txtC) <= 120 ...
    && longest(txtH) <= 120 && longest(txtR) <= 120 ...
    && has(txt7, '\n\s+N\s+E\s+D\n') && has(txt7, 'from \[s\]\s+mode\s+for \[s\]\n') && has(txt7, 'where\s+SS\s+on\s+CPI\s+on\n') ...   % the heads of the columns
    && has(txt7, 't \[s\]\s+landed \[m\]\s+wandered \[m\]\s+yardstick \[m\]\n') ...
    && has(txt7, 't \[s\]\s+ran in\s+rows\s+q\s+thr\s+pass\s+dwell\s+cpi\s+land\s+yard\s+event\n') ...
    && has(txt7, 'time\s+102\.50 s\n') && has(txt7, 'after tOn\s+2\.5 s\n') && has(txt7, 'alarmed\s+SS on N, at ratio 1\.30\n') ...
    && has(txt7, sprintf('SS margin\\s+1\\.30\\s+%.2f\\s+%.2f\\s', L2.ssRatio(206, 2:3))) && has(txt7, sprintf('CPI margin\\s+%.2f\\s+%.2f\\s+%.2f\\n', L2.cpiRatio(206, :))) ...
    && has(txt7, 'nav wandered\s+1\.0 m from the long INS coast') && has(txt7, 'GNSS landed\s+40\.0 m from the long INS coast') ...
    && has(txt7, 'latch to hand-back\s+36\.5 s\n') && has(txt7, 'first probation\s+130\.00 s, 0\.0 s after tOff\n') && has(txt7, 'vetoes\s+1\n') ...
    && has(txt7, 'hand-back\s+139\.00 s, 9\.0 s after tOff\n') && has(txt7, '102\.50\s+COAST\s+27\.5\n') && has(txt7, '130\.00\s+PROBATION\s+9\.0\n') ...
    && has(txt7, '112\.00\s+4\.0\s+22\.0\s+-\n') && has(txt7, '112\.00\s+C\s[^\n]*return\n') ...   % the return in COAST: its table, and its line in the course
    && has(txt7, '102\.50\s+N\s+9\s+100\.0\s+36\.0\s+-\s+0\s+\S+\s+40\.0\s+52\.5\s+latch\n') ...   % the latch's line: the landing, then the yardstick
    && has(txt7, sprintf('tOn to the hand-back\\s+1\\.30\\s+N\\s+%.2f\\s+%s\\n', cpiIn, ned(iIn))) ...
    && has(txt7, sprintf('clean armed epochs\\s+1\\.10\\s+%.2f\\n', cpiClean)) ...
    && has(txt7, 'computed on\s+73\n') && has(txt7, 'passed on\s+28\n') && has(txt7, 'first pass\s+125\.00 s, 22\.5 s after the latch, while the spoof was on\n') ...
    && has(txt7, 'rows, median\s+9 in the hold, 14 in the minute before the latch\n') && has(txt7, 'q over its threshold\s+2\.78, the median') ...
    && has(txt7, 'verdict\s+held through the spoof: the probation opened 0\.0 s after tOff\n') ...
    && has(txt7, 'at the latch\s+\+15\.0\s+0\.0\s+0\.0\n') && has(txt7, 'at tOff\s+\+20\.0\s+0\.0\s+0\.0\s') && has(txt7, 'at the hand-back\s+\+19\.8\s+0\.0\s+0\.0\n') ...
    && has(txt7, 'sigma at hand-back\s+12\.0\s+11\.0\s+20\.0\s') && has(txt7, 'coast sigma\s+10\.0\s+12\.0\s+8\.0\s') ...
    && has(txt7, 'largest horizontal\s+20\.0 m, from tOn to the hand-back\n') ...
    && has(txt7, 'false alarms\s+1, at 49\.50 s\n') && has(txt7, 'faults\s+inputFault 1, solveFault 0, clamped 0, past the hold limit 0 epochs\n');
txtQ = evalc('matrixRow(L, tKf, run, scn2);');                              % nothing answered: no hold, no re-validation, no course, no return
okShape = okShape && has(txtQ, 'latch\s+none at or after tOn\n') && has(txtQ, 'mode\s+NOMINAL throughout the window\n') && ~has(txtQ, 'THE HOLD') ...
    && ~has(txtQ, 'THE RE-VALIDATION') && ~has(txtQ, 'THE COURSE') && ~has(txtQ, 'THE RETURNS') && ~has(txtQ, 'THE CPI AGAINST THE COAST') ...
    && has(txtQ, sprintf('tOn to tOff \\+ 60 s\\s+%.2f\\s', r2.maxSsIn)) && longest(txtQ) <= 120;
% the probation opening in the spoof: on fewer rows, after a return, and past the hold limit; the span to tOff where
% the hand-back came before it
LP = L;  LP.evReturn = [];  LF = LP;  LF.hbUncertified(279) = true;
txtP = evalc('matrixRow(LP, tKf, [], scn3, ''into the spoof'');');
txtT = evalc('matrixRow(L, tKf, [], scn3, ''into the spoof after a return'');');
txtF = evalc('matrixRow(LF, tKf, [], scn3, ''into the spoof past the limit'');');
okShape = okShape && has(txtP, 'verdict\s+THE PROBATION OPENED IN THE SPOOF: at 130\.00 s, tOff is 160\.00 s\n') ...
    && has(txtP, '- the 20 m injected are inside the monitors'' PL, 25\.0 m at the hand-back\n') ...
    && has(txtP, '- the host handed fewer rows in the hold, 9 against 14') && has(txtP, 'hand-back\s+139\.00 s, 21\.0 s BEFORE tOff: into the spoof\n') ...
    && has(txtP, 'first probation\s+130\.00 s, 30\.0 s BEFORE tOff\n') && has(txtP, 'tOn to tOff\s+1\.30\s+N\s') ...
    && has(txtP, 'THE NAV ERROR\s+no run given') && ~has(txtP, 'THE RETURNS') && ~has(txtP, 'a return at') && ~has(txtP, 'certified') ...
    && has(txtT, '- a return at 112\.00 s had loosened the re-validation') && ~has(txtT, 'fewer rows') && longest(txtP) <= 120 && longest(txtT) <= 120 ...
    && has(txtF, 'certified\s+NO: past the hold limit COAST_BUDGET_EPOCHS') && has(txtF, '- the hold limit COAST_BUDGET_EPOCHS had passed') ...
    && ~has(txtF, 'fewer rows') && longest(txtF) <= 120;
% a latch on the epoch the spoof ends is the step back's: no hold while the spoof was on. A latch still open at the
% end of the records. Ten false alarms listed six at the most. A log without the yardstick has no such column
scn4 = struct('kind', 'ramp', 'tOn', 60, 'tOff', 102.5, 'size', 0.5, 'dirNed', [0 1 0]);
LE = L;  LE.evLatch = [10:10:90, 100, 206];
txtZ = evalc('matrixRow(L, tKf, [], scn4, ''latched at the end'');');
txtY = evalc('matrixRow(L, tKf, [], scn, ''open'', 135);');
txtE = evalc('matrixRow(LE, tKf, [], scn, ''ten false alarms'');');
txtD = evalc('matrixRow(rmfield(L, ''returnYardstick''), tKf, [], scn, ''no yardstick'');');
okShape = okShape && has(txtZ, 'verdict\s+latched at the spoof''s end, no hold while it was on; probation 27\.5 s after tOff\n') ...
    && ~has(txtZ, 'held through the spoof') && ~has(txtZ, 'THE CPI AGAINST THE COAST') && has(txtZ, 'scenario\s+ramp 0\.5 m/s, on from 60\.00 s to 102\.50 s\n') ...
    && has(txtY, 'latch to the end\s+32\.5 s, the hold still open\n') && has(txtY, 'hand-back\s+none by the end of the records, 5\.0 s after tOff\n') ...
    && has(txtY, 'tOn to the end\s+1\.30\s+N\s') && has(txtY, 'THE MODES\s+as logged, from 10 s before tOn to 10 s after tOff\n') ...
    && has(txtY, 'THE RE-VALIDATION\s+the 66 epochs from the latch to the end of the records\n') && has(txtY, '130\.00\s+PROBATION\n') ...
    && has(txtE, 'false alarms\s+10, at 4\.50 s 9\.50 s 14\.50 s 19\.50 s 24\.50 s 29\.50 s and 4 more\n') && longest(txtE) <= 120 ...
    && has(txtD, 'cpi\s+land\s+event\n') && ~has(txtD, 'land\s+yard') && ~has(txtD, 'land, yard') ...
    && has(txtD, '- land: where the GNSS lands from the long INS coast, m\n') ...
    && longest(txtZ) <= 120 && longest(txtY) <= 120;
fprintf('the printout in sections of short lines and tables, the numbers of the run in them, no line over %d characters: %s\n', longest(txt7), pf(okShape));
% the re-latches, each with the hold it started. A second latch at 162.5 s with its probation at 170 s and its
% hand-back at 179 s, on a nav that stays on the spoofed position until then. With the spoof ending at 160 s the first
% hand-back, 139 s, was into the spoof and the re-latch 2.5 s after tOff is the spoof's end; with the spoof on to 170 s
% it is a latch inside the spoof and no such line is printed; cut at 173 s its hold is still open, the veto of 174.5 s
% beyond the cut; read by the gate as a return it takes the long INS coast. Four re-latches print three and name the
% fourth. No re-latch, no section
LQ = L;  LQ.evReturn = [];  LQ.evLatch = [100 206 326];  LQ.mode(326:340) = 2;  LQ.mode(341:358) = 3;
LQ.evProbStart = [106 261 341];  LQ.evHandback = [110 279 359];  LQ.evVeto = [240 350];
LQ.cpiAlarm(326) = true;  LQ.alarmAxis(326, 1) = true;  LQ.cpiRatio(326, :) = [1.12 0.2 0.3];
errQ = 2 + 20 * min(max((t - 100) / 3, 0), 1) .* (t < 179);                 % on the spoofed position to the second hand-back
runQ = run;  runQ.navPos(:, 1) = lat0 + errQ / (Rm + h0);
scn5 = struct('kind', 'step', 'tOn', 100, 'tOff', 170, 'size', 20, 'dirNed', [1 0 0]);
LT = LQ;  LT.evReturn = 326;  LT.returnWander(326) = 25;  LT.returnLanding(326) = 2;  LT.returnYardstick(326) = 15;
LM = L;  LM.evReturn = [];  LM.evLatch = [100 206 300 310 320 330];
rQ = [];
txtQ1 = evalc('rQ = matrixRow(LQ, tKf, runQ, scn3, ''the spoof''''s end'');');  fprintf('%s', txtQ1);
txtQ2 = evalc('matrixRow(LQ, tKf, runQ, scn5, ''a latch inside the spoof'');');
txtQ3 = evalc('matrixRow(LQ, tKf, runQ, scn3, ''a re-latch still open'', 173);');
txtQ4 = evalc('matrixRow(LT, tKf, [], scn3, ''a re-latch read as a return'');');
txtQ5 = evalc('matrixRow(LM, tKf, [], scn, ''four re-latches'');');
iRe = strfind(txtQ1, sprintf('\nTHE RE-LATCHES'));  iNav = strfind(txtQ1, sprintf('\nTHE NAV ERROR'));  iFa = strfind(txtQ1, sprintf('\nFALSE ALARMS AND FAULTS'));
okRe = numel(iRe) == 1 && numel(iNav) == 1 && numel(iFa) == 1 && iNav < iRe && iRe < iFa ...   % one section, between the nav error and the false alarms
    && rQ.nRelatch == 1 && rQ.falseAlarms == 1 && abs(rQ.handbackDelay - (139 - 160)) < 1e-9 ...
    && has(txtQ1, 're-latches\s+1, at 162\.50 s\n') ...
    && has(txtQ1, 'THE RE-LATCHES[^\n]*\n\s+time\s+162\.50 s, 2\.5 s after tOff\n\s+hold before it\s+handed back at 139\.00 s, 21\.0 s BEFORE tOff\n') ...
    && has(txtQ1, 'what it is\s+the spoof''s end: the GNSS stepped back while the nav stood on the spoofed position\n\s+alarmed\s+CPI on N, at ratio 1\.12\n') ...
    && has(txtQ1, 'ratio 1\.12\n\s+coast taken\s+the anchor\n\s+first probation\s+170\.00 s, 10\.0 s after tOff\n\s+vetoes\s+1\n') ...   % no return check there: no reading
    && has(txtQ1, 'vetoes\s+1\n\s+hand-back\s+179\.00 s, 19\.0 s after tOff\n\s+latch to hand-back\s+16\.5 s\n') ...
    && has(txtQ1, 'nav error at the latch\s+\+20\.0\s+0\.0\s+0\.0\n\s+nav error at hand-back\s+\+19\.8\s+0\.0\s+0\.0\n') ...
    && has(txtQ1, 'THE HOLD\n\s+latch to hand-back\s+36\.5 s\n[^\n]*\n\s+vetoes\s+1\n') ...        % the first hold keeps its own veto, the one at 120 s
    && has(txtQ2, 'time\s+162\.50 s, 7\.5 s BEFORE tOff\n\s+hold before it\s+handed back at 139\.00 s, 31\.0 s BEFORE tOff\n\s+alarmed') ...
    && ~has(txtQ2, 'what it is') && has(txtQ2, 'hand-back\s+179\.00 s, 9\.0 s after tOff\n\s+latch to hand-back\s+16\.5 s\n') ...
    && has(txtQ3, 'first probation\s+170\.00 s, 10\.0 s after tOff\n\s+vetoes\s+0\n\s+hand-back\s+none by the end of the records, 13\.0 s after tOff\n') ...
    && has(txtQ3, 'latch to the end\s+10\.5 s, the hold still open\n\s+N\s+E\s+D\n\s+nav error at the latch\s+\+20\.0\s+0\.0\s+0\.0\n\nFALSE') ...
    && has(txtQ4, 'alarmed\s+CPI on N, at ratio 1\.12\n\s+read as\s+a return\n\s+coast taken\s+the long INS coast: the nav corrected back to it\n') ...
    && ~has(txtQ4, 'nav error at') ...                                                  % no run given
    && has(txtQ5, 're-latches\s+4, at 149\.50 s 154\.50 s 159\.50 s 164\.50 s\n') && numel(strfind(txtQ5, 'hold before it')) == 3 ...
    && has(txtQ5, 'time\s+159\.50 s, 29\.5 s after tOff\n[^\n]*\n\s+alarmed[^\n]*\n\s+coast taken[^\n]*\n\s+first probation\s+none\n') ...
    && has(txtQ5, '- and 1 more, at 164\.50 s\n') && ~has(txtQ5, 'what it is') ...     % the hold before them ended after tOff
    && ~has(txt7, 'THE RE-LATCHES') && has(txt7, 're-latches\s+none\n') ...
    && longest(txtQ1) <= 120 && longest(txtQ2) <= 120 && longest(txtQ3) <= 120 && longest(txtQ4) <= 120 && longest(txtQ5) <= 120;
fprintf('the re-latches, each with its own hold: the spoof''s end after a hand-back into the spoof, a latch inside it, an open hold, a return, four of them: %s\n', pf(okRe));
% the same from the gate itself: every epoch through SPF_gate and SPF_logAppend. The CPI against the coast is set
% against the log read here; the step is off on the epoch of tOff, where the coast still has 8 s to run
fprintf('--- the gate''s own log ---\n');
[G, tG, runG, navSig] = gateLog();
kL = G.evLatch(1);  kH = G.evHandback(1);  kP = G.evProbStart(1);
scnG = struct('kind', 'step', 'tOn', tG(100), 'tOff', tG(201), 'size', 30, 'dirNed', [1 0 0]);
rG = [];
txtG = evalc('rG = matrixRow(G, tG, runG, scnG, ''gate log'');');  fprintf('%s', txtG);
rO = matrixRow(rmfield(G, 'coastSig'), tG, runG, scnG, 'gate log, no coastSig');
j = (kL + 1:kH - 1)';                                                        % the coast after the latch epoch, to its last epoch
grow = G.coastSig(j, 1).^2 - G.coastSig(kL, 1)^2;                           % Phi the identity: the coast's own variance adds Q, 2 m^2, per epoch
nom = (G.mode == 1);
cpiG = max(G.cpiRatio, [], 2);
onG = find(G.mode(1:end - 1) == 2 & (G.mode(2:end) == 2 | G.mode(2:end) == 3) & tG(2:end) >= scnG.tOn & tG(2:end) < scnG.tOff & cpiG(2:end) > 0) + 1;
[minG, iG] = min(cpiG(onG));
okG = numel(G.evLatch) == 1 && kL >= 100 && kL <= 102 && numel(G.evHandback) == 1 && kH > 201 && kH < 250 && all(G.mode(kL:kH - 1) ~= 1) ...
    && isequal(G.coastSig, navSig) ...                                      % the log carries the gate's nav.sigmaPosition
    && max(max(abs(G.coastSig(nom, :) - G.sigmaPos(nom, :)))) < 1e-9 ...    % in NOMINAL the protected solution is the host's, hand-back epoch included
    && max(abs(grow - 2 * (j - kL))) < 1e-6 ...                             % through COAST and PROBATION the coast's own covariance, unbounded
    && G.coastSig(kH - 1, 1) > 5 * CST_spfParam.COAST_SIGMA_MAX && G.sigmaPos(kH - 1, 1) < CST_spfParam.COAST_SIGMA_MAX ...   % where sigmaPos is the trial's
    && abs(rG.plAtHandback - kMd * max(G.coastSig(kH - 1, :))) < 1e-9 && rG.plAtHandback > 1.5 * G.pl(kH) ...   % the coast's PL, above the monitors' on the trial
    && rO.plAtHandback == G.pl(kH) && rG.handbackDelay > 0 && ~rG.probationInSpoof && rG.maxHorizIn < 5 ...
    && numel(onG) > 50 && abs(rG.coastCpiMin - minG) < 1e-12 && minG > 1 && abs(rG.coastCpiMed - median(cpiG(onG))) < 1e-12 ...   % held by the CPI to tOff
    && has(txtG, sprintf('smallest\\s+%.2f, at %.2f s\\n', minG, tG(onG(iG)))) && has(txtG, sprintf('epochs\\s+%d run in COAST', numel(onG))) ...
    && G.mode(kL) == 2 && G.mode(kP) == 3 && G.mode(kP - 1) == 2 && G.mode(kH) == 1 && G.mode(kH - 1) == 3 ...   % the log holds the mode after the epoch
    && has(txtG, sprintf('%.2f\\s+N\\s[^\\n]*latch\\n', tG(kL))) && has(txtG, sprintf('%.2f\\s+P\\s[^\\n]*hand-back\\n', tG(kH))) ...
    && isfinite(G.returnLanding(kP)) && isfinite(G.returnYardstick(kP)) && abs(G.returnLanding(kP) - G.returnYardstick(kP)) > 1 ...
    && has(txtG, sprintf('%.2f\\s+C\\s[^\\n]*\\s%s\\s+%.1f\\s+%.1f\\s+probation opens\\n', tG(kP), cpiText(cpiG(kP)), G.returnLanding(kP), G.returnYardstick(kP))) ...
    && cpiG(kP) <= 1 && G.dwell(kP) == 0 && G.dwell(kP - 1) == double(CST_spfParam.REVAL_DWELL_REQUIRED) - 1;   % the opening's line: run in COAST
fprintf('latch at epoch %d, hand-back at %d; coast sigma N %.2f m at the latch, %.2f m at its last epoch (the trial''s %.2f m); coast PL %.1f m, monitors'' %.1f m: %s\n', ...
    kL, kH, G.coastSig(kL, 1), G.coastSig(kH - 1, 1), G.sigmaPos(kH - 1, 1), rG.plAtHandback, G.pl(kH), pf(okG));
if ok1 && ok2 && ok3 && okC && okCoast && okCpi && okCut && okPl && okShape && okRe && okG && okT, fprintf('=== test_matrixRow PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d okC %d okCoast %d okCpi %d okCut %d okPl %d okShape %d okRe %d okG %d okT %d\n=== test_matrixRow FAIL ===\n', ok1, ok2, ok3, okC, okCoast, okCpi, okCut, okPl, okShape, okRe, okG, okT); end
end

function [L, tKf, run, navSig] = gateLog()
% the gate's log of a synthetic host, filled by SPF_logAppend after every SPF_gate call: a static truth, 14 range rows
% at 5 m with the receiver clock on state 16 and a pressure row, Phi the identity with 2 m^2 per epoch on the position
% and 0.5 m^2 on the clock, an INS that drifts 0.02 m north per coast epoch, and a 30 m north step on every range from
% epoch 100 to 200. No noise and a fixed sky, so the events are the same on every platform. navSig is the gate's
% nav.sigmaPosition per epoch; run the nav at the epochs, as it stood when each epoch came
n = CST_gnssHybrid.NO_STATES;  N = 280;  m = 15;  R = 25 * eye(m);
Phi = eye(n);  Q = zeros(n);  Q(1:3, 1:3) = 2.0 * eye(3);  Q(16, 16) = 0.5;
propTel = STRUCT_SPF.setPropTel(Phi, Q);
el = 0.3 + 0.6 * (0.5:13.5)' / 14;  az = 2 * pi * (0:13)' * 5 / 14;
u = [cos(el) .* cos(az), cos(el) .* sin(az), -sin(el)];
H = zeros(m, n);  H(1:14, 1:3) = -u;  H(1:14, 16) = 1;  H(15, 3) = 1;       % range rows: line of sight and the clock; the pressure row
P0 = 0.01 * eye(n);  P0(1:3, 1:3) = eye(3);  P0(16, 16) = 1;
kf_x = zeros(n, 1);  kf_P = P0;  tr_x = kf_x;  tr_P = P0;  mode = CST_spfMode.NOMINAL;
L = SPF_logInit(N);  navSig = zeros(N, 3);  navN = zeros(N, 1);
for k = 1:N
    navN(k) = kf_x(1);
    z = zeros(m, 1);
    if k >= 100 && k <= 200, z(1:14) = H(1:14, 1:3) * [30; 0; 0]; end       % the ranges describe a point 30 m north; the baro is not spoofed
    inProb = (mode == CST_spfMode.PROBATION);  kfUpd = (mode == CST_spfMode.NOMINAL);
    if inProb
        [tr_x, tr_P, y, ~, ~, xp, xpP] = kalman_update_step(tr_x, tr_P, z, H, propTel, R);
        post = tr_x;  postP = tr_P;
    else
        [ax, aP, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H, propTel, R);
        post = ax;  postP = aP;
    end
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H, R, m, xp, xpP, post, postP);
    tel = SPF_gate(kfMeas, propTel, true, k == 1);
    L = SPF_logAppend(L, tel, kfMeas);
    mode = tel.info.mode;
    if kfUpd, kf_x = post;  kf_P = postP;
    else, [kf_x, kf_P] = SPF_insCoast(kf_x, kf_P, propTel);  kf_x(1) = kf_x(1) + 0.02; end
    if tel.nav.applyCorrection, kf_x = tel.nav.state;  kf_P = tel.nav.covar; end
    if tel.kfCommand.startTrial, tr_x = kf_x;  tr_P = kf_P; end
    navSig(k, :) = tel.nav.sigmaPosition(:)';
end
tKf = 0.5 * (0:N - 1)';
a = 6378137;  e2 = 6.69437999014e-3;  lat0 = 0.43;  lon0 = 0.81;  h0 = 43;
Rm = a * (1 - e2) / (1 - e2 * sin(lat0)^2)^1.5;
run = struct('t', tKf, 'navPos', [lat0 + navN / (Rm + h0), lon0 * ones(N, 1), h0 * ones(N, 1)], ...
    'tTrue', [0; 200], 'truePos', [lat0 lon0 h0; lat0 lon0 h0]);
end

function [s] = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end

function [yes] = has(txt, pattern)
% the printout holds the pattern, a regular expression: the columns of a table are told by the blanks between them
yes = ~isempty(regexp(txt, pattern, 'once'));
end

function [s] = cpiText(x)
% a CPI ratio as the course prints it: a plain 0 for an exact zero, more digits where two decimals would read as it
if x == 0, s = '0';
elseif x < 0.00005, s = sprintf('%.0e', x);
elseif x < 0.005, s = sprintf('%.4f', x);
else, s = sprintf('%.2f', x); end
end

function [len] = longest(txt)
% the length of the longest line of a printout
nl = [0, find(txt == sprintf('\n')), numel(txt) + 1];
len = max(diff(nl)) - 1;
end
