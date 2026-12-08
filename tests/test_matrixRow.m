function test_matrixRow()
%% test_matrixRow.m
% tools/matrixRow and tools/matrixTable on a synthetic gate log and nav run: a 20 m north step at 100 to 130 s that
% latches 2.5 s in on the SS N monitor, coasts, is vetoed once, hands back 9 s after tOff, with one false latch at
% 49.5 s and a nav error that follows the step; the same log read for a scenario at 150 s that nothing answered
% (NOMINAL, no latch) and without the run; the coast's own PL just before the hand-back from the log's coastSig, on the
% synthetic log and on the log SPF_logAppend fills from the gate itself (the synthetic host of test_coastBound without
% noise: a 30 m north step latched, held and handed back). Run from the repo root (MATLAB, or Octave with
% tools/octave_shim).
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
L.cpiRatio(230, 1) = 0.9;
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
L.returnWander(206) = 1;  L.returnLanding(206) = 40;  L.returnLanding(208) = 31.5;
L.evReturn = 225;  L.returnWander(225) = 22;  L.returnLanding(225) = 4;
fprintf('--- a return in COAST ---\n');
r5 = matrixRow(L, tKf, [], scn, 'run 3 return');
matrixTable([r1 r5]);
okC = okC && abs(r5.tReturn - tKf(225)) < 1e-9 && isnan(r1.tReturn) && isnan(r4.tReturn) ...
   && r4.probationInSpoof && abs(r4.handbackDelay - (139 - 160)) < 1e-9 && r4.plAtHandback == 25 && r1.plAtHandback == 25 ...
   && isfinite(r1.coastCpiMin) && r1.coastCpiMin < 0.35 && r1.coastCpiMed < 0.35 && isnan(r2.coastCpiMin);
% the coast the latch fell back on, named from the log: the anchor, the alarming separation window's own coast
% (evOwnAnchor), the coast from before the CPI's alarming window (evAnchorBefore)
LA = L;  LO = L;  LB = L;  LO.evOwnAnchor = 206;  LB.evAnchorBefore = 206;
txtA = evalc('matrixRow(LA, tKf, [], scn, ''on the anchor'');');
txtO = evalc('matrixRow(LO, tKf, [], scn, ''on the own coast'');');
txtB = evalc('matrixRow(LB, tKf, [], scn, ''on the coast from before'');');
okCoast = ~isempty(strfind(txtA, 'an onset, latched on the anchor')) ...
    && ~isempty(strfind(txtO, 'latched on the alarming separation window''s own coast')) && isempty(strfind(txtO, 'latched on the anchor')) ...
    && ~isempty(strfind(txtB, 'latched on the coast from before the CPI''s alarming window')) && isempty(strfind(txtB, 'latched on the anchor'));
% the read behind the choice of the coast, printed at a latch with the CPI alarming: a drag that crept up on east, a jump,
% a log an older gate filled, which holds no read, and a latch on the epoch after a hand-back, whose anchor is a seed
LK = LB;  LK.cpiAlarm(206) = true;  LK.cpiRatio(206, 2) = 1.6;  LK.anchorCrept(206, 2) = true;
LK.creepCount(205, :) = [0 10 2];  LK.creepEarly(205, :) = [0 13.4 9.5];  LK.creepLate(205, :) = [0 21.0 9.1];
LJ = LA;  LJ.cpiAlarm(206) = true;  LJ.cpiRatio(206, 1) = 30;
LN = LJ;                                                                    % the read left as SPF_logInit made it: not given
LJ.creepCount(205, :) = 0;  LJ.creepEarly(205, :) = 0;  LJ.creepLate(205, :) = 0;
LS = LJ;  LS.mode(205) = 3;                                                 % the epoch before the latch a probation's last: the hand-back
txtK = evalc('matrixRow(LK, tKf, [], scn, ''crept up'');');
txtJ = evalc('matrixRow(LJ, tKf, [], scn, ''a jump'');');
txtN = evalc('matrixRow(LN, tKf, [], scn, ''an older gate'');');
txtS = evalc('matrixRow(LS, tKf, [], scn, ''a seed'');');
okCoast = okCoast && ~isempty(strfind(txtK, 'E 10, 13.4 m on average over the earlier half and 21.0 m over the later')) && ~isempty(strfind(txtK, 'N none')) ...
    && ~isempty(strfind(txtK, 'D 2, 9.5 m on average over the earlier half and 9.1 m over the later')) && ~isempty(strfind(txtK, 'The CPI''s alarm crept up, on E')) ...
    && ~isempty(strfind(txtJ, 'N none; E none; D none. The CPI''s alarm did not creep up')) && isempty(strfind(txtA, 'creep up')) ...   % no CPI alarm at that latch: no read printed
    && isempty(strfind(txtJ, 'crept up, on')) && isempty(strfind(txtN, 'creep up')) && isempty(strfind(txtN, 'the anchor''s window')) ...
    && ~isempty(strfind(txtS, 'the one seeded at the arming or the hand-back')) && isempty(strfind(txtS, 'the anchor''s window'));
fprintf('the coast of the latch named from the log, the anchor, the window''s own and the one from before the CPI''s window, and the read behind the choice: %s\n', pf(okCoast));
% the record read to tEnd only: the input fault at 149.5 s is beyond a cut at 145 s and is not counted; a cut before
% tOff is refused
fprintf('--- the record cut at 145 s ---\n');
r6 = matrixRow(L, tKf, [], scn, 'run 3 cut', 145);
okCut = r1.faults(1) == 1 && r6.faults(1) == 0 && abs(r6.tEnd - 145) < 1e-9 && abs(r6.latchDelay - 2.5) < 1e-9;
try
    matrixRow(L, tKf, [], scn, 'bad cut', 120);  okCut = false;
catch err
    okCut = okCut && ~isempty(strfind(err.message, 'tOff'));
end
fprintf('cut at 145 s drops the fault at 149.5 s and keeps the latch, a cut before tOff is refused: %s\n', pf(okCut));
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
% the same from the gate itself: every epoch through SPF_gate and SPF_logAppend
fprintf('--- the gate''s own log ---\n');
[G, tG, runG, navSig] = gateLog();
kL = G.evLatch(1);  kH = G.evHandback(1);
scnG = struct('kind', 'step', 'tOn', tG(100), 'tOff', tG(201), 'size', 30, 'dirNed', [1 0 0]);
rG = matrixRow(G, tG, runG, scnG, 'gate log');
rO = matrixRow(rmfield(G, 'coastSig'), tG, runG, scnG, 'gate log, no coastSig');
j = (kL + 1:kH - 1)';                                                        % the coast after the latch epoch, to its last epoch
grow = G.coastSig(j, 1).^2 - G.coastSig(kL, 1)^2;                           % Phi the identity: the coast's own variance adds Q, 2 m^2, per epoch
nom = (G.mode == 1);
okG = numel(G.evLatch) == 1 && kL >= 100 && kL <= 102 && numel(G.evHandback) == 1 && kH > 201 && kH < 250 && all(G.mode(kL:kH - 1) ~= 1) ...
    && isequal(G.coastSig, navSig) ...                                      % the log carries the gate's nav.sigmaPosition
    && max(max(abs(G.coastSig(nom, :) - G.sigmaPos(nom, :)))) < 1e-9 ...    % in NOMINAL the protected solution is the host's, hand-back epoch included
    && max(abs(grow - 2 * (j - kL))) < 1e-6 ...                             % through COAST and PROBATION the coast's own covariance, unbounded
    && G.coastSig(kH - 1, 1) > 5 * CST_spfParam.COAST_SIGMA_MAX && G.sigmaPos(kH - 1, 1) < CST_spfParam.COAST_SIGMA_MAX ...   % where sigmaPos is the trial's
    && abs(rG.plAtHandback - kMd * max(G.coastSig(kH - 1, :))) < 1e-9 && rG.plAtHandback > 1.5 * G.pl(kH) ...   % the coast's PL, above the monitors' on the trial
    && rO.plAtHandback == G.pl(kH) && rG.handbackDelay > 0 && ~rG.probationInSpoof && rG.maxHorizIn < 5;
fprintf('latch at epoch %d, hand-back at %d; coast sigma N %.2f m at the latch, %.2f m at its last epoch (the trial''s %.2f m); coast PL %.1f m, monitors'' %.1f m: %s\n', ...
    kL, kH, G.coastSig(kL, 1), G.coastSig(kH - 1, 1), G.sigmaPos(kH - 1, 1), rG.plAtHandback, G.pl(kH), pf(okG));
if ok1 && ok2 && ok3 && okC && okCoast && okCut && okPl && okG, fprintf('=== test_matrixRow PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d okC %d okCoast %d okCut %d okPl %d okG %d\n=== test_matrixRow FAIL ===\n', ok1, ok2, ok3, okC, okCoast, okCut, okPl, okG); end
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
