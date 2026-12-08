function [row] = matrixRow(spfLog, tKf, run, scn, name, tEnd)
%MATRIXROW  One row of the injection-matrix table from the gate log and the nav errors of one spoofed run.
%   row = matrixRow(spfLog, tKf, run, scn)        spfLog from SPF_logAppend; tKf the epoch times (s); run the struct
%                                                 runCompare takes (t, navPos, tTrue, truePos at least), or [] for the
%                                                 gate numbers alone; scn the scenario struct of spoofScenario
%   row = matrixRow(spfLog, tKf, run, scn, name)  a name for the row (default the scenario)
%   row = matrixRow(..., name, tEnd)            the record read to tEnd (s) only: a row without a hand-back otherwise runs
%                                                 to the end of the record, and an outage or a re-acquisition there lands in
%                                                 the largest error, the budget and the clean maxima; [] for the whole record
%   Prints the reading of the run and returns its numbers; matrixTable(rows) prints several rows as one table.
%   The nav position error is nav minus truth in NED at the nav samples, with its mean over the minute before tOn
%   taken out, so what is read is what the spoof did, not where the nav sat already.
%   What is read: the gate mode through the window; the first latch at or after tOn (its delay from tOn, the
%   monitor and axis that fired, its ratio); the largest SS and CPI ratio from tOn to the hand-back (or the end), and
%   the largest on the clean armed epochs (before tOn, and from a minute after the hand-back); the nav error at the
%   latch, its largest horizontal excursion from tOn to the hand-back, the error at tOff (how far the nav followed); the
%   latch counted is the first between tOn and a minute after tOff (the step back at tOff latches too), later ones there
%   are re-latches, latches elsewhere are false alarms, and the clean epochs run from a minute after the later of tOff
%   and the last hand-back of the window
%   and its mean over the window after 10 s; the hand-back (its delay from tOff, the coast length, the vetoes, the
%   error and the sigma carried at the hand-back, and the coast's own protection level just before it: the log's
%   coastSig, the sigma of the protected solution, at the last epoch of the coast, times K_MISSED_DETECTION, on the
%   largest axis for the row and per axis against the nav error there; a log without coastSig gives the monitors' PL
%   of the hand-back epoch, which is the trial's windows' and not the coast's, and the printout says so); false alarms
%   (latches outside the window and the hand-back);
%   faults (inputFault, solveFault, clamped, and the epochs past the hold limit, where coastBudgetExceeded lets the host
%   reset; a log written while that flag also rose with the coast's protection level counts those epochs too).
%   At a latch with the CPI alarming, a gate that logs it: the read the choice between the anchor and the coast from
%   before the alarming window is made on (CST_spfParam.CPI_ANCHOR_BEFORE). Per axis, on how many of the epochs of the
%   anchor's own window, the CPI's clean close of the epoch before the latch, the reading was beyond the allowance on
%   one side, its mean size over the earlier and over the later half of them, and whether the alarm crept up: the CPI
%   alarming on an axis that window is marked crept on. Where the epoch before the latch is the arming or a hand-back
%   the anchor is the one seeded there, and the printout says that in place of a read.
%   After a latch, the re-validation through the coast: per
%   epoch the rows the host handed over, the chi-square q against its threshold, pass or not and the dwell, with the
%   first pass and whether the probation opened while the spoof was still on (a hand-back into the spoof: the
%   re-validation passed on the rows and S the host handed over, fewer rows than before the latch when the host
%   dropped the rows that saw the step most, its spike filter, or q far below its threshold on a full row set when S carries an R the
%   host scaled up on large innovations).
%   Result: name, kind, size, tOn, tOff, tEnd, latchDelay, monitor, axis, ratioAtLatch, maxSsIn, maxCpiIn,
%   maxSsClean, maxCpiClean, errAtLatch [1 x 3], maxHorizIn, errAtOff [1 x 3], meanErrIn [1 x 3], handbackDelay,
%   coastLen, nVeto, errAtHandback [1 x 3], sigmaAtHandback [1 x 3], falseAlarms, tFalse, faults [1 x 4], timeline,
%   revalComputed, revalPassed, rowsCoast, rowsBefore (medians), qRatioCoast (median q over its threshold on the
%   computed coast epochs), tFirstPass, probationInSpoof, plAtHandback (the coast's PL just before the hand-back where
%   the log carries coastSig, the monitors' PL of the hand-back epoch otherwise), coastCpiMin and coastCpiMed (the CPI
%   against the coast while the spoof was on, a gate that logs it). The SS and CPI maxima are taken on NOMINAL epochs
%   and the latch epochs; the coast's own CPI is reported apart.
%   MATLAB desktop tool, not codegen. Runs under Octave.

if nargin < 5 || isempty(name), name = sprintf('%s %g', scn.kind, scn.size); end
BASE = 60;                                                   % s: the baseline of the nav error is its mean over this before tOn
SETTLE = 10;                                                 % s: the mean error over the window starts this long after tOn
CLEAN_AFTER = 60;                                            % s: clean epochs start this long after the hand-back
tKf = tKf(:);
n = min([double(spfLog.count), double(spfLog.numEpochs), numel(tKf)]);
if nargin >= 6 && ~isempty(tEnd)
    nCut = find(tKf(1:n) <= tEnd, 1, 'last');
    if isempty(nCut) || tKf(nCut) < scn.tOff, error('matrixRow:tEnd', 'tEnd must lie after the scenario''s tOff and inside the record'); end
    n = nCut;
end
tKf = tKf(1:n);
tOn = scn.tOn;  tOff = scn.tOff;  tEnd = tKf(n);
mode = spfLog.mode(1:n);  armed = logical(spfLog.armed(1:n));
ssR = spfLog.ssRatio(1:n, :);  cpiR = spfLog.cpiRatio(1:n, :);
ev = @(f) double(spfLog.(f)(spfLog.(f) >= 1 & spfLog.(f) <= n));
latches = ev('evLatch');  handbacks = ev('evHandback');  vetoes = ev('evVeto');  probs = ev('evProbStart');
returns = [];  tReturn = NaN;                                            % returns: the nav corrected back to the long INS coast
if isfield(spfLog, 'evReturn'), returns = ev('evReturn'); end
fprintf('matrixRow: %s, %s %g %s on %.2f to %.2f s (scenario), records to %.2f s', name, scn.kind, scn.size, unitOf(scn.kind), tOn, tOff, tEnd);
if any(armed), fprintf('; armed from %.2f s\n', tKf(find(armed, 1))); else, fprintf('; never armed\n'); end
%% the latch and the hand-back
winL = latches(tKf(latches) >= tOn & tKf(latches) <= tOff + CLEAN_AFTER);   % latches the spoof accounts for: the step back at tOff latches too
kL = [];  relatch = [];
if ~isempty(winL), kL = winL(1);  relatch = winL(2:end); end
latchDelay = NaN;  monitor = 'none';  axisName = '-';  ratioAtLatch = NaN;  kH = [];  handbackDelay = NaN;  coastLen = NaN;  nVeto = 0;
plAtHandback = NaN;  plIsCoast = false;  sigmaCoast = NaN(1, 3);  kMd = NaN;
if ~isempty(kL)
    latchDelay = tKf(kL) - tOn;
    look = max(1, kL - 1):kL;
    ss = any(spfLog.ssAlarm(look));  cpi = any(spfLog.cpiAlarm(look));
    if ss && cpi, monitor = 'SS+CPI';  elseif ss, monitor = 'SS';  elseif cpi, monitor = 'CPI'; end
    ax = any(spfLog.alarmAxis(look, :), 1);
    letters = 'NED';  axisName = letters(ax);
    if isempty(axisName), axisName = '-'; end
    if ss, ratioAtLatch = max(max(ssR(look, :))); else, ratioAtLatch = max(max(cpiR(look, :))); end
    kH = handbacks(find(handbacks > kL, 1));
    if ~isempty(kH)
        handbackDelay = tKf(kH) - tOff;  coastLen = tKf(kH) - tKf(kL);
        nVeto = nnz(vetoes > kL & vetoes < kH);
        if isfield(spfLog, 'coastSig') && kH > 1 && all(isfinite(spfLog.coastSig(kH - 1, :)))
            % the coast's own sigma at its last epoch: at the hand-back epoch itself the gate has taken the host's P back
            sigmaCoast = spfLog.coastSig(kH - 1, :);
            kMd = CST_spfParam.K_MISSED_DETECTION;
            plAtHandback = kMd * max(sigmaCoast);  plIsCoast = true;
        elseif isfield(spfLog, 'pl')
            plAtHandback = spfLog.pl(kH);                               % a log before coastSig: the monitors' PL on the trial's windows
        end
    else
        coastLen = tEnd - tKf(kL);  nVeto = nnz(vetoes > kL);
    end
end
if ~isempty(kH), kStop = kH;                                            % the hand-back
elseif ~isempty(kL), kStop = n;                                         % a latch still open at the end
else, kStop = find(tKf <= tOff + CLEAN_AFTER, 1, 'last'); end           % no latch: tOff and the minute of its step back
kOff = find(tKf <= tOff, 1, 'last');
inSpan = (1:n)' >= find(tKf >= tOn, 1) & (1:n)' <= max(kStop, kOff);   % tOn to the later of tOff and the hand-back
nomOrLatch = (mode == 1) | ismember((1:n)', latches);                  % the monitors on the host: NOMINAL epochs and the latch epochs
maxSsIn = NaN;  maxCpiIn = NaN;  axSs = '-';  axCpi = '-';
if any(inSpan & nomOrLatch)
    [maxSsIn, i] = max(max(ssR(inSpan & nomOrLatch, :), [], 1));  axSs = 'NED';  axSs = axSs(i);
    [maxCpiIn, i] = max(max(cpiR(inSpan & nomOrLatch, :), [], 1));  axCpi = 'NED';  axCpi = axCpi(i);
end
% the CPI of the innovations against the coast while the spoof was on: the dwell holds while it is above 1
cpiMax = max(cpiR, [], 2);
coastEp = (mode == 2) & tKf >= tOn & tKf <= tOff & cpiMax > 0;
coastCpiMin = NaN;  coastCpiMed = NaN;  tCoastMin = NaN;
if any(coastEp)
    kc = find(coastEp);  [coastCpiMin, i] = min(cpiMax(kc));  tCoastMin = tKf(kc(i));  coastCpiMed = median(cpiMax(kc));
end
% the clean epochs: before tOn, and from a minute after the later of tOff and the last hand-back the window accounts for;
% none after it while a latch of the window is still open at the end
hbW = handbacks(tKf(handbacks) >= tOn & tKf(handbacks) <= tOff + 2 * CLEAN_AFTER);
tQuiet = max([tOff, tKf(hbW)']);
openLatch = ~isempty(winL) && (isempty(handbacks) || max(handbacks) < max(winL));
clean = armed & nomOrLatch & tKf < tOn;
if ~openLatch, clean = clean | (armed & nomOrLatch & tKf > tQuiet + CLEAN_AFTER); end
maxSsClean = NaN;  maxCpiClean = NaN;
if any(clean), maxSsClean = max(max(ssR(clean, :)));  maxCpiClean = max(max(cpiR(clean, :))); end
falseL = setdiff(latches, winL);                                       % latches outside tOn to a minute after tOff
faults = [nnz(spfLog.inputFault(1:n)), nnz(spfLog.solveFault(1:n)), nnz(spfLog.clamped(1:n)), nnz(spfLog.budgetOut(1:n))];
%% the mode timeline from 10 s before tOn to 10 s after the hand-back (or tOff)
if isempty(kH), tStop = tOff; else, tStop = tKf(kH); end
w = find(tKf >= tOn - 10 & tKf <= tStop + 10);
timeline = '';
letters = '?NCP';
for i = w'
    if i == w(1) || mode(i) ~= mode(i - 1)
        timeline = [timeline, sprintf(' %s %.1f', letters(min(max(round(mode(i)) + 1, 1), 4)), tKf(i))]; %#ok<AGROW>
    end
end
timeline = strtrim(timeline);
%% the gate lines
if isempty(kL)
    fprintf('   gate: no latch at or after tOn; mode through the window%s: %s\n', ifelse(all(mode(inSpan & tKf < tOff) == 1), ' NOMINAL throughout', ''), timeline);
else
    fprintf('   gate: latch at %.2f s, %.1f s after tOn, %s on %s at ratio %.2f', tKf(kL), latchDelay, monitor, axisName, ratioAtLatch);
    if isempty(kH)
        fprintf('; no hand-back by the end of the run (%.1f s after tOff), %d vetoes\n', tEnd - tOff, nVeto);
    else
        kP = probs(find(probs > kL & probs <= kH, 1));
        if isempty(kP), sP = ''; else, sP = sprintf('probation at %.2f s, ', tKf(kP)); end
        if handbackDelay < 0
            fprintf('; coast %.1f s; %s%d vetoes; hand-back at %.2f s, %.1f s BEFORE tOff: into the spoof', coastLen, sP, nVeto, tKf(kH), -handbackDelay);
        else
            fprintf('; coast %.1f s; %s%d vetoes; hand-back at %.2f s, %.1f s after tOff', coastLen, sP, nVeto, tKf(kH), handbackDelay);
        end
        if plIsCoast, fprintf('; coast PL %.1f m just before the hand-back', plAtHandback);
        elseif isfinite(plAtHandback), fprintf('; monitors'' PL %.1f m at the hand-back, the log carries no coast sigma', plAtHandback); end
        if isfield(spfLog, 'hbUncertified') && ~isempty(kH) && spfLog.hbUncertified(kH)
            fprintf('\n   the hand-back came past the hold limit COAST_BUDGET_EPOCHS: re-admitted on the coast''s own covariance, the paper''s recovery, NOT certified');
        end
        fprintf('\n');
    end
    if ~isempty(relatch)
        fprintf('   re-latched %d time(s) within the window and the minute after it, at%s\n', numel(relatch), sprintf(' %.2f s', tKf(relatch)));
    end
    if isfield(spfLog, 'returnLanding') && isfinite(spfLog.returnLanding(kL))
        fprintf('   at the latch the nav had wandered %.1f m from the long INS coast and the GNSS landed %.1f m from it%s', ...
            spfLog.returnWander(kL), spfLog.returnLanding(kL), yardText(spfLog, kL));
        if any(returns == kL)
            fprintf(': a return, the nav corrected back to that coast\n');
        elseif isfield(spfLog, 'evOwnAnchor') && any(double(spfLog.evOwnAnchor) == kL)
            fprintf(': an onset, latched on the alarming separation window''s own coast\n');
        elseif isfield(spfLog, 'evAnchorBefore') && any(double(spfLog.evAnchorBefore) == kL)
            fprintf(': an onset, latched on the coast from before the CPI''s alarming window\n');
        else
            fprintf(': an onset, latched on the anchor\n');
        end
    end
    if isfield(spfLog, 'anchorCrept') && isfield(spfLog, 'creepCount') && spfLog.cpiAlarm(kL) && (kL > 2) && all(isfinite(spfLog.creepCount(kL - 1, :)))
        fprintf('   %s\n', creepText(spfLog, kL, armed, mode));
    end
    fprintf('   timeline (mode and the time it starts): %s\n', timeline);
end
retIn = returns(returns >= find(tKf >= tOn, 1) & returns <= kStop);
if ~isempty(retIn)
    tReturn = tKf(retIn(1));
    for r = retIn(:)'
        fprintf('   return at %.2f s: the GNSS landed %.1f m from the long INS coast while the nav had wandered %.1f m from it%s; the nav corrected\n', ...
            tKf(r), spfLog.returnLanding(r), spfLog.returnWander(r), yardText(spfLog, r));
        fprintf('   back to that coast, velocity included, and the re-validation loosened to the coast''s own uncertainty\n');
    end
end
fprintf('   largest ratio on the NOMINAL epochs from tOn to the later of tOff and the hand-back: SS %.2f (%s), CPI %.2f (%s); on the clean armed\n', ...
    maxSsIn, axSs, maxCpiIn, axCpi);
fprintf('   NOMINAL epochs SS %.2f, CPI %.2f\n', maxSsClean, maxCpiClean);
if isfinite(coastCpiMin)
    fprintf('   CPI against the coast while the spoof was on: min %.2f (at %.2f s), median %.2f over %d coast epochs with a closed window (the dwell\n', ...
        coastCpiMin, tCoastMin, coastCpiMed, nnz(coastEp));
    fprintf('   holds while it is above 1)\n');
end
%% the re-validation through the coast: what let the gate hand back
revalComputed = NaN;  revalPassed = NaN;  rowsCoast = NaN;  rowsBefore = NaN;  qRatioCoast = NaN;  tFirstPass = NaN;  probationInSpoof = false;
if ~isempty(kL) && isfield(spfLog, 'qReval')
    minMeas = 4;
    try, minMeas = double(CST_spfParam.REVAL_MIN_MEAS); catch, minMeas = 4; end %#ok<CTCH>
    segC = kL:kStop;
    q = spfLog.qReval(segC);  thr = spfLog.revalThr(segC);  rows = spfLog.numMeas(segC);  done = logical(spfLog.revalDone(segC));
    pass = done & q >= 0 & q < thr & rows >= minMeas;
    revalComputed = nnz(done);  revalPassed = nnz(pass);
    rowsCoast = median(rows);
    bef = max(1, kL - 120):kL - 1;
    if ~isempty(bef), rowsBefore = median(spfLog.numMeas(bef)); end
    okQ = done & thr > 0;
    if any(okQ), qRatioCoast = median(q(okQ) ./ thr(okQ)); end
    fprintf('   re-validation through the coast, %d epochs from the latch to the hand-back or the end: computed on %d, passed on %d; rows the host handed\n', ...
        numel(segC), revalComputed, revalPassed);
    fprintf('   over median %d (the minute before the latch %d); q at %.2f of its threshold (median of the computed epochs)\n', round(rowsCoast), round(rowsBefore), qRatioCoast);
    iP = find(pass, 1);
    if ~isempty(iP)
        tFirstPass = tKf(segC(iP));
        fprintf('   first pass at %.2f s, %.1f s after the latch', tFirstPass, tFirstPass - tKf(kL));
        if tFirstPass < tOff, fprintf(', while the spoof was on'); end
        fprintf('\n');
    end
    kP = probs(find(probs > kL & probs <= kStop, 1));
    probationInSpoof = ~isempty(kP) && tKf(kP) < tOff;
    pick = unique([segC(1:min(8, numel(segC))), segC(round(linspace(1, numel(segC), min(10, numel(segC)))))]);
    fprintf('   course (the first 8 epochs in a row, then spread to the end):\n');
    hasLand = isfield(spfLog, 'returnLanding');
    hasYard = isfield(spfLog, 'returnYardstick');
    fprintf('   %10s %5s %5s %9s %8s %5s %5s %7s', 't [s]', 'mode', 'rows', 'q', 'thr', 'pass', 'dwell', 'cpi');
    if hasLand, fprintf(' %7s', 'land'); end
    if hasYard, fprintf(' %7s', 'yard'); end
    fprintf('\n');
    letters2 = '?NCP';
    for k = pick
        i = k - kL + 1;
        fprintf('   %10.2f %5s %5d %9.1f %8.1f %5s %5d %7.2f', tKf(k), letters2(min(max(round(mode(k)) + 1, 1), 4)), rows(i), q(i), thr(i), ...
            ifelse(pass(i), 'yes', '-'), spfLog.dwell(k), max(cpiR(k, :)));
        if hasLand, fprintf(' %7s', num2(spfLog.returnLanding(k))); end
        if hasYard, fprintf(' %7s', num2(spfLog.returnYardstick(k))); end
        fprintf('\n');
    end
    fprintf('   (cpi = the CPI of the innovations against the coast, q/T_N of the window closed that epoch; a gate that logs it holds the dwell while it is above 1');
    if hasLand
        fprintf(';\n   land = where the GNSS lands from the long INS coast, m: a return when within the yardstick while the nav had wandered at least\n');
        fprintf('   the yardstick from it; yard = that yardstick, K_MD * sigma of the long coast (horizontal) + B, never below %g / %g m', ...
            CST_spfParam.RETURN_RADIUS, CST_spfParam.RETURN_WANDER);
    end
    fprintf(')\n');
    if probationInSpoof
        fprintf('   VERDICT: the probation opened at %.2f s while the spoof was on (tOff %.2f s): the re-validation passed on the rows and S the host\n', tKf(kP), tOff);
        fprintf('            handed over, a hand-back into the spoof');
        if plIsCoast && any(strcmp(scn.kind, {'step', 'clock'})) && plAtHandback >= abs(scn.size)
            fprintf('; the %g m injected sit inside the coast''s own protection level (%.1f m just before the hand-back), an error the\n', abs(scn.size), plAtHandback);
            fprintf('            paper''s recovery admits as within the PL');
        elseif isfinite(plAtHandback) && any(strcmp(scn.kind, {'step', 'clock'})) && plAtHandback >= abs(scn.size)
            fprintf('; the %g m injected sit inside the monitors'' protection level (%.1f m at the hand-back): the coast covariance\n', abs(scn.size), plAtHandback);
            fprintf('            H P_C H'' + R had grown to where the offset reads as noise, which the design tolerates as an error within the PL');
        end
        retBefore = retIn(retIn < kP);
        pastBudget = isfield(spfLog, 'hbUncertified') && ~isempty(kH) && spfLog.hbUncertified(kH);
        if pastBudget
            fprintf('; the hold limit COAST_BUDGET_EPOCHS had passed before the probation opened: the re-admission ran on the coast''s own\n');
            fprintf('            covariance, the paper''s recovery, and the hand-back is flagged not certified\n');
        elseif ~isempty(retBefore)
            fprintf('; a return at %.2f s had loosened the re-validation to the long INS coast''s own uncertainty, which covers an\n', tKf(retBefore(end)));
            fprintf('            offset of this size: the hand-back followed from that return, not from the rows'' R or the coast bound\n');
        elseif rowsCoast < 0.8 * rowsBefore
            fprintf('; the host handed fewer rows during the coast (%d against %d): its spike filter dropped the rows that\n            saw the step most, and the test ran on the rest\n', round(rowsCoast), round(rowsBefore));
        elseif qRatioCoast < 0.5
            fprintf('; q sat at %.2f of its threshold on a full row set: either the rows'' R and the coast bound leave an offset of\n', qRatioCoast);
            fprintf('            this size within the noise of S = H P_C H'' + R (a 20 m horizontal step on fifteen 5 m rows reads near 0.5), or S\n');
            fprintf('            carries an R the host scaled up on the large innovations; the records'' nominal and host R on the coast epochs,\n');
            fprintf('            or cpiReplay in its nominal and host modes, say which\n');
        else
            fprintf('\n');
        end
    elseif ~isempty(kP)
        fprintf('   the probation opened at %.2f s, %.1f s after tOff: the re-validation held through the spoof\n', tKf(kP), tKf(kP) - tOff);
    elseif ~isempty(kH)
        fprintf('   NOTE: a hand-back at %.2f s without a probation start in the log\n', tKf(kH));
    else
        fprintf('   no probation and no hand-back by the end of the records\n');
    end
end
%% the nav error
errAtLatch = NaN(1, 3);  maxHorizIn = NaN;  errAtOff = NaN(1, 3);  meanErrIn = NaN(1, 3);  errAtHandback = NaN(1, 3);  sigmaAtHandback = NaN(1, 3);
if ~isempty(kH), sigmaAtHandback = spfLog.sigmaPos(kH, :); end
if ~isempty(run)
    t = run.t(:);
    err = navErrNed(run, t);
    base = t >= tOn - BASE & t < tOn & all(isfinite(err), 2);
    if any(base), err = err - repmat(mean(err(base, :), 1), numel(t), 1); end
    if isempty(kH), tH = tEnd; else, tH = tKf(kH); end
    span = t >= tOn & t <= tH & all(isfinite(err), 2);
    if any(span), maxHorizIn = max(hypot(err(span, 1), err(span, 2))); end
    if ~isempty(kL), errAtLatch = meanAround(t, err, tKf(kL), 0.5); end
    errAtOff = meanAround(t, err, tOff, 5);
    win = t >= tOn + SETTLE & t < tOff & all(isfinite(err), 2);
    if any(win), meanErrIn = mean(err(win, :), 1); end
    if ~isempty(kH), errAtHandback = meanAround(t, err, tKf(kH), 1); end
    fprintf('   nav error (nav minus truth, NED, its mean over %.0f to %.0f s taken out): at tOff N %+.1f E %+.1f D %+.1f m (mean of the 5 s before);\n', ...
        tOn - BASE, tOn, errAtOff);
    fprintf('   mean over %.0f to %.0f s N %+.1f E %+.1f D %+.1f m; largest horizontal from tOn to the hand-back or the end %.1f m\n', ...
        tOn + SETTLE, tOff, meanErrIn, maxHorizIn);
    if ~isempty(kL), fprintf('   at the latch N %+.1f E %+.1f D %+.1f m', errAtLatch); end
    if ~isempty(kH), fprintf('; at the hand-back N %+.1f E %+.1f D %+.1f m, sigma carried N %.1f E %.1f D %.1f m', errAtHandback, sigmaAtHandback); end
    if ~isempty(kL), fprintf('\n'); end
else
    fprintf('   no run given: no nav error\n');
end
if plIsCoast
    fprintf('   the coast at its last epoch, %.2f s: sigma N %.1f E %.1f D %.1f m, PL %.1f m (K_MISSED_DETECTION times the largest)', ...
        tKf(kH - 1), sigmaCoast, plAtHandback);
    share = abs(errAtHandback) ./ (kMd * sigmaCoast);                   % per axis: the nav error at the hand-back over that axis' PL
    if all(isfinite(share))
        [worst, i] = max(share);  letters = 'NED';
        fprintf(';\n   the nav error at the hand-back is %.2f of its axis'' PL at the most (%s): %s', worst, letters(i), ...
            ifelse(worst <= 1, 'inside the coast''s PL', 'OUTSIDE the coast''s PL, the coast covariance does not cover the error it carried'));
    end
    fprintf('\n');
end
%% false alarms and faults
if isempty(falseL), fprintf('   false alarms: none');
else, fprintf('   false alarms: %d latch(es) outside the window and the hand-back, at%s', numel(falseL), sprintf(' %.2f s', tKf(falseL))); end
if any(faults), fprintf('; faults: inputFault %d, solveFault %d, clamped %d, past the hold limit %d epochs\n', faults);
else, fprintf('; faults: none\n'); end
row = struct('name', name, 'kind', scn.kind, 'size', scn.size, 'tOn', tOn, 'tOff', tOff, 'tEnd', tEnd, ...
    'latchDelay', latchDelay, 'monitor', monitor, 'axis', axisName, 'ratioAtLatch', ratioAtLatch, ...
    'maxSsIn', maxSsIn, 'maxCpiIn', maxCpiIn, 'maxSsClean', maxSsClean, 'maxCpiClean', maxCpiClean, ...
    'errAtLatch', errAtLatch, 'maxHorizIn', maxHorizIn, 'errAtOff', errAtOff, 'meanErrIn', meanErrIn, ...
    'handbackDelay', handbackDelay, 'coastLen', coastLen, 'nVeto', nVeto, 'errAtHandback', errAtHandback, ...
    'sigmaAtHandback', sigmaAtHandback, 'falseAlarms', numel(falseL), 'tFalse', tKf(falseL)', 'faults', faults, 'timeline', timeline, ...
    'revalComputed', revalComputed, 'revalPassed', revalPassed, 'rowsCoast', rowsCoast, 'rowsBefore', rowsBefore, ...
    'qRatioCoast', qRatioCoast, 'tFirstPass', tFirstPass, 'probationInSpoof', probationInSpoof, 'nRelatch', numel(relatch), ...
    'plAtHandback', plAtHandback, 'coastCpiMin', coastCpiMin, 'coastCpiMed', coastCpiMed, 'tReturn', tReturn);
end

%------------------------------------------------------------------------
function [e] = navErrNed(run, t)
% nav minus truth in NED (m) at the nav samples t: truth interpolated on its own time base
a = 6378137;  e2 = 6.69437999014e-3;
tr = NaN(numel(t), 3);
for c = 1:3, tr(:, c) = interp1(run.tTrue(:), run.truePos(:, c), t, 'linear', NaN); end
L = tr(:, 1);  s2 = sin(L).^2;
Rm = a * (1 - e2) ./ (1 - e2 * s2).^1.5;  Rn = a ./ sqrt(1 - e2 * s2);
e = [(run.navPos(:, 1) - tr(:, 1)) .* (Rm + tr(:, 3)), (run.navPos(:, 2) - tr(:, 2)) .* (Rn + tr(:, 3)) .* cos(L), -(run.navPos(:, 3) - tr(:, 3))];
end

function [m] = meanAround(t, err, t0, before)
% the mean of err over the 'before' seconds up to t0 (the nearest sample when none falls inside)
sel = t > t0 - before & t <= t0 & all(isfinite(err), 2);
if any(sel), m = mean(err(sel, :), 1);
else, [~, i] = min(abs(t - t0));  m = err(i, :); end
end

function [u] = unitOf(kind)
if any(strcmp(kind, {'ramp', 'clockRamp'})), u = 'm/s'; else, u = 'm'; end
end

function [s] = ifelse(c, a, b)
if c, s = a; else, s = b; end
end

function s = yardText(spfLog, k)
% the yardstick of the return check at epoch k, where the log carries it
s = '';
if isfield(spfLog, 'returnYardstick') && isfinite(spfLog.returnYardstick(k))
    s = sprintf(' (yardstick %.1f m)', spfLog.returnYardstick(k));
end
end
function [s] = num2(x)
if isnan(x), s = '-'; else, s = sprintf('%.1f', x); end
end

function [txt] = creepText(spfLog, kL, armed, mode)
% the read behind the choice of the coast at a latch by the CPI: the anchor's own window, the CPI's clean close of the
% epoch before the latch, per axis, and whether the alarm crept up on an axis the CPI alarmed on. The anchor is that
% close where the two epochs before the latch were armed NOMINAL ones; otherwise the epoch before the latch is the
% arming or a hand-back and the anchor is the one seeded there
names = 'NED';
crept = logical(spfLog.anchorCrept(kL, :));  alarmed = spfLog.cpiRatio(kL, :) > 1;
if ~(armed(kL - 1) && armed(kL - 2) && mode(kL - 1) == 1 && mode(kL - 2) == 1)
    txt = 'the anchor at this latch is the one seeded at the arming or the hand-back, no window behind it: no mark, the CPI''s alarm did not creep up';
else
    txt = 'the anchor''s window, the epochs before the latch with the reading beyond the allowance on one side:';
    for a = 1:3
        c = spfLog.creepCount(kL - 1, a);
        if c > 0
            txt = [txt sprintf(' %s %d, %.1f m on average over the earlier half and %.1f m over the later', names(a), c, spfLog.creepEarly(kL - 1, a), spfLog.creepLate(kL - 1, a))]; %#ok<AGROW>
        else
            txt = [txt sprintf(' %s none', names(a))]; %#ok<AGROW>
        end
        if a < 3, txt = [txt ';']; end %#ok<AGROW>
    end
    if any(crept & alarmed)
        txt = [txt sprintf('. The CPI''s alarm crept up, on %s', names(crept & alarmed))];
    else
        txt = [txt '. The CPI''s alarm did not creep up'];
    end
end
end
