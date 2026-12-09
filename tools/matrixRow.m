function [row] = matrixRow(spfLog, tKf, run, scn, name, tEnd)
%MATRIXROW  One row of the injection-matrix table from the gate log and the nav errors of one spoofed run.
%   row = matrixRow(spfLog, tKf, run, scn)        spfLog from SPF_logAppend; tKf the epoch times (s); run the struct
%                                                 runCompare takes (t, navPos, tTrue, truePos at least), or [] for the
%                                                 gate numbers alone; scn the scenario struct of spoofScenario
%   row = matrixRow(spfLog, tKf, run, scn, name)  a name for the row (default the scenario)
%   row = matrixRow(..., name, tEnd)            the record read to tEnd (s) only: a row without a hand-back otherwise runs
%                                                 to the end of the record, and an outage or a re-acquisition there lands in
%                                                 the largest error, the budget and the clean maxima; [] for the whole record
%   Prints the reading of the run in sections of short lines and tables and returns its numbers; matrixTable(rows)
%   prints several rows as one table.
%
%   The log holds the mode of the gate after each epoch. The mode an epoch was run in is read as the mode logged on
%   the epoch before: a latch epoch is run in NOMINAL and logged COAST, the epoch a probation opens on is run in COAST
%   and logged PROBATION, a veto epoch is run in PROBATION and logged COAST, a hand-back epoch is run in PROBATION and
%   logged NOMINAL. The ratios an epoch carries are those of the mode it was run in: the monitors on the host's filter
%   in NOMINAL; the CPI against the coast in COAST, where the separation has no reading; the monitors on the trial
%   filter in PROBATION.
%
%   The sections and what each holds:
%
%   THE RUN. The scenario, the end of the records read and the time the gate was armed from.
%
%   THE LATCH. The first latch between tOn and a minute after tOff (the step back at tOff latches too): its time, its
%   delay from tOn, the monitor and the axis that fired with its ratio, and the margins of the two monitors per axis
%   on the latch epoch. Later latches there are re-latches, latches elsewhere are false alarms. Where the gate ran its
%   return check at the latch, which needs a long INS coast and rows enough to read a position from: how far the nav
%   had wandered from that coast, where the GNSS landed from it, the yardstick of the check (K_MD times the horizontal
%   sigma of the long coast plus B), and the reading. A return: the GNSS lands within the larger of the yardstick and
%   CST_spfParam.RETURN_RADIUS while the nav had wandered at least the larger of the yardstick and RETURN_WANDER; an
%   onset otherwise. Without the check the section gives no reading. The coast the gate fell back on is named from
%   the log's events: the long INS coast at a return (evReturn), the alarming separation window's own coast
%   (evOwnAnchor), the older coast from before the CPI's alarming window (evAnchorBefore), none where no anchor was
%   usable and the solution was frozen as it stood (evNoAnchor), the anchor otherwise.
%
%   DID THE CPI'S ALARM CREEP UP? At a latch with the CPI alarming, a gate that logs it: the read the choice between
%   the anchor and the older coast is made on (CST_spfParam.CPI_ANCHOR_BEFORE). Per axis, on how many of the epochs of
%   the anchor's own window, the CPI's clean close of the epoch before the latch, the reading was beyond the allowance
%   on one side, its mean size over the earlier and over the later half of them, the mark that follows, crept with
%   all but one epoch at most and the later above the earlier, and whether the alarm crept up: the CPI alarming on an
%   axis that window is marked crept on. The window's length in the notes is CST_spfParam.WINDOW_LENGTH of the file
%   on the path. Where the epoch before the latch is the arming or a hand-back the anchor is the one seeded there,
%   and the section says that in place of a read.
%
%   THE HOLD. Its length, latch to hand-back or to the end of the records, COAST and PROBATION together; the first
%   probation after the latch; the vetoes; the hand-back with its delay from tOff (BEFORE tOff: into the spoof);
%   whether it came past the hold limit COAST_BUDGET_EPOCHS (re-admitted on the coast's own covariance, the paper's
%   recovery, not certified); the coast's own protection level just before the hand-back; and the re-latches. The
%   protection level is the log's coastSig, the sigma of the protected solution, at the last epoch of the coast,
%   times K_MISSED_DETECTION, on the largest axis; a log without coastSig gives the monitors' PL of the hand-back
%   epoch, which is the trial's windows' and not the coast's, and the line says so.
%
%   THE MODES. The gate mode as logged from 10 s before tOn to 10 s after the hand-back (or tOff): the time each mode
%   starts and how long it lasts. The first and the last line are cut by that span and carry no length.
%
%   THE RETURNS. Each epoch from tOn to the hand-back (to the end of the records with a latch still open, to a minute
%   after tOff without a latch) on which the gate read the GNSS as back on the long INS coast: the nav was corrected
%   back to that coast, velocity included, and the re-validation loosened to that coast's own uncertainty. A return
%   after that hand-back is not listed.
%
%   THE MARGINS. The largest SS and CPI ratio from tOn to the later of tOff and the hand-back (to the end of the
%   records with a latch still open, to a minute after tOff without a latch), with the axis it is on, and the largest
%   on the clean armed epochs: before tOn, and from a minute after the later of tOff and the last hand-back the window
%   accounts for. Both are taken on the epochs logged NOMINAL and on the latch epochs: the monitors on the host's
%   filter, and with them the hand-back epochs, which are logged NOMINAL and carry the trial's ratios, not above 1.
%
%   THE CPI AGAINST THE COAST. A gate that logs it: the CPI of the innovations against the coast while the spoof was
%   on, from tOn to before tOff, its smallest value with its time and its median, over the epochs the gate ran in
%   COAST up to the hold limit. The dwell holds while that ratio is above 1. A latch epoch and a veto epoch are logged
%   COAST but were not run in it, and are not read; the epoch a probation opens on was run in COAST and is. Past the
%   hold limit, the coast's count of epochs above CST_spfParam.COAST_BUDGET_EPOCHS of the file on the path, the ratio
%   is formed on the coast's own covariance and the dwell no longer waits on it: those epochs are counted on a line
%   of their own and left out of the smallest and the median. Epochs with a ratio of zero are left out too: no window
%   closes on the first WINDOW_LENGTH - 1 epochs of a coast, and a window whose readings all stay within the
%   allowance reads zero as well, which the ratio alone does not tell apart.
%
%   THE RE-VALIDATION. From the latch to the hand-back or the end of the records: on how many epochs the chi-square
%   was computed and on how many it passed, the first pass, the rows the host handed over (the median, against the
%   median of the minute before the latch), q over its threshold (the median of the computed epochs), and a verdict:
%   held through the spoof where the latch came while it was on and the first probation opened after it; latched at
%   the spoof's end where the latch itself came at tOff or later, the step back of a spoof the nav had followed; or
%   the probation opened in the spoof. That last is the way to a hand-back into the spoof: the re-validation passed
%   on the rows and the R the host handed over. The points under it name what the log shows of the cause. The size
%   injected inside the protection level: an error the paper's recovery admits as within the PL; with the monitors'
%   PL, the coast covariance H P_C H' + R had grown to where the offset reads as noise. The hold limit passed before
%   the probation: the re-admission ran on the coast's own covariance and the hand-back is flagged not certified. A
%   return before it: the re-validation was loosened to the long INS coast's own uncertainty, which covers an offset
%   of this size, and the hand-back followed from that return. Fewer rows than before the latch: the host dropped the
%   rows that saw the step most, its spike filter, and the test ran on the rest. Or q far below its threshold on a
%   full row set: either the rows' R and the coast bound leave an offset of this size within the noise of
%   S = H P_C H' + R (a 20 m horizontal step on fifteen 5 m rows reads near 0.5), or the host scaled its R up on the
%   large innovations; the records' nominal and host R on the coast epochs, or cpiReplay in its nominal and host
%   modes, say which.
%
%   THE COURSE OF THE HOLD. The first 8 epochs from the latch in a row, then 10 spread to the end, and the epochs of
%   the events, the first 12 of them: latch, return, probation opening, veto, hand-back. Per epoch: the mode the gate
%   ran it in (N, C or P), the rows the host handed over, q, its threshold, pass or not, the dwell count after the
%   epoch, the CPI ratio logged, where the gate logs them the landing of the GNSS from the long INS coast and the
%   yardstick of the return check, and the event the epoch ended on. The CPI ratio is that of the mode the epoch was
%   run in: on an N line the monitors' on the host's filter, on a C line the one against the coast, q/T_N of the
%   window closed on that epoch, on a P line the trial's. So the latch line is an N line, the line a probation opens
%   on a C line with the dwell back at zero, a veto line and the hand-back line P lines. q on a C line is the
%   re-validation's; on a P line the same test on the trial's innovations, which the gate logs and does not act on.
%
%   THE NAV ERROR. With a run: nav minus truth in NED at the nav samples, with its mean over the minute before tOn
%   taken out, so what is read is what the spoof did and not where the nav sat already. At the latch (the mean of the
%   half second before), at tOff (of the 5 s before: how far the nav followed), its mean over the window from 10 s
%   after tOn, at the hand-back (of the second before), and its largest horizontal excursion from tOn to the hand-back
%   or the end. With a hand-back: the sigma on the hand-back epoch, the trial filter's, which is the host's from there
%   on; the coast's own sigma at its last epoch; the error at the hand-back over each axis' PL, K_MISSED_DETECTION
%   times that coast sigma; and whether the error sits inside the coast's PL.
%
%   THE RE-LATCHES. The later latches between tOn and a minute after tOff, three at the most, each with the hold
%   it started: its time against tOff, the hand-back of the hold before it, what alarmed, the reading of the return
%   check where it ran and the coast taken, named as for the first latch, its first probation, its vetoes, its
%   hand-back and the length of its hold, and with a run the nav error at the latch and at its hand-back, taken as
%   for the first. A re-latch at tOff or later whose hold before ended in a hand-back before tOff is the spoof's
%   end: the gate had handed the nav back into the spoof, the nav stood on the spoofed position, and the GNSS
%   stepping back at tOff reads to the gate as a new jump. Re-latches are not false alarms, which are the latches
%   outside that span.
%
%   FALSE ALARMS AND FAULTS. The latches outside tOn to a minute after tOff, and the epochs with inputFault,
%   solveFault, clamped, and past the hold limit, where coastBudgetExceeded lets the host reset; a log written while
%   that flag also rose with the coast's protection level counts those epochs too. Lists of times print six at the
%   most; the result holds them all.
%
%   Result: name, kind, size, tOn, tOff, tEnd, latchDelay, monitor, axis, ratioAtLatch, maxSsIn, maxCpiIn,
%   maxSsClean, maxCpiClean, errAtLatch [1 x 3], maxHorizIn, errAtOff [1 x 3], meanErrIn [1 x 3], handbackDelay,
%   coastLen, nVeto, errAtHandback [1 x 3], sigmaAtHandback [1 x 3], falseAlarms, tFalse, faults [1 x 4], timeline,
%   revalComputed, revalPassed, rowsCoast, rowsBefore (medians), qRatioCoast (median q over its threshold on the
%   computed coast epochs), tFirstPass, probationInSpoof, nRelatch, plAtHandback (the coast's PL just before the
%   hand-back where the log carries coastSig, the monitors' PL of the hand-back epoch otherwise), coastCpiMin and
%   coastCpiMed (the CPI against the coast while the spoof was on, over the epochs the gate ran in COAST up to the
%   hold limit, a gate that logs it), tReturn (the time of the first return from tOn to the hand-back, NaN without
%   one).
%   MATLAB desktop tool, not codegen. Runs under Octave.

if nargin < 5 || isempty(name), name = sprintf('%s %g', scn.kind, scn.size); end
BASE = 60;                                                   % s: the baseline of the nav error is its mean over this before tOn
SETTLE = 10;                                                 % s: the mean error over the window starts this long after tOn
CLEAN_AFTER = 60;                                            % s: clean epochs start this long after the hand-back
NED = {'N', 'E', 'D'};
tKf = tKf(:);
n = min([double(spfLog.count), double(spfLog.numEpochs), numel(tKf)]);
if nargin >= 6 && ~isempty(tEnd)
    nCut = find(tKf(1:n) <= tEnd, 1, 'last');
    if isempty(nCut) || tKf(nCut) < scn.tOff, error('matrixRow:tEnd', 'tEnd must lie after the scenario''s tOff and inside the record'); end
    n = nCut;
end
tKf = tKf(1:n);
tOn = scn.tOn;  tOff = scn.tOff;  tEnd = tKf(n);
if tOn > tKf(n) || tOff < tKf(1)
    error('matrixRow:scenario', 'the scenario, on from %.2f s to %.2f s, lies outside the records, %.2f s to %.2f s', tOn, tOff, tKf(1), tKf(n));
end
mode = spfLog.mode(1:n);  mode = mode(:);  armed = logical(spfLog.armed(1:n));  armed = armed(:);
ranIn = [1; mode(1:n - 1)];                                  % the mode each epoch was run in: the one logged on the epoch before
ssR = spfLog.ssRatio(1:n, :);  cpiR = spfLog.cpiRatio(1:n, :);
ev = @(f) double(spfLog.(f)(spfLog.(f) >= 1 & spfLog.(f) <= n));
latches = ev('evLatch');  handbacks = ev('evHandback');  vetoes = ev('evVeto');  probs = ev('evProbStart');
returns = [];  tReturn = NaN;                                            % returns: the nav corrected back to the long INS coast
if isfield(spfLog, 'evReturn'), returns = ev('evReturn'); end
%% the latch and the hand-back
winL = latches(tKf(latches) >= tOn & tKf(latches) <= tOff + CLEAN_AFTER);   % latches the spoof accounts for: the step back at tOff latches too
kL = [];  relatch = [];
if ~isempty(winL), kL = winL(1);  relatch = winL(2:end); end
latchDelay = NaN;  monitor = 'none';  axisName = '-';  ratioAtLatch = NaN;  kH = [];  handbackDelay = NaN;  coastLen = NaN;  nVeto = 0;
plAtHandback = NaN;  plIsCoast = false;  sigmaCoast = NaN(1, 3);  kMd = NaN;
if ~isempty(kL)
    latchDelay = tKf(kL) - tOn;
    [monitor, axisName, ratioAtLatch] = alarmOf(spfLog, ssR, cpiR, kL);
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
nomOrLatch = (mode == 1) | ismember((1:n)', latches);                  % the epochs logged NOMINAL and the latch epochs: the monitors on the
                                                                       % host's filter, and the hand-back epochs with the trial's, not above 1
maxSsIn = NaN;  maxCpiIn = NaN;  axSs = '-';  axCpi = '-';
if any(inSpan & nomOrLatch)
    [maxSsIn, i] = max(max(ssR(inSpan & nomOrLatch, :), [], 1));  axSs = 'NED';  axSs = axSs(i);
    [maxCpiIn, i] = max(max(cpiR(inSpan & nomOrLatch, :), [], 1));  axCpi = 'NED';  axCpi = axCpi(i);
end
% the CPI of the innovations against the coast while the spoof was on: the dwell holds while it is above 1. It is what
% the log carries on the epochs the gate ran in COAST: logged COAST, or PROBATION where a probation opens, after an
% epoch logged COAST. A latch epoch and a veto epoch are logged COAST and carry the ratio of the monitors that sent the
% gate there. Past the hold limit the ratio is on the coast's own covariance and holds no dwell: counted apart
cpiMax = max(cpiR, [], 2);
budget = Inf;
try, budget = double(CST_spfParam.COAST_BUDGET_EPOCHS); catch, budget = Inf; end %#ok<CTCH>
pastLimit = false(n, 1);
if isfield(spfLog, 'coastEpochs'), pastLimit = double(spfLog.coastEpochs(1:n)) > budget;  pastLimit = pastLimit(:); end
againstCoast = (ranIn == 2) & (mode == 2 | mode == 3) & tKf >= tOn & tKf < tOff & cpiMax > 0;
coastEp = againstCoast & ~pastLimit;
nPastLimit = nnz(againstCoast & pastLimit);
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
timeline = '';  changes = [];
letters = '?NCP';
for i = w'
    if i == w(1) || mode(i) ~= mode(i - 1)
        timeline = [timeline, sprintf(' %s %.1f', letters(min(max(round(mode(i)) + 1, 1), 4)), tKf(i))]; %#ok<AGROW>
        changes(end + 1) = i; %#ok<AGROW>
    end
end
timeline = strtrim(timeline);
retIn = returns(returns >= find(tKf >= tOn, 1) & returns <= kStop);
if ~isempty(retIn), tReturn = tKf(retIn(1)); end
%% the printout: sections of short lines and tables
fprintf('\nmatrixRow   %s\n', name);
headLine('THE RUN', '');
factLine('scenario', sprintf('%s %g %s, on from %.2f s to %.2f s', scn.kind, scn.size, unitOf(scn.kind), tOn, tOff));
factLine('records', sprintf('to %.2f s', tEnd));
if any(armed), factLine('armed from', sprintf('%.2f s', tKf(find(armed, 1)))); else, factLine('armed from', 'never armed'); end
headLine('THE LATCH', '');
if isempty(kL)
    factLine('latch', 'none at or after tOn');
    if all(mode(inSpan & tKf < tOff) == 1), factLine('mode', 'NOMINAL throughout the window'); end
else
    factLine('time', sprintf('%.2f s', tKf(kL)));
    factLine('after tOn', sprintf('%.1f s', latchDelay));
    factLine('alarmed', sprintf('%s on %s, at ratio %.2f', monitor, axisName, ratioAtLatch));
    axisHead(NED);
    axisRow('SS margin', numCells(ssR(kL, :), '%.2f'), 'an alarm is above 1');
    axisRow('CPI margin', numCells(cpiR(kL, :), '%.2f'), '');
    isReturn = any(returns == kL);
    if isfield(spfLog, 'returnLanding') && isfinite(spfLog.returnLanding(kL))
        factLine('nav wandered', sprintf('%.1f m from the long INS coast', spfLog.returnWander(kL)));
        factLine('GNSS landed', sprintf('%.1f m from the long INS coast', spfLog.returnLanding(kL)));
        if isfinite(yardAt(spfLog, kL)), factLine('yardstick', sprintf('%.1f m', yardAt(spfLog, kL))); end
        factLine('read as', ifelse(isReturn, 'a return', 'an onset'));
    end
    factLine('coast taken', coastTaken(spfLog, kL, isReturn));
    if isfield(spfLog, 'anchorCrept') && isfield(spfLog, 'creepCount') && spfLog.cpiAlarm(kL) && (kL > 2) && all(isfinite(spfLog.creepCount(kL - 1, :)))
        creepSection(spfLog, kL, armed, mode, NED);
    end
    headLine('THE HOLD', '');
    if isempty(kH), factLine('latch to the end', sprintf('%.1f s, the hold still open', coastLen));
    else, factLine('latch to hand-back', sprintf('%.1f s', coastLen)); end
    kFirstProb = probs(find(probs > kL & probs <= kStop, 1));
    if isempty(kFirstProb), factLine('first probation', 'none');
    else, factLine('first probation', sprintf('%.2f s, %s', tKf(kFirstProb), fromTOff(tKf(kFirstProb) - tOff))); end
    factLine('vetoes', sprintf('%d', nVeto));
    if isempty(kH)
        factLine('hand-back', sprintf('none by the end of the records, %.1f s after tOff', tEnd - tOff));
    else
        if handbackDelay < 0, factLine('hand-back', sprintf('%.2f s, %s: into the spoof', tKf(kH), fromTOff(handbackDelay)));
        else, factLine('hand-back', sprintf('%.2f s, %s', tKf(kH), fromTOff(handbackDelay))); end
        if isfield(spfLog, 'hbUncertified') && spfLog.hbUncertified(kH)
            factLine('certified', 'NO: past the hold limit COAST_BUDGET_EPOCHS, re-admitted on the coast''s own covariance');
        end
        if plIsCoast, factLine('coast PL', sprintf('%.1f m just before the hand-back', plAtHandback));
        elseif isfinite(plAtHandback), factLine('monitors'' PL', sprintf('%.1f m at the hand-back; the log carries no coast sigma', plAtHandback)); end
    end
    if isempty(relatch), factLine('re-latches', 'none');
    else, factLine('re-latches', sprintf('%d, at%s', numel(relatch), timesText(tKf(relatch)))); end
end
headLine('THE MODES', sprintf('as logged, from 10 s before tOn to 10 s after %s', ifelse(isempty(kH), 'tOff', 'the hand-back')));
MODE_ROWS = 24;                                                         % the changes printed at the most; row.timeline holds them all
fprintf('   %12s   %-10s %8s\n', 'from [s]', 'mode', 'for [s]');
for j = 1:min(numel(changes), MODE_ROWS)
    if j > 1 && j < numel(changes)
        fprintf('   %12.2f   %-10s %8.1f\n', tKf(changes(j)), modeName(mode(changes(j))), tKf(changes(j + 1)) - tKf(changes(j)));
    else
        fprintf('   %12.2f   %s\n', tKf(changes(j)), modeName(mode(changes(j))));
    end
end
if numel(changes) > MODE_ROWS, pointLine(sprintf('and %d more changes: the result''s timeline holds them all', numel(changes) - MODE_ROWS)); end
if ~isempty(retIn)
    if ~isempty(kH), stopName = 'the hand-back';  elseif ~isempty(kL), stopName = 'the end';  else, stopName = sprintf('tOff + %d s', CLEAN_AFTER); end
    headLine('THE RETURNS', sprintf('from tOn to %s: the GNSS back on the long INS coast, the nav corrected to it', stopName));
    fprintf('   %12s %12s %14s %14s\n', 't [s]', 'landed [m]', 'wandered [m]', 'yardstick [m]');
    for r = retIn(:)'
        fprintf('   %12.2f %12.1f %14.1f %14s\n', tKf(r), spfLog.returnLanding(r), spfLog.returnWander(r), num2(yardAt(spfLog, r)));
    end
end
if ~isempty(kH) && kStop >= kOff, spanName = 'tOn to the hand-back';
elseif ~isempty(kH), spanName = 'tOn to tOff';
elseif ~isempty(kL), spanName = 'tOn to the end';
else, spanName = sprintf('tOn to tOff + %d s', CLEAN_AFTER); end
headLine('THE MARGINS', 'the largest ratio; an alarm is above 1');
fprintf('   %-24s%9s%5s%9s%5s\n', 'where', 'SS', 'on', 'CPI', 'on');
fprintf('   %-24s%9s%5s%9s%5s\n', spanName, ratioText(maxSsIn), axSs, ratioText(maxCpiIn), axCpi);
fprintf('   %-24s%9s%5s%9s\n', 'clean armed epochs', ratioText(maxSsClean), ' ', ratioText(maxCpiClean));
if isfinite(coastCpiMin) || nPastLimit > 0
    headLine('THE CPI AGAINST THE COAST', 'while the spoof was on, up to the hold limit; the dwell holds while it is above 1');
    if isfinite(coastCpiMin)
        factLine('smallest', sprintf('%s, at %.2f s', ratioText(coastCpiMin), tCoastMin));
        factLine('median', ratioText(coastCpiMed));
        factLine('epochs', sprintf('%d run in COAST, each with a ratio above zero', nnz(coastEp)));
    else
        factLine('epochs', 'none run in COAST with a ratio above zero');
    end
    if nPastLimit > 0, factLine('past the hold limit', sprintf('%d more epochs, not read: the ratio holds no dwell there', nPastLimit)); end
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
    headLine('THE RE-VALIDATION', sprintf('the %d epochs from the latch to %s', numel(segC), ifelse(isempty(kH), 'the end of the records', 'the hand-back')));
    factLine('computed on', sprintf('%d', revalComputed));
    factLine('passed on', sprintf('%d', revalPassed));
    iP = find(pass, 1);
    if ~isempty(iP)
        tFirstPass = tKf(segC(iP));
        factLine('first pass', sprintf('%.2f s, %.1f s after the latch%s', tFirstPass, tFirstPass - tKf(kL), ifelse(tFirstPass < tOff, ', while the spoof was on', '')));
    else
        factLine('first pass', 'none');
    end
    factLine('rows, median', sprintf('%s in the hold, %s in the minute before the latch', countText(rowsCoast), countText(rowsBefore)));
    if isfinite(qRatioCoast), factLine('q over its threshold', sprintf('%.2f, the median of the computed epochs', qRatioCoast));
    else, factLine('q over its threshold', 'none computed'); end
    kP = probs(find(probs > kL & probs <= kStop, 1));
    probationInSpoof = ~isempty(kP) && tKf(kP) < tOff;
    if probationInSpoof
        factLine('verdict', sprintf('THE PROBATION OPENED IN THE SPOOF: at %.2f s, tOff is %.2f s', tKf(kP), tOff));
        isOffset = any(strcmp(scn.kind, {'step', 'clock'}));
        if plIsCoast && isOffset && plAtHandback >= abs(scn.size)
            pointLine(sprintf('the %g m injected are inside the coast''s own PL, %.1f m just before the hand-back', abs(scn.size), plAtHandback));
        elseif isfinite(plAtHandback) && isOffset && plAtHandback >= abs(scn.size)
            pointLine(sprintf('the %g m injected are inside the monitors'' PL, %.1f m at the hand-back', abs(scn.size), plAtHandback));
        end
        retBefore = retIn(retIn < kP);
        pastBudget = isfield(spfLog, 'hbUncertified') && ~isempty(kH) && spfLog.hbUncertified(kH);
        if pastBudget
            pointLine('the hold limit COAST_BUDGET_EPOCHS had passed: re-admitted on the coast''s own covariance, not certified');
        elseif ~isempty(retBefore)
            pointLine(sprintf('a return at %.2f s had loosened the re-validation to the long INS coast''s own uncertainty', tKf(retBefore(end))));
        elseif rowsCoast < 0.8 * rowsBefore
            pointLine(sprintf('the host handed fewer rows in the hold, %d against %d: the test ran on the rest', round(rowsCoast), round(rowsBefore)));
        elseif qRatioCoast < 0.5
            pointLine(sprintf('q at %.2f of its threshold on a full row set: the offset is within the noise of S, or the host scaled R up', qRatioCoast));
            pointLine('the records'' R on the coast epochs, or cpiReplay in its nominal and host modes, say which');
        end
    elseif ~isempty(kP) && tKf(kL) >= tOff
        factLine('verdict', sprintf('latched at the spoof''s end, no hold while it was on; probation %.1f s after tOff', tKf(kP) - tOff));
    elseif ~isempty(kP)
        factLine('verdict', sprintf('held through the spoof: the probation opened %.1f s after tOff', tKf(kP) - tOff));
    elseif ~isempty(kH)
        factLine('verdict', sprintf('NOTE: a hand-back at %.2f s without a probation start in the log', tKf(kH)));
    else
        factLine('verdict', 'no probation and no hand-back by the end of the records');
    end
    EVENT_ROWS = 12;                                                    % the event epochs added to the course at the most
    evK = unique([latches(:); returns(:); probs(:); vetoes(:); handbacks(:)])';
    evK = evK(evK >= kL & evK <= kStop);
    evK = evK(1:min(EVENT_ROWS, numel(evK)));
    pick = unique([segC(1:min(8, numel(segC))), segC(round(linspace(1, numel(segC), min(10, numel(segC))))), evK]);
    hasLand = isfield(spfLog, 'returnLanding');
    hasYard = isfield(spfLog, 'returnYardstick');
    headLine('THE COURSE OF THE HOLD', 'the first 8 epochs in a row, then spread to the end, and the epochs of the events');
    fprintf('   %10s %6s %5s %9s %8s %5s %6s %7s', 't [s]', 'ran in', 'rows', 'q', 'thr', 'pass', 'dwell', 'cpi');
    if hasLand, fprintf(' %7s', 'land'); end
    if hasYard, fprintf(' %7s', 'yard'); end
    fprintf('   %s\n', 'event');
    letters2 = '?NCP';
    for k = pick
        i = k - kL + 1;
        fprintf('   %10.2f %6s %5d %9.1f %8.1f %5s %6d %7s', tKf(k), letters2(min(max(round(ranIn(k)) + 1, 1), 4)), rows(i), q(i), thr(i), ...
            ifelse(pass(i), 'yes', '-'), spfLog.dwell(k), ratioText(max(cpiR(k, :))));
        if hasLand, fprintf(' %7s', num2(spfLog.returnLanding(k))); end
        if hasYard, fprintf(' %7s', num2(spfLog.returnYardstick(k))); end
        evt = eventAt(k, latches, returns, probs, vetoes, handbacks);
        if isempty(evt), fprintf('\n'); else, fprintf('   %s\n', evt); end
    end
    pointLine('ran in: the mode the gate ran the epoch in, N nominal, C coast, P probation; the event is what it ended on');
    pointLine('cpi on an N line: the monitors'' on the host''s filter; on a C line: against the coast; on a P line: the trial''s');
    pointLine('cpi 0: no window closed on that epoch, or every reading within the allowance');
    pointLine('q, pass on a P line: the same test on the trial''s innovations; the gate does not act on it');
    if hasLand && hasYard
        pointLine('land, yard: where the GNSS lands from the long INS coast and the yardstick of the return check, m');
    elseif hasLand
        pointLine('land: where the GNSS lands from the long INS coast, m');
    end
end
%% the nav error
errAtLatch = NaN(1, 3);  maxHorizIn = NaN;  errAtOff = NaN(1, 3);  meanErrIn = NaN(1, 3);  errAtHandback = NaN(1, 3);  sigmaAtHandback = NaN(1, 3);
t = [];  err = [];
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
    if any(base), headLine('THE NAV ERROR', sprintf('nav minus truth, m; its mean over %.0f to %.0f s taken out', tOn - BASE, tOn));
    else, headLine('THE NAV ERROR', 'nav minus truth, m; no sample in the minute before tOn, nothing taken out'); end
else
    headLine('THE NAV ERROR', 'no run given: no nav error');
end
share = NaN(1, 3);                                                      % per axis: the nav error at the hand-back over that axis' PL
if plIsCoast, share = abs(errAtHandback) ./ (kMd * sigmaCoast); end
if ~isempty(run) || ~isempty(kH)
    axisHead(NED);
    if ~isempty(run)
        if ~isempty(kL), axisRow('at the latch', errCells(errAtLatch), ''); end
        axisRow('at tOff', errCells(errAtOff), 'the mean of the 5 s before');
        axisRow(sprintf('mean, %.0f to %.0f s', tOn + SETTLE, tOff), errCells(meanErrIn), '');
        if ~isempty(kH), axisRow('at the hand-back', errCells(errAtHandback), ''); end
    end
    if ~isempty(kH), axisRow('sigma at hand-back', numCells(sigmaAtHandback, '%.1f'), 'the trial filter''s, the host''s from there on'); end
    if plIsCoast
        axisRow('coast sigma', numCells(sigmaCoast, '%.1f'), sprintf('at the coast''s last epoch, %.2f s', tKf(kH - 1)));
        if all(isfinite(share)), axisRow('error over the PL', numCells(share, '%.2f'), 'the error at the hand-back over each axis'' PL'); end
    end
end
if ~isempty(run)
    if isfinite(maxHorizIn)
        factLine('largest horizontal', sprintf('%.1f m, from tOn to %s', maxHorizIn, ifelse(isempty(kH), 'the end of the records', 'the hand-back')));
    else
        factLine('largest horizontal', 'none: no nav sample with a truth in the span');
    end
end
if plIsCoast
    factLine('coast PL', sprintf('%.1f m, K_MISSED_DETECTION times the largest coast sigma', plAtHandback));
    if all(isfinite(share))
        [worst, i] = max(share);
        if worst <= 1
            factLine('verdict', sprintf('inside the coast''s PL: %.2f of its axis'' PL at the most, on %s', worst, NED{i}));
        else
            factLine('verdict', sprintf('OUTSIDE the coast''s PL on %s, %.2f of its axis'' PL: the coast covariance does not cover it', NED{i}, worst));
        end
    end
end
%% the re-latches: the later latches the spoof accounts for, each with the hold it started
if ~isempty(relatch)
    RELATCH_ROWS = 3;                                                   % the re-latches printed at the most
    headLine('THE RE-LATCHES', 'after the first latch, up to a minute after tOff: the spoof''s own, not false alarms');
    for j = 1:min(numel(relatch), RELATCH_ROWS)
        kR = relatch(j);
        kHr = handbacks(find(handbacks > kR, 1));                       % the hand-back of the hold it started
        kBefore = handbacks(find(handbacks < kR, 1, 'last'));           % the hand-back of the hold before it
        [monR, axR, ratioR] = alarmOf(spfLog, ssR, cpiR, kR);
        if j > 1, fprintf('\n'); end
        factLine('time', sprintf('%.2f s, %s', tKf(kR), fromTOff(tKf(kR) - tOff)));
        if ~isempty(kBefore)
            factLine('hold before it', sprintf('handed back at %.2f s, %s', tKf(kBefore), fromTOff(tKf(kBefore) - tOff)));
            if tKf(kBefore) < tOff && tKf(kR) >= tOff
                factLine('what it is', 'the spoof''s end: the GNSS stepped back while the nav stood on the spoofed position');
            end
        end
        factLine('alarmed', sprintf('%s on %s, at ratio %.2f', monR, axR, ratioR));
        isReturnR = any(returns == kR);
        if isfield(spfLog, 'returnLanding') && isfinite(spfLog.returnLanding(kR))
            factLine('read as', ifelse(isReturnR, 'a return', 'an onset'));
        end
        factLine('coast taken', coastTaken(spfLog, kR, isReturnR));
        if isempty(kHr), kEndR = n; else, kEndR = kHr; end
        kProbR = probs(find(probs > kR & probs <= kEndR, 1));
        if isempty(kProbR), factLine('first probation', 'none');
        else, factLine('first probation', sprintf('%.2f s, %s', tKf(kProbR), fromTOff(tKf(kProbR) - tOff))); end
        if isempty(kHr)
            factLine('vetoes', sprintf('%d', nnz(vetoes > kR)));
            factLine('hand-back', sprintf('none by the end of the records, %.1f s after tOff', tEnd - tOff));
            factLine('latch to the end', sprintf('%.1f s, the hold still open', tEnd - tKf(kR)));
        else
            factLine('vetoes', sprintf('%d', nnz(vetoes > kR & vetoes < kHr)));
            if tKf(kHr) < tOff, factLine('hand-back', sprintf('%.2f s, %s: into the spoof', tKf(kHr), fromTOff(tKf(kHr) - tOff)));
            else, factLine('hand-back', sprintf('%.2f s, %s', tKf(kHr), fromTOff(tKf(kHr) - tOff))); end
            if isfield(spfLog, 'hbUncertified') && spfLog.hbUncertified(kHr)
                factLine('certified', 'NO: past the hold limit COAST_BUDGET_EPOCHS, re-admitted on the coast''s own covariance');
            end
            factLine('latch to hand-back', sprintf('%.1f s', tKf(kHr) - tKf(kR)));
        end
        if ~isempty(run)
            axisHead(NED);
            axisRow('nav error at the latch', errCells(meanAround(t, err, tKf(kR), 0.5)), '');
            if ~isempty(kHr), axisRow('nav error at hand-back', errCells(meanAround(t, err, tKf(kHr), 1)), ''); end
        end
    end
    if numel(relatch) > RELATCH_ROWS
        pointLine(sprintf('and %d more, at%s', numel(relatch) - RELATCH_ROWS, timesText(tKf(relatch(RELATCH_ROWS + 1:end)))));
    end
end
%% false alarms and faults
headLine('FALSE ALARMS AND FAULTS', '');
if isempty(falseL), factLine('false alarms', 'none');
else, factLine('false alarms', sprintf('%d, at%s', numel(falseL), timesText(tKf(falseL)))); end
if any(faults), factLine('faults', sprintf('inputFault %d, solveFault %d, clamped %d, past the hold limit %d epochs', faults));
else, factLine('faults', 'none'); end
fprintf('\n');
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

function [monitor, axisName, ratio] = alarmOf(spfLog, ssR, cpiR, k)
% which monitor alarmed at the latch of epoch k, on which axes, and its ratio: read on the latch epoch and the one
% before it; the ratio is the separation's where it alarmed, the CPI's otherwise
monitor = 'none';
look = max(1, k - 1):k;
ss = any(spfLog.ssAlarm(look));  cpi = any(spfLog.cpiAlarm(look));
if ss && cpi, monitor = 'SS+CPI';  elseif ss, monitor = 'SS';  elseif cpi, monitor = 'CPI'; end
ax = any(spfLog.alarmAxis(look, :), 1);
letters = 'NED';  axisName = letters(ax);
if isempty(axisName), axisName = '-'; end
if ss, ratio = max(max(ssR(look, :))); else, ratio = max(max(cpiR(look, :))); end
end

function [u] = unitOf(kind)
if any(strcmp(kind, {'ramp', 'clockRamp'})), u = 'm/s'; else, u = 'm'; end
end

function [s] = ifelse(c, a, b)
if c, s = a; else, s = b; end
end

function [y] = yardAt(spfLog, k)
% the yardstick of the return check at epoch k, NaN where the log carries none
y = NaN;
if isfield(spfLog, 'returnYardstick'), y = spfLog.returnYardstick(k); end
end

function [s] = num2(x)
if isnan(x), s = '-'; else, s = sprintf('%.1f', x); end
end

function [s] = ratioText(x)
% a ratio as text: a dash where the run has none, a plain 0 for an exact zero, and more digits where two decimals
% would read as that zero
if isnan(x), s = '-';
elseif x == 0, s = '0';
elseif abs(x) < 0.00005, s = sprintf('%.0e', x);
elseif abs(x) < 0.005, s = sprintf('%.4f', x);
else, s = sprintf('%.2f', x); end
end

function [s] = countText(x)
% a count as text, a dash where there is none to give
if isfinite(x), s = sprintf('%d', round(x)); else, s = '-'; end
end

function [txt] = timesText(t)
% a list of times, six at the most, and how many more there are
LIST = 6;
txt = sprintf(' %.2f s', t(1:min(LIST, numel(t))));
if numel(t) > LIST, txt = [txt sprintf(' and %d more', numel(t) - LIST)]; end
end

function [txt] = fromTOff(d)
% a time against tOff in words: d seconds after it, or before it
if d < 0, txt = sprintf('%.1f s BEFORE tOff', -d); else, txt = sprintf('%.1f s after tOff', d); end
end

function [txt] = modeName(m)
% the gate mode in words
names = {'?', 'NOMINAL', 'COAST', 'PROBATION'};
txt = names{min(max(round(m) + 1, 1), 4)};
end

function [txt] = coastTaken(spfLog, kL, isReturn)
% the coast the gate fell back on at the latch of epoch kL, named from the events of the log
if isReturn
    txt = 'the long INS coast: the nav corrected back to it';
elseif isfield(spfLog, 'evOwnAnchor') && any(double(spfLog.evOwnAnchor) == kL)
    txt = 'the alarming separation window''s own coast';
elseif isfield(spfLog, 'evAnchorBefore') && any(double(spfLog.evAnchorBefore) == kL)
    txt = 'the older coast, from before the CPI''s alarming window';
elseif isfield(spfLog, 'evNoAnchor') && any(double(spfLog.evNoAnchor) == kL)
    txt = 'none: no usable anchor, the solution frozen as it stood';
else
    txt = 'the anchor';
end
end

function [txt] = eventAt(k, latches, returns, probs, vetoes, handbacks)
% the events of epoch k in words
txt = '';
if any(latches == k), txt = [txt ', latch']; end
if any(returns == k), txt = [txt ', return']; end
if any(probs == k), txt = [txt ', probation opens']; end
if any(vetoes == k), txt = [txt ', veto']; end
if any(handbacks == k), txt = [txt ', hand-back']; end
if ~isempty(txt), txt = txt(3:end); end
end

function headLine(titleText, sub)
% a section head of the printout: a blank line, the title, and what the section covers
if isempty(sub), fprintf('\n%s\n', titleText); else, fprintf('\n%s   %s\n', titleText, sub); end
end

function factLine(key, value)
% one fact of the printout: its name and its value
fprintf('   %-24s %s\n', key, value);
end

function pointLine(txt)
% one point of a list
fprintf('   - %s\n', txt);
end

function axisHead(names)
% the column heads of a table with one column per axis
fprintf('   %-24s%s\n', ' ', sprintf('%9s', names{:}));
end

function axisRow(label, cells, note)
% one row of such a table: its name, one cell per axis, and a note
if isempty(note)
    fprintf('   %-24s%s\n', label, sprintf('%9s', cells{:}));
else
    fprintf('   %-24s%s    %s\n', label, sprintf('%9s', cells{:}), note);
end
end

function [c] = numCells(v, fmt)
% values as text, a dash where there is none to give
c = cell(1, numel(v));
for i = 1:numel(v)
    if isfinite(v(i)), c{i} = sprintf(fmt, v(i)); else, c{i} = '-'; end
end
end

function [c] = errCells(v)
% errors as text with their sign, a dash where there is none to give; one that rounds to zero carries no sign
c = cell(1, numel(v));
for i = 1:numel(v)
    if ~isfinite(v(i)), c{i} = '-';
    elseif abs(v(i)) < 0.05, c{i} = '0.0';
    else, c{i} = sprintf('%+.1f', v(i)); end
end
end

function [c] = countCells(v)
% counts as text
c = cell(1, numel(v));
for i = 1:numel(v), c{i} = sprintf('%d', round(v(i))); end
end

function [c] = meanCells(v, counts)
% means as text, a dash where no epoch stands behind them
c = cell(1, numel(v));
for i = 1:numel(v)
    if isfinite(v(i)) && (counts(i) > 0.5), c{i} = sprintf('%.2f', v(i)); else, c{i} = '-'; end
end
end

function [c] = flagCells(flags)
% flags as yes and no
c = cell(1, numel(flags));
for i = 1:numel(flags)
    if flags(i), c{i} = 'yes'; else, c{i} = 'no'; end
end
end

function creepSection(spfLog, kL, armed, mode, names)
% the read behind the choice of the coast at a latch by the CPI: the anchor's own window, the CPI's clean close of the
% epoch before the latch, per axis, and whether the alarm crept up on an axis the CPI alarmed on. The anchor is that
% close where the two epochs before the latch were armed and logged NOMINAL; otherwise the epoch before the latch is
% the arming, armed and the one before it not, or a hand-back, logged NOMINAL after one logged PROBATION, and the
% anchor is the one seeded there
crept = logical(spfLog.anchorCrept(kL, :));  alarmed = spfLog.cpiRatio(kL, :) > 1;
if ~(armed(kL - 1) && armed(kL - 2) && mode(kL - 1) == 1 && mode(kL - 2) == 1)
    headLine('DID THE CPI''S ALARM CREEP UP?', 'the anchor is the one seeded at the arming or the hand-back');
    factLine('verdict', 'did not creep up: no window behind a seed, no mark');
else
    nCpi = double(CST_spfParam.WINDOW_LENGTH);
    counts = spfLog.creepCount(kL - 1, :);
    headLine('DID THE CPI''S ALARM CREEP UP?', sprintf('the anchor''s window, the %d epochs before the latch', nCpi));
    axisHead(names);
    axisRow('epochs beyond', countCells(counts), sprintf('of %d: the reading beyond the allowance, on one side', nCpi));
    axisRow('earlier half, m', meanCells(spfLog.creepEarly(kL - 1, :), counts), 'the mean size of the reading over those epochs');
    axisRow('later half, m', meanCells(spfLog.creepLate(kL - 1, :), counts), '');
    axisRow('marked crept', flagCells(crept), sprintf('%d or more beyond, and larger later than earlier', nCpi - 1));
    axisRow('CPI alarm on it', flagCells(alarmed), '');
    if any(crept & alarmed)
        factLine('verdict', sprintf('crept up on %s', strjoin(names(crept & alarmed), ' and ')));
    else
        factLine('verdict', 'did not creep up');
    end
end
end
