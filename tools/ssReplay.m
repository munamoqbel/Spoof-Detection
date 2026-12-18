function [res] = ssReplay(spfMeasLog, propTelLog, tKf, spfLog, windows, nominalBias, tWin)
%SSREPLAY  The SS test replayed on the saved records at several window lengths: the bias allowance a clean stretch
%   needs at each length, and the drag each length would catch.
%   res = ssReplay(spfMeasLog, propTelLog, tKf, spfLog)    windows of 10, 20, 40, 80 and 120 epochs, B from the
%                                                          CST_spfParam on the path (the host's values)
%   res = ssReplay(..., spfLog, windows)                   the window lengths in epochs, counted as SS_WINDOW_LENGTH is
%   res = ssReplay(..., windows, nominalBias)              B per NED position state (m): one row for every length, or
%                                                          one row per window length in the order of windows (the
%                                                          needB of the clean twin, with the margin the host wants)
%   res = ssReplay(..., nominalBias, tWin)                 a spoofed run: tWin [tOn tOff] in s on tKf, the spoof on for
%                                                          tOn <= t < tOff (tOn alone: on to the end). The clean part
%                                                          is then the armed epochs before tOn, and the epochs from
%                                                          tOn to the first latch of the logged run are read apart
%   spfMeasLog: the per-epoch spfMeas records (struct array or cell; priorState, postState and postCov are read).
%   propTelLog: the propTel the gate received on the same epochs (struct array or cell; accumPhi, accumQ). tKf: their
%   times (s). spfLog: the gate log of the run, [] for none. The three are read as the same epochs from the first on.
%   On the path: the gate's files with the host's CST_spfParam, and kujur_params.
%
%   What is replayed. In NOMINAL the gate opens a window on every alarm-free epoch. The window's coast is that epoch's
%   solution propagated INS-only: its separation d from the aided solution is the sum of the filter's increments since
%   (E28), its covariance P_C the P+ of the opening epoch, as the gate reads it (SPF_coastStartCov), propagated with the
%   gate's Phi and Q (SPF_coastPropTel, E31). Every epoch each open window is tested on each monitored axis: |d| against
%   k_FA sigma_SS + B, sigma_SS^2 = P_C - P+ (Eq. 49, 50). A window of N epochs is tested N - 1 times, after 1 to N - 1
%   increments. The replay keeps one bank of the longest length asked and reads every length from it: a gate with
%   window length N would have tested the windows of 1 to N - 1 increments, with the k_FA its length gives,
%   norminv(1 - P_FA- / nAxes / N / 2) (designConstants: the SS false-alert allocation of kujur_params divided by N for
%   the N - 1 tests of a window). Nothing else of the gate is replayed: no CPI, no latch, no anchor.
%   Epochs. The log holds the mode the gate LEFT each epoch in. The test is replayed on the epochs the gate ENTERED in
%   NOMINAL, armed or in its warm-up (the pool runs in shadow there). The latch epoch is one of them: the log shows it
%   as COAST, but its test was the NOMINAL one, on the host's own update. The bank is emptied after a latch epoch, on a
%   shadow alarm of the warm-up, on an epoch the log marks with an input fault or whose record or propTel is empty, of
%   another size or not finite, and at the start of an epoch on which the gate held no window (its logged protection
%   level is zero: the gate was re-initialised). The epochs of a hold are not read; the hand-back epoch opens the first
%   window again. What is printed counts the armed epochs among the tested ones. The warm-up, its shadow alarms and the
%   arming are the logged gate's: a gate of another length would have had its own. Without a log every epoch counts.
%   After a hand-back the gate still holds the windows its probation opened on the trial while the bank starts again
%   empty: for the N - 1 epochs from a hand-back a gate of length N tests windows the bank does not have, and need and
%   ratio are read on fewer windows there.
%   The clean stretch. need = max over the windows tested of |d| - k_FA sigma_SS: the allowance that epoch needs for
%   the test of that length to stay silent. needB, its largest value over the clean epochs, never below zero, is the
%   B that length needs on this stretch (the host's rule for B: the largest separation a clean run produced). It is the
%   largest value of one stretch, without margin: another stretch like it can need more. The gate log's ssSep and
%   ssSig hold the window with the largest margin at the B of the run only, so at the gate's own length the same read
%   from the log is a lower bound of this one. sigma_SS by the number of increments, median over the clean epochs, is
%   printed at the full length. A length whose B given is below its need on an axis is marked: with that B the test
%   alarms on the clean stretch itself, so its drag floor and its first alarm in a spoofed run are not the spoof's.
%   The drag. A drag of v m/s that the filter follows without lag separates the aided solution from a window's coast by
%   v a dt after a increments, so a length catches it once v a dt > k_FA sigma_SS(a) + B at an age it tests: the
%   slowest drag caught is the least (k_FA sigma_SS(a) + B) / (a dt) over a = 1 to N - 1, printed on the median
%   sigma_SS with the B given and with the B the stretch needs, and on the 95th percentile of sigma_SS with the B
%   given. It is a lower bound, for a drag along one axis: a nav that trails the drag and a drag between two axes need
%   a faster one. What a followed drag did is read in the spoof block of its run.
%   The spoofed run (tWin). From tOn to the first latch of the logged run, that epoch included (the records are the
%   host's own updates that far: from the epoch after a latch the host was on the gate's coast), per window length:
%   while the spoof is on, tOn <= t < tOff as tools/spoofScenario injects it, the first epoch the test would have
%   alarmed with the B given and the largest ratio |d| / (k_FA sigma_SS + B); and apart, from tOff on, the same two.
%   A run that followed the spoof meets its step back there: an alarm from tOff on is the return of the true ranges,
%   not the spoof caught.
%   The anchor at the first alarm while on. A latch falls back on a coast and so takes that coast's separation out of
%   the nav, on every state. Printed per length and alarming axis: of the oldest window over its threshold, among
%   those opened in armed NOMINAL from the arming or the hand-back epoch on, its age, its separation on the axis and
%   on the axis' velocity state (CST_spfParam.COAST_VEL_STATES), its coast sigma on the axis, which is the sigma at
%   the latch a fall-back on it would carry, and how many windows are over their threshold; of the coast
%   WINDOW_LENGTH increments back, the one the CPI's clean close hands to the anchor, the same two; and the
%   difference, what stays in the hold when the gate falls back on the second. The gate falls back on the second, and
%   with CST_spfParam.SS_ANCHOR_OWN on the first when it is older than the anchor's and the CPI does not alarm on that epoch.
%   With a log, the replay at the gate's own SS_WINDOW_LENGTH with the K_FALSE_ALERT and SS_NOMINAL_BIAS on the path
%   is set against the log's ssRatio on the armed epochs, the SS_WINDOW_LENGTH - 1 epochs from each hand-back left out and
%   counted: equal when the log was made by this gate on these records with the constants on the path. A difference
%   is printed as a warning, with what tells a wrong constant from a wrong epoch, read from the log's own ssSep, ssSig
%   and ssRatio: the k_FA and the B the log was made with (|ssSep| / ssRatio = k_FA ssSig + B on every epoch); whether
%   the windows it names are in the bank, which no constant changes, so that they are when the log and the records
%   are on the same epochs; and whether their sigma_SS agrees, which the coast Q and the sigma floors on the path
%   change. The tables are then the reading of the constants on the path, not of the gate that made the log.
%   MATLAB desktop tool, not codegen. Runs under Octave with tools/octave_shim. The cost grows with the longest
%   length: one 22 x 22 covariance per open window and epoch.
%
%   Result: t, windows, kFa [1 x nW], dt, axes, tested, armed, clean, latch [K x 1], bias [nW x 3] (the B used per
%   length), need and ratio [K x nW x nAxes] (NaN where no window was testable), sigAge [K x A x nAxes] (sigma_SS by
%   number of increments, single, NaN where none), needB [nW x 3] (per NED position state, as nominalBias; NaN where
%   nothing was tested), needAt [nW x nAxes] (s), belowNeed [nW x nAxes] (the B given is below the need), sigMed and
%   sig95 [A x nAxes], vFloorGiven, vFloorNeed and vFloor95 [nW x nAxes] (m/s), vFloorAge [nW x nAxes] (the window age
%   in s at which vFloorGiven is reached), matchCount, matchOf, matchMaxDiff, matchLeftOut, matchFirstDiff (the
%   comparison with the log, the armed epochs after a hand-back left out of it, the time of its first difference; NaN
%   without one), matchDiffT (the times of the epochs that differ), diffStart and diffLength (the stretches they come
%   in: start in s, length in epochs), diffLower and diffHigher (the differing epochs on which the replay reads below
%   and above the log on some axis), logKfa and logBias [1 x nAxes] (the k_FA and B the log was made with, from its
%   own columns), sepOf, sepCount and sigCount (readings of the log's ssSep on the compared epochs, those found in the
%   bank, and those whose sigma_SS agrees too), difOf, difNamed, difFound and difSig (the axis readings that differ,
%   those on which the log names a window, those found in the bank, and those whose sigma_SS agrees too), and with
%   tWin: window, exactUntil (s), firstAlarm and maxRatio [nW x nAxes] while the spoof is on (s, NaN for none),
%   firstAlarmAfter and maxRatioAfter [nW x nAxes] from tOff on; and the anchor at that first alarm, NaN without one:
%   alarmAge [nW x nAxes] (s, the age of the oldest window over its threshold that the gate may take, NaN when all
%   opened before the arming or the hand-back), alarmCount (the windows over their threshold), ownTakes
%   [nW x nAxes x 2] (that window's separation on the axis, m, and on the axis' velocity state, m/s: what a fall-back
%   on its coast takes out of the nav), ownSigma (its coast sigma on the axis, m), cpiTakes [nW x nAxes x 2] (the same
%   two of the coast WINDOW_LENGTH increments back, the CPI's clean close).

REC_FIELDS = {'priorState', 'postState', 'postCov'};
TEL_FIELDS = {'accumPhi', 'accumQ'};
if nargin < 4, spfLog = []; end
if nargin < 5 || isempty(windows), windows = [10 20 40 80 120]; end
axes = double(CST_spfParam.MONITORED_AXES(:))';
nAx = numel(axes);
% the solution separation's own window and allowance. A CST_spfParam from before the two detectors were given
% their own has neither constant: the CPI's window and allowance are then read for the separation as well
try
    nCst = double(CST_spfParam.SS_WINDOW_LENGTH);  biasCst = double(CST_spfParam.SS_NOMINAL_BIAS(:))';
catch
    nCst = double(CST_spfParam.WINDOW_LENGTH);  biasCst = double(CST_spfParam.CPI_NOMINAL_BIAS(:))';
end
if nargin < 6 || isempty(nominalBias)
    nominalBias = biasCst;  biasSrc = 'CST_spfParam on the path';
else
    nominalBias = double(nominalBias);  biasSrc = 'argument';
end
if nargin < 7, tWin = []; end
windowsIn = round(double(windows(:))');
[windows, iu] = unique(windowsIn, 'first');
if size(nominalBias, 2) < max(axes), error('ssReplay: nominalBias needs a column per NED position state (%d)', max(axes)); end
if size(nominalBias, 1) == 1
    biasW = repmat(nominalBias, numel(windows), 1);
elseif size(nominalBias, 1) == numel(windowsIn)
    biasW = nominalBias(iu, :);
else
    error('ssReplay: nominalBias has one row, or one row per window length (%d)', numel(windowsIn));
end
keep = windows >= 2;
windows = windows(keep);  biasW = biasW(keep, :);
nW = numel(windows);
if nW == 0, error('ssReplay: window lengths of 2 epochs or more'); end
counts = [numel(spfMeasLog), numel(propTelLog), numel(tKf)];
K = min(counts);
if K < 2, error('ssReplay: at least two epochs of records, propTel and times'); end
t = double(tKf(:));  t = t(1:K);
dt = median(diff(t));
n = 0;                                                      % the state count, from the first record that holds one
for k = 1:K
    [s, okS] = epochOf(spfMeasLog, k, REC_FIELDS);
    if okS && ~isempty(s.postState), n = numel(s.postState);  break; end
end
if n == 0, error('ssReplay: no record with a postState'); end

%% the thresholds per length (designConstants: the SS allocation shared over the axes and divided by N)
prm = kujur_params();
pFaMinus = prm.P_FA_minus / nAx;
kFa = sqrt(2) * erfcinv(pFaMinus ./ windows);               % norminv(1 - (pFaMinus / N) / 2)
kCst = double(CST_spfParam.K_FALSE_ALERT);

%% the epochs the test is replayed on, and the ones counted
% tested: the gate entered the epoch in NOMINAL. endsNominal: it left it in NOMINAL. latch: entered in NOMINAL, left in
% COAST. A hand-back epoch was entered out of NOMINAL and left in it: its test was the probation's, a window opens on it.
tested = true(K, 1);  endsNominal = true(K, 1);  armed = true(K, 1);  latch = false(K, 1);
armedLogged = true(K, 1);                                   % the log's own armed flag, true without a log
shadowAlarm = false(K, 1);  poolEmpty = false(K, 1);  faulted = false(K, 1);
if ~isempty(spfLog)
    nL = min([K, double(spfLog.count), numel(spfLog.mode)]);
    md = double(spfLog.mode(1:nL));  md = md(:);
    logArmed = logical(spfLog.armed(1:nL));  logArmed = logArmed(:);
    tested(:) = false;  endsNominal(:) = false;  armed(:) = false;
    armedLogged(:) = false;  armedLogged(1:nL) = logArmed;
    endsNominal(1:nL) = (md == 1);
    if nL >= 1, tested(1) = (md(1) == 1); end
    if nL >= 2, tested(2:nL) = (md(1:nL-1) == 1); end
    latch(1:nL) = tested(1:nL) & ~endsNominal(1:nL);
    armed(1:nL) = logArmed & tested(1:nL);
    shadowAlarm(1:nL) = tested(1:nL) & ~logArmed & (any(spfLog.ssRatio(1:nL, :) > 1, 2) | any(spfLog.cpiRatio(1:nL, :) > 1, 2));
    if isfield(spfLog, 'pl')
        pl = double(spfLog.pl(1:nL));  pl = pl(:);
        if any(pl(tested(1:nL)) > 0)                         % a log that holds the protection level at all
            poolEmpty(1:nL) = tested(1:nL) & (pl == 0);
        end
    end
    if isfield(spfLog, 'inputFault')
        f = logical(spfLog.inputFault(1:nL));  faulted(1:nL) = f(:);
    end
end

%% the bank, indexed by the number of increments a window has taken
A = max(windows) - 1;
sep = zeros(n, A);  cov = zeros(n, n, A);  valid = false(1, A);
havePrev = false;  covPrev = zeros(n);
need = NaN(K, nW, nAx);  ratio = NaN(K, nW, nAx);  ratioCst = NaN(K, nAx);
sigAge = NaN(K, A, nAx, 'single');
canCompare = ~isempty(spfLog) && (nCst - 1 <= A) && (nCst >= 2);
% what tells a wrong constant from a wrong epoch when the comparison fails: the separation of the window the log names
% depends on no constant, so it is in the bank whenever the log and the records are on the same epochs; its sigma_SS
% depends on the coast Q and on the sigma floors
haveSepLog = canCompare && isfield(spfLog, 'ssSep') && isfield(spfLog, 'ssSig') && any(spfLog.ssSig(:) > 0);
nLs = 0;
if haveSepLog, nLs = min([K, double(spfLog.count), size(spfLog.ssSep, 1), size(spfLog.ssSig, 1), size(spfLog.ssRatio, 1)]); end
sepAsked = false(K, nAx);  sepFound = false(K, nAx);  sigSame = false(K, nAx);
% the anchor a latch would fall back on, kept per epoch when a spoof window is given. Of the oldest window over its
% threshold among those the gate may take with SS_ANCHOR_OWN, opened in armed NOMINAL from the arming or the hand-back
% epoch on: its age, its separation on the axis and on the axis' velocity state, and its coast sigma, with the number
% of windows over their threshold. And the separation of the coast the CPI's clean close hands to the anchor,
% WINDOW_LENGTH increments back at a latch epoch.
% trustRun: the armed NOMINAL epochs in a row up to each epoch, as the gate counts them (zero on the arming epoch,
% whose pass was the shadow one, and from a latch to the hand-back): a window of that many increments or fewer is one
% the gate may take
haveWin = ~isempty(tWin);
trustRun = zeros(K, 1);  runNow = 0;
for k = 1:K
    isArming = (k == 1) || (armed(k) && ~armedLogged(k - 1));
    if armed(k) && ~isArming, runNow = runNow + 1; else, runNow = 0; end
    trustRun(k) = runNow;
end
nCpi = double(CST_spfParam.WINDOW_LENGTH);
velOf = zeros(1, nAx);                                      % the velocity state of each monitored axis, 0 when not known
posStates = double(CST_spfParam.COAST_POS_STATES(:))';  velStates = double(CST_spfParam.COAST_VEL_STATES(:))';
for ia = 1:nAx
    iv = find(posStates == axes(ia), 1);
    if ~isempty(iv) && (iv <= numel(velStates)) && (velStates(iv) <= n), velOf(ia) = velStates(iv); end
end
if haveWin
    alAge = NaN(K, nW, nAx);  alCount = zeros(K, nW, nAx);  alPos = NaN(K, nW, nAx);  alVel = NaN(K, nW, nAx);
    alSig = NaN(K, nW, nAx);  cpPos = NaN(K, nAx);  cpVel = NaN(K, nAx);
end
for k = 1:K
    [s, okS] = epochOf(spfMeasLog, k, REC_FIELDS);
    [p, okP] = epochOf(propTelLog, k, TEL_FIELDS);
    good = okS && okP && ~faulted(k);
    if good
        good = numel(s.postState) == n && numel(s.priorState) == n && isequal(size(s.postCov), [n n]) ...
            && isequal(size(p.accumPhi), [n n]) && isequal(size(p.accumQ), [n n]);
    end
    if good
        good = all(isfinite(s.postState(:))) && all(isfinite(s.priorState(:))) && all(isfinite(s.postCov(:))) ...
            && all(isfinite(p.accumPhi(:))) && all(isfinite(p.accumQ(:)));
    end
    if ~good || ~tested(k)
        valid(:) = false;  havePrev = false;
        if good && endsNominal(k)                           % a hand-back epoch: the window the gate opens on it
            covPrev = SPF_coastStartCov(s.postCov);  havePrev = true;
        end
        continue
    end
    if poolEmpty(k)                                         % the gate held no window on this epoch: re-initialised
        valid(:) = false;  havePrev = false;
    end
    p = SPF_coastPropTel(p);
    Phi = p.accumPhi;  Q = p.accumQ;
    inc = s.postState(:) - s.priorState(:);
    postCov = SPF_coastStartCov(s.postCov);
    % every open window takes this epoch's increment (E28) and its coast one propagation (E31), as SPF_ssMonitor does
    for a = A:-1:2
        if valid(a - 1)
            cov(:, :, a) = Phi * cov(:, :, a - 1) * Phi' + Q;
        end
    end
    if A >= 2
        sep(:, 2:A) = Phi * sep(:, 1:A-1) + repmat(inc, 1, A - 1);
        valid(2:A) = valid(1:A-1);
    end
    if havePrev                                             % the window opened on the previous epoch's solution
        sep(:, 1) = inc;  cov(:, :, 1) = Phi * covPrev * Phi' + Q;  valid(1) = true;
    else
        valid(1) = false;
    end
    % the test of every open window on every monitored axis (Eq. 49, 50)
    pd = diag(postCov);
    for ia = 1:nAx
        ax = axes(ia);
        dAbs = abs(sep(ax, :));
        v = reshape(cov(ax, ax, :), 1, A) - pd(ax);
        ok = valid & (v > 0);
        sg = sqrt(max(v, 0));
        sigAge(k, ok, ia) = sg(ok);
        for w = 1:nW
            j = 1:(windows(w) - 1);  j = j(ok(j));
            if ~isempty(j)
                need(k, w, ia)  = max(dAbs(j) - kFa(w) * sg(j));
                ratio(k, w, ia) = max(dAbs(j) ./ (kFa(w) * sg(j) + biasW(w, ax)));
                if haveWin
                    over = dAbs(j) > kFa(w) * sg(j) + biasW(w, ax);
                    alCount(k, w, ia) = sum(over);
                    jo = j(over & (j <= trustRun(k)));      % over their threshold, and opened where the gate may take them
                    if ~isempty(jo)
                        jb = max(jo);                       % the oldest of them
                        alAge(k, w, ia) = jb;  alPos(k, w, ia) = sep(ax, jb);  alSig(k, w, ia) = sqrt(max(cov(ax, ax, jb), 0));
                        if velOf(ia) > 0, alVel(k, w, ia) = sep(velOf(ia), jb); end
                    end
                end
            end
        end
        if haveWin && (nCpi <= A) && valid(nCpi)
            cpPos(k, ia) = sep(ax, nCpi);
            if velOf(ia) > 0, cpVel(k, ia) = sep(velOf(ia), nCpi); end
        end
        if canCompare
            j = 1:(nCst - 1);  j = j(ok(j));
            if ~isempty(j), ratioCst(k, ia) = max(dAbs(j) ./ (kCst * sg(j) + biasCst(ax))); end
        end
        if haveSepLog && (k <= nLs) && (spfLog.ssSig(k, ia) > 0)   % the window the log names: is it in the bank?
            sepAsked(k, ia) = true;
            j = find(valid(1:(nCst - 1)));
            if ~isempty(j)
                dLog = abs(double(spfLog.ssSep(k, ia)));  sLog = double(spfLog.ssSig(k, ia));
                [dMin, jm] = min(abs(dAbs(j) - dLog));
                if dMin <= 1e-6 * max(1, dLog)
                    sepFound(k, ia) = true;
                    sigSame(k, ia) = abs(sg(j(jm)) - sLog) <= 1e-6 * max(1, sLog);
                end
            end
        end
    end
    if shadowAlarm(k) || latch(k)                           % a shadow alarm of the warm-up and a latch close the windows,
        valid(:) = false;  havePrev = false;                % and none opens
    else
        covPrev = postCov;  havePrev = true;
    end
end

%% the clean stretch: the B each length needs, sigma_SS by age, the slowest drag caught
clean = armed;
if ~isempty(tWin), clean = clean & (t < tWin(1)); end
needB = NaN(nW, 3);  needAt = NaN(nW, nAx);  belowNeed = false(nW, nAx);
for w = 1:nW
    for ia = 1:nAx
        x = need(:, w, ia);  x(~clean) = NaN;
        [mx, im] = max(x);
        if isfinite(mx)
            needB(w, axes(ia)) = max(mx, 0);  needAt(w, ia) = t(im);
            belowNeed(w, ia) = biasW(w, axes(ia)) < needB(w, axes(ia));
        end
    end
end
sigMed = NaN(A, nAx);  sig95 = NaN(A, nAx);
for ia = 1:nAx
    for a = 1:A
        x = double(sigAge(clean, a, ia));  x = sort(x(isfinite(x)));
        if ~isempty(x)
            sigMed(a, ia) = median(x);  sig95(a, ia) = x(max(1, ceil(0.95 * numel(x))));
        end
    end
end
vFloorGiven = NaN(nW, nAx);  vFloorNeed = NaN(nW, nAx);  vFloor95 = NaN(nW, nAx);  vFloorAge = NaN(nW, nAx);
for w = 1:nW
    a = (1:(windows(w) - 1))';
    for ia = 1:nAx
        ax = axes(ia);
        sm = sigMed(a, ia);  okA = isfinite(sm);
        if any(okA)
            vg = (kFa(w) * sm(okA) + biasW(w, ax)) ./ (a(okA) * dt);
            vn = (kFa(w) * sm(okA) + needB(w, ax)) ./ (a(okA) * dt);
            v9 = (kFa(w) * sig95(a(okA), ia) + biasW(w, ax)) ./ (a(okA) * dt);
            aa = a(okA);
            [vFloorGiven(w, ia), ig] = min(vg);  vFloorAge(w, ia) = aa(ig) * dt;
            vFloorNeed(w, ia) = min(vn);  vFloor95(w, ia) = min(v9);
        end
    end
end

%% the comparison with the log at the gate's own length
matchCount = NaN;  matchOf = NaN;  matchMaxDiff = NaN;  matchLeftOut = NaN;  matchFirstDiff = NaN;
matchDiffT = zeros(0, 1);  diffStart = zeros(0, 1);  diffLength = zeros(0, 1);  diffLower = 0;  diffHigher = 0;
difAx = false(K, nAx);                                      % the axis readings that differ
if canCompare
    nR = min([K, double(spfLog.count), size(spfLog.ssRatio, 1)]);
    cmp = false(K, 1);  cmp(1:nR) = armed(1:nR);
    % from a hand-back the gate still tests the windows its probation opened, for SS_WINDOW_LENGTH - 1 epochs; the bank
    % does not have them, so those epochs are left out and counted
    afterBack = false(K, 1);
    kBack = find(~tested & endsNominal);
    for i = 1:numel(kBack)
        afterBack(kBack(i):min(K, kBack(i) + nCst - 2)) = true;
    end
    matchLeftOut = sum(cmp & afterBack);  cmp = cmp & ~afterBack;
    a = ratioCst(cmp, :);  a(~isfinite(a)) = 0;             % the gate logs 0 where no window was testable
    b = double(spfLog.ssRatio(cmp, :));
    dif = abs(a - b);
    same = all(dif <= 1e-6 * max(1, abs(b)), 2);
    matchCount = sum(same);  matchOf = numel(same);
    if ~isempty(dif), matchMaxDiff = max(dif(:)); end
    if any(~same)
        kc = find(cmp);  kd = kc(~same);
        matchFirstDiff = t(kd(1));  matchDiffT = t(kd);
        % where they part: the stretches of differing epochs, and on which side the replay reads
        first = [true; diff(kd) > 1];  last = [diff(kd) > 1; true];
        diffStart = t(kd(first));  diffLength = find(last) - find(first) + 1;
        tol = 1e-6 * max(1, abs(b(~same, :)));
        diffLower  = sum(any(a(~same, :) < b(~same, :) - tol, 2));
        diffHigher = sum(any(a(~same, :) > b(~same, :) + tol, 2));
        difAx(kc, :) = dif > 1e-6 * max(1, abs(b));
    end
end
% the gate that made the log, read from the log itself: |ssSep| / ssRatio = k_FA ssSig + B on every epoch and axis, so
% one slope and one intercept per axis give its k_FA and its B; and the windows it names, looked up in the bank
logKfa = NaN;  logBias = NaN(1, nAx);  sepOf = NaN;  sepCount = NaN;  sigCount = NaN;
difOf = NaN;  difNamed = NaN;  difFound = NaN;  difSig = NaN;
if haveSepLog
    asked = sepAsked & repmat(cmp, 1, nAx);
    sepOf = sum(asked(:));  sepCount = sum(sepFound(asked));  sigCount = sum(sigSame(asked));
    % the same on the readings that differ: there the log names a window, it is in the bank, and with the same sigma_SS.
    % The log names one wherever its ssSig is above zero, also on an epoch the replay could not read
    logNames = false(K, nAx);  logNames(1:nLs, :) = double(spfLog.ssSig(1:nLs, 1:nAx)) > 0;
    named = difAx & logNames;
    difOf = sum(difAx(:));  difNamed = sum(named(:));  difFound = sum(sepFound(named));  difSig = sum(sigSame(named));
    sxx = 0;  sxy = 0;  xm = NaN(1, nAx);  ym = NaN(1, nAx);
    for ia = 1:nAx
        x = double(spfLog.ssSig(1:nLs, ia));  r = double(spfLog.ssRatio(1:nLs, ia));  d = abs(double(spfLog.ssSep(1:nLs, ia)));
        use = cmp(1:nLs) & (x > 0) & (r > 0);
        if sum(use) >= 2
            x = x(use);  y = d(use) ./ r(use);
            xm(ia) = mean(x);  ym(ia) = mean(y);
            sxx = sxx + sum((x - xm(ia)).^2);  sxy = sxy + sum((x - xm(ia)) .* (y - ym(ia)));
        end
    end
    if sxx > 0
        logKfa = sxy / sxx;  logBias = ym - logKfa * xm;
    end
end

%% the spoofed run: from tOn to the first latch epoch, that epoch included; the epochs the spoof is on, and those after
firstAlarm = NaN(nW, nAx);  maxRatio = NaN(nW, nAx);  firstAlarmAfter = NaN(nW, nAx);  maxRatioAfter = NaN(nW, nAx);
alarmAge = NaN(nW, nAx);  alarmCount = NaN(nW, nAx);  ownTakes = NaN(nW, nAx, 2);  ownSigma = NaN(nW, nAx);  cpiTakes = NaN(nW, nAx, 2);
exactUntil = NaN;  endsOnLatch = false;  nOn = 0;  nAfter = 0;  tOn = NaN;  tOff = Inf;
if ~isempty(tWin)
    tOn = tWin(1);
    if numel(tWin) >= 2, tOff = tWin(2); end
    kOn = find(t >= tOn, 1);
    if ~isempty(kOn)
        kEnd = K;
        j = find(~tested(kOn:K) | latch(kOn:K), 1);
        if ~isempty(j)
            kEnd = kOn + j - 1;
            if latch(kEnd), endsOnLatch = true; else, kEnd = kEnd - 1; end
        end
        if kEnd >= kOn
            exactUntil = t(kEnd);
            span = false(K, 1);  span(kOn:kEnd) = true;  span = span & armed;
            spanOn = span & (t < tOff);  spanAfter = span & ~spanOn;
            nOn = sum(spanOn);  nAfter = sum(spanAfter);
            for w = 1:nW
                for ia = 1:nAx
                    x = ratio(:, w, ia);  x(~spanOn) = NaN;
                    kA = find(x > 1, 1);
                    if ~isempty(kA)
                        firstAlarm(w, ia) = t(kA);
                        % the anchor at that epoch: the oldest window that alarms, and the CPI's clean close
                        alarmAge(w, ia) = alAge(kA, w, ia) * dt;  alarmCount(w, ia) = alCount(kA, w, ia);
                        ownTakes(w, ia, :) = [alPos(kA, w, ia), alVel(kA, w, ia)];  ownSigma(w, ia) = alSig(kA, w, ia);
                        cpiTakes(w, ia, :) = [cpPos(kA, ia), cpVel(kA, ia)];
                    end
                    if any(isfinite(x)), maxRatio(w, ia) = max(x); end
                    x = ratio(:, w, ia);  x(~spanAfter) = NaN;
                    kA = find(x > 1, 1);
                    if ~isempty(kA), firstAlarmAfter(w, ia) = t(kA); end
                    if any(isfinite(x)), maxRatioAfter(w, ia) = max(x); end
                end
            end
        end
    end
end

%% printout
axName = 'NED';
fprintf('ssReplay: %d epochs at %.2f s, %d entered in NOMINAL, %d armed; window lengths', K, dt, sum(tested), sum(armed));
fprintf(' %d', windows);
fprintf(' epochs; B from the %s\n', biasSrc);
if any(counts ~= K)
    fprintf('   note: %d records, %d propTel and %d times: the first %d of each are read as the same epochs\n', counts(1), counts(2), counts(3), K);
end
if abs(kCst - sqrt(2) * erfcinv(pFaMinus / nCst)) > 1e-6
    fprintf('   note: K_FALSE_ALERT on the path (%.4f) is not the budget''s value at SS_WINDOW_LENGTH %d (%.4f): the lengths below use the budget of kujur_params\n', ...
        kCst, nCst, sqrt(2) * erfcinv(pFaMinus / nCst));
end
if canCompare
    fprintf('   the replay at the gate''s own length (%d epochs) against the log''s ssRatio: equal on %d of %d armed epochs, largest difference %.2g\n', ...
        nCst, matchCount, matchOf, matchMaxDiff);
    if matchLeftOut > 0
        fprintf('   %d armed epochs within %d epochs of a hand-back are left out of it: the gate still tests its probation''s windows there, the replay does not have them\n', ...
            matchLeftOut, nCst - 1);
    end
    if matchCount < matchOf
        fprintf('   WARNING: the replay and the log differ, first at %.1f s. The tables below are not the reading of the gate that made the log\n', matchFirstDiff);
        nShow = min(12, numel(diffStart));
        fprintf('      %d epochs differ, in %d stretches. The first start at', numel(matchDiffT), numel(diffStart));  fprintf(' %.1f', diffStart(1:nShow));
        fprintf(' s and last');  fprintf(' %d', diffLength(1:nShow));
        fprintf(' epochs. The replay reads lower on %d of them and higher on %d\n', diffLower, diffHigher);
        if haveSepLog && isfinite(logKfa) && (sepOf > 0)
            sameCst = (abs(logKfa - kCst) <= 1e-4) && all(abs(logBias - biasCst(axes)) <= 1e-3 | ~isfinite(logBias));
            fprintf('      that gate, by the log''s own ssSep, ssSig and ssRatio: k_FA %.4f, B', logKfa);  fprintf(' %.2f', round(logBias * 100) / 100 + 0);
            fprintf(' m. On the path: k_FA %.4f, B', kCst);  fprintf(' %.2f', biasCst(axes));
            if sameCst, fprintf(' m: the same\n'); else, fprintf(' m: NOT the same\n'); end
            if sepCount >= 0.9 * sepOf
                fprintf('      the windows the log names are in the replay on %d of %d readings: the log and the records are on the same epochs\n', sepCount, sepOf);
                sameCov = (sigCount >= 0.9 * sepCount);
                if ~sameCov
                    fprintf('      their sigma_SS agrees on %d only: the coast covariance on the path is not that gate''s (COAST_Q_DATASHEET, COAST_SIGMA_FLOOR_STATES and _VALUES)\n', sigCount);
                end
                if sameCst && sameCov
                    fprintf('      constants agree, and the covariance on most epochs. On the %d axis readings that differ the log names a window on %d:\n', difOf, difNamed);
                    if difNamed > difFound
                        fprintf('         %d are not in the bank: the gate tested a window the replay does not hold, its pool and the bank part there\n', difNamed - difFound);
                    end
                    if difFound > difSig
                        fprintf('         %d are in the bank with another sigma_SS: the coast covariance of those windows is not that gate''s,\n', difFound - difSig);
                        fprintf('            a sigma floor or a Q that binds on some epochs only, or the telemetry of those epochs\n');
                    end
                    if difSig > 0
                        fprintf('         %d are in the bank with the same sigma_SS: the replay reads higher from another window, one the gate did not hold or read otherwise\n', difSig);
                    end
                    if difOf > difNamed
                        fprintf('         on %d the log holds no window and the replay does\n', difOf - difNamed);
                    end
                else
                    fprintf('      put the CST_spfParam that gate ran with first on the path and run again\n');
                end
            else
                fprintf('      the windows the log names are in the replay on %d of %d readings only: the log and the records are not on the same epochs,\n', sepCount, sepOf);
                fprintf('      or the records are not that run''s. The epochs counted below come from the log\n');
            end
        else
            fprintf('            Either the constants on the path are not that gate''s, or the log and the records are not on the same epochs. The log holds\n');
            fprintf('            no ssSep and ssSig to tell which. The epochs counted below come from the log\n');
        end
    end
elseif ~isempty(spfLog)
    fprintf('   no comparison with the log: the longest length asked is shorter than the gate''s SS_WINDOW_LENGTH (%d)\n', nCst);
end
fprintf('--- what the clean stretch needs: %d armed epochs', sum(clean));
if ~isempty(tWin), fprintf(' before tOn = %.1f s', tOn); end
fprintf(' ---\n');
fprintf('  window         k_FA   |  B given [m]          |  B the stretch needs [m] |  its worst epoch [s]       |  median sigma_SS at the full length [m]\n');
fprintf('  [ep]    [s]           |%s\n', axisHeader(axName, axes));
for w = 1:nW
    fprintf('  %4d  %5.1f  %6.3f   |', windows(w), (windows(w) - 1) * dt, kFa(w));
    fprintf(' %6.2f', biasW(w, axes));       fprintf('   |');
    fprintf(' %7.2f', needB(w, axes));       fprintf('  |');
    fprintf(' %8.1f', needAt(w, :));         fprintf(' |');
    fprintf(' %7.3f', sigMed(windows(w) - 1, :));
    if any(belowNeed(w, :)), fprintf('   * B given below the need on %s', axName(axes(belowNeed(w, :)))); end
    fprintf('\n');
end
fprintf('   B the stretch needs is the largest value on this stretch, without margin: another stretch like it can need more\n');
if any(belowNeed(:))
    fprintf('   * with the B given that length alarms on the clean stretch itself: its drag floor with the B given and its first alarm in a spoofed run\n');
    fprintf('     are not the spoof''s. Give the needs of the clean twin, with the margin the host wants, as nominalBias\n');
end
fprintf('--- the slowest drag each length catches, for a drag along one axis that the filter follows without lag [m/s] ---\n');
fprintf('  window         |  with the B given       |  with the B given, sigma_SS at 95 %% |  with the B the stretch needs |  window age at which the first is reached [s]\n');
for w = 1:nW
    fprintf('  %4d  %5.1f   |', windows(w), (windows(w) - 1) * dt);
    fprintf(' %7.2f', vFloorGiven(w, :));    fprintf(' |');
    fprintf(' %9.2f', vFloor95(w, :));       fprintf('        |');
    fprintf(' %8.2f', vFloorNeed(w, :));     fprintf('    |');
    fprintf(' %7.1f', vFloorAge(w, :));
    if any(belowNeed(w, :)), fprintf('   *'); end
    fprintf('\n');
end
fprintf('   a lower bound: a nav that trails the drag and a drag between two axes need a faster one; the spoof block of a followed drag is the measurement\n');
if ~isempty(tWin)
    if isfinite(tOff), fprintf('--- the spoof, on from tOn = %.1f s to tOff = %.1f s ---\n', tOn, tOff);
    else, fprintf('--- the spoof, on from tOn = %.1f s to the end ---\n', tOn); end
    if isempty(spfLog)
        fprintf('   no log: every record is taken as the host''s own update; %d epochs read while on, %d from tOff on\n', nOn, nAfter);
    elseif ~isfinite(exactUntil)
        fprintf('   nothing read: at tOn the gate was in a hold, or the log ends before it\n');
    elseif endsOnLatch
        fprintf('   read up to %.1f s, the first latch of the logged run, that epoch included: %d armed epochs while on, %d from tOff on\n', exactUntil, nOn, nAfter);
    else
        fprintf('   read up to %.1f s, no latch in the logged run from tOn on: %d armed epochs while on, %d from tOff on\n', exactUntil, nOn, nAfter);
    end
    if nOn + nAfter > 0
        fprintf('  window         |  while on: first alarm with the B given, s after tOn |  largest ratio while on |  from tOff on: first alarm, s after tOff |  largest ratio from tOff on\n');
        for w = 1:nW
            fprintf('  %4d  %5.1f   |', windows(w), (windows(w) - 1) * dt);
            printAlarms(firstAlarm(w, :), tOn, nOn > 0, axName, axes);
            fprintf('                     |');
            fprintf(' %7.2f', maxRatio(w, :));   fprintf(' |');
            printAlarms(firstAlarmAfter(w, :), tOff, nAfter > 0, axName, axes);
            fprintf('         |');
            fprintf(' %7.2f', maxRatioAfter(w, :));
            if any(belowNeed(w, :)), fprintf('   *'); end
            fprintf('\n');
        end
        fprintf('   an alarm from tOff on is the return of the true ranges after a spoof the nav followed, not the spoof caught\n');
    end
    if any(isfinite(firstAlarm(:)))
        fprintf('--- the anchor at the first alarm while on: what a fall-back takes out of the nav on the alarming axis, position and velocity ---\n');
        fprintf('  window         |  alarm            |  on the oldest window that alarms: its age, its separation, its coast sigma, windows over  |  on the CPI''s clean close, %.1f s back  |  left in the hold by the second\n', nCpi * dt);
        for w = 1:nW
            for ia = 1:nAx
                if isfinite(firstAlarm(w, ia))
                    fprintf('  %4d  %5.1f   |  %s at %8.1f s  |  %5.1f s   %+8.2f m  %+7.3f m/s   sigma %6.2f m   %3d                                 |  %+8.2f m  %+7.3f m/s          |  %+8.2f m  %+7.3f m/s', ...
                        windows(w), (windows(w) - 1) * dt, axName(axes(ia)), firstAlarm(w, ia), alarmAge(w, ia), ownTakes(w, ia, 1), ownTakes(w, ia, 2), ...
                        ownSigma(w, ia), alarmCount(w, ia), cpiTakes(w, ia, 1), cpiTakes(w, ia, 2), ...
                        ownTakes(w, ia, 1) - cpiTakes(w, ia, 1), ownTakes(w, ia, 2) - cpiTakes(w, ia, 2));
                    if ~isfinite(alarmAge(w, ia))
                        fprintf('   * no window the gate may take: all opened before the arming or the hand-back');
                    elseif alarmAge(w, ia) <= nCpi * dt
                        fprintf('   * no older than the anchor''s: the gate keeps the anchor');
                    end
                    fprintf('\n');
                end
            end
        end
        fprintf('   the separation is the nav minus the INS-only coast from the window''s open: a fall-back on that coast takes it out of the nav, on every\n');
        fprintf('   state. The gate falls back on the CPI''s clean close, and what the older window holds beyond it stays in the hold, the velocity for its\n');
        fprintf('   length. With SS_ANCHOR_OWN it falls back on the first instead, when that window is older than the anchor''s and the CPI does not alarm on\n');
        fprintf('   that epoch; the windows read here are those opened in armed NOMINAL from the arming or the hand-back epoch on\n');
    end
end

res = struct('t', t, 'windows', windows, 'kFa', kFa, 'dt', dt, 'axes', axes, 'tested', tested, 'armed', armed, 'clean', clean, ...
    'latch', latch, 'bias', biasW, 'need', need, 'ratio', ratio, 'sigAge', sigAge, 'needB', needB, 'needAt', needAt, ...
    'belowNeed', belowNeed, 'sigMed', sigMed, 'sig95', sig95, 'vFloorGiven', vFloorGiven, 'vFloorNeed', vFloorNeed, ...
    'vFloor95', vFloor95, 'vFloorAge', vFloorAge, 'matchCount', matchCount, 'matchOf', matchOf, 'matchMaxDiff', matchMaxDiff, ...
    'matchLeftOut', matchLeftOut, 'matchFirstDiff', matchFirstDiff, 'matchDiffT', matchDiffT, 'diffStart', diffStart, ...
    'diffLength', diffLength, 'diffLower', diffLower, 'diffHigher', diffHigher, 'logKfa', logKfa, 'logBias', logBias, 'sepCount', sepCount, ...
    'sepOf', sepOf, 'sigCount', sigCount, 'difOf', difOf, 'difNamed', difNamed, 'difFound', difFound, 'difSig', difSig, ...
    'window', tWin, 'exactUntil', exactUntil, ...
    'firstAlarm', firstAlarm, 'maxRatio', maxRatio, 'firstAlarmAfter', firstAlarmAfter, 'maxRatioAfter', maxRatioAfter, ...
    'alarmAge', alarmAge, 'alarmCount', alarmCount, 'ownTakes', ownTakes, 'ownSigma', ownSigma, 'cpiTakes', cpiTakes);
end

function [s, ok] = epochOf(log, k, names)
% the element of a struct array or of a cell for epoch k; ok when it is one struct holding the fields read. A cell is
% not concatenated: that drops its empty cells, which shifts every later epoch, and refuses records whose fields differ
if iscell(log), s = log{k}; else, s = log(k); end
ok = isstruct(s) && isscalar(s);
for i = 1:numel(names)
    ok = ok && isfield(s, names{i});
end
end

function printAlarms(tAlarm, tRef, wasRead, axName, axes)
% the first alarm per axis in seconds after tRef: none where the part was read without one, a dash where it was not read
for ia = 1:numel(axes)
    if isfinite(tAlarm(ia)), fprintf(' %s %7.1f', axName(axes(ia)), tAlarm(ia) - tRef);
    elseif wasRead, fprintf(' %s    none', axName(axes(ia)));
    else, fprintf(' %s       -', axName(axes(ia))); end
end
end

function [s] = axisHeader(axName, axes)
% the axis letters over the four blocks of columns of the clean table, in the widths the rows are printed with
s = '';
widths = [7 8 9 8];
seps = {'   |', '  |', ' |', ''};
for b = 1:4
    for ia = 1:numel(axes)
        s = [s sprintf('%*s', widths(b), axName(axes(ia)))]; %#ok<AGROW>
    end
    s = [s seps{b}]; %#ok<AGROW>
end
end
