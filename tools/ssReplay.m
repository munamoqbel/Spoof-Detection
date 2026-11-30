function [res] = ssReplay(spfMeasLog, propTelLog, tKf, spfLog, windows, nominalBias, tWin)
%SSREPLAY  The SS test replayed on the saved records at several window lengths: the bias allowance a clean stretch
%   needs at each length, and the drag each length would catch.
%   res = ssReplay(spfMeasLog, propTelLog, tKf, spfLog)    windows of 10, 20, 40, 80 and 120 epochs, B from the
%                                                          CST_spfParam on the path (the host's values)
%   res = ssReplay(..., spfLog, windows)                   the window lengths in epochs, counted as WINDOW_LENGTH is
%   res = ssReplay(..., windows, nominalBias)              B per NED position state (m): one row for every length, or
%                                                          one row per window length in the order of windows (the
%                                                          needB of the clean twin, with the margin the host wants)
%   res = ssReplay(..., nominalBias, tWin)                 a spoofed run: tWin [tOn tOff] in s on tKf; the clean part is
%                                                          then the armed epochs before tOn, and the epochs from tOn
%                                                          to the first latch of the logged run are read apart
%   spfMeasLog: the per-epoch spfMeas records (struct array or cell; priorState, postState and postCov are read).
%   propTelLog: the propTel the gate received on the same epochs (struct array or cell; accumPhi, accumQ). tKf: their
%   times (s). spfLog: the gate log of the run, [] for none.
%
%   What is replayed. In NOMINAL the gate opens a window on every alarm-free epoch. The window's coast is that epoch's
%   solution propagated INS-only: its separation d from the aided solution is the sum of the filter's increments since
%   (E28), its covariance P_C the P+ of the opening epoch, as the gate reads it (SPF_coastStartCov), propagated with the
%   gate's Phi and Q (SPF_coastPropTel, E31). Every epoch each open window is tested on each monitored axis: |d| against
%   k_FA sigma_SS + B, sigma_SS^2 = P_C - P+ (Eq. 49, 50). A window of N epochs is tested N - 1 times, after 1 to N - 1
%   increments. The replay keeps one bank of the longest length asked and reads every length from it: a gate with
%   window length N would have tested the windows of 1 to N - 1 increments, with the k_FA its length gives,
%   norminv(1 - P_FA- / nAxes / N / 2) (designConstants; the SS false-alert allocation of kujur_params shared over the
%   N tests of a window). Nothing else of the gate is replayed: no CPI, no latch, no anchor.
%   Epochs. With a log the bank runs on the epochs the gate was in NOMINAL, armed or in its warm-up (the pool runs in
%   shadow there), and is emptied where it was not (a latch closes the windows) and on a shadow alarm of the warm-up;
%   what is printed counts the armed NOMINAL epochs only. Without a log every epoch counts. A record or a propTel
%   that is not finite empties the bank.
%   The clean stretch. need = max over the windows tested of |d| - k_FA sigma_SS: the allowance that epoch needs for
%   the test of that length to stay silent. needB, its largest value over the clean epochs, never below zero, is the
%   B that length needs on this stretch (the host's rule for B: the largest separation a clean run produced). The gate
%   log's ssSep and ssSig hold the window with the largest margin at the B of the run only, so the same read from the
%   log is a lower bound of this one. sigma_SS by the number of increments, median over the clean epochs, is printed
%   at the full length.
%   The drag. A drag of v m/s that the filter follows without lag separates the aided solution from a window's coast by
%   v a dt after a increments, so a length catches it once v a dt > k_FA sigma_SS(a) + B at an age it tests: the
%   slowest drag caught is the least (k_FA sigma_SS(a) + B) / (a dt) over a = 1 to N - 1, on the median sigma_SS, printed
%   with the B given and with the B the stretch needs. A filter that lags the drag separates later: the figure is the
%   floor of the test, not a latch time.
%   The spoofed run (tWin). From tOn to the last epoch before the logged run's first latch (the records are the host's
%   own updates only that far: after a latch the host was on the gate's coast), per window length: the first epoch the
%   test would have alarmed with the B given, and the largest ratio |d| / (k_FA sigma_SS + B).
%   With a log, the replay at the gate's own WINDOW_LENGTH with the K_FALSE_ALERT and NOMINAL_BIAS on the path is set
%   against the log's ssRatio on the armed epochs: equal when the log was made by this gate on these records with the
%   constants on the path.
%   MATLAB desktop tool, not codegen. Runs under Octave with tools/octave_shim. The cost grows with the longest
%   length: one 22 x 22 covariance per open window and epoch.
%
%   Result: t, windows, kFa [1 x nW], dt, axes, nominal, armed, clean [K x 1], bias [nW x 3] (the B used per length),
%   need and ratio [K x nW x nAxes] (NaN where no window was testable), sigAge [K x A x nAxes] (sigma_SS by number of
%   increments, single, NaN where none), needB [nW x 3] (per NED position state, as nominalBias), needAt [nW x nAxes]
%   (s), sigMed and sig95 [A x nAxes], vFloorGiven and vFloorNeed [nW x nAxes] (m/s), vFloorAge [nW x nAxes] (the window
%   age in s at which vFloorGiven is reached), matchCount, matchOf, matchMaxDiff (the comparison with the log; NaN
%   without one), and with tWin: window, exactUntil (s), firstAlarm [nW x nAxes] (s, NaN for none), maxRatio
%   [nW x nAxes].

if iscell(spfMeasLog), spfMeasLog = [spfMeasLog{:}]; end
if iscell(propTelLog), propTelLog = [propTelLog{:}]; end
if nargin < 4, spfLog = []; end
if nargin < 5 || isempty(windows), windows = [10 20 40 80 120]; end
axes = double(CST_spfParam.MONITORED_AXES(:))';
nAx = numel(axes);
biasCst = double(CST_spfParam.NOMINAL_BIAS(:))';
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
K = min([numel(spfMeasLog), numel(propTelLog), numel(tKf)]);
if K < 2, error('ssReplay: at least two epochs of records, propTel and times'); end
t = double(tKf(:));  t = t(1:K);
dt = median(diff(t));

%% the thresholds per length (designConstants: the SS allocation shared over the axes and the N tests of a window)
prm = kujur_params();
pFaMinus = prm.P_FA_minus / nAx;
kFa = sqrt(2) * erfcinv(pFaMinus ./ windows);               % norminv(1 - (pFaMinus / N) / 2)
nCst = double(CST_spfParam.WINDOW_LENGTH);
kCst = double(CST_spfParam.K_FALSE_ALERT);

%% the epochs the bank runs on, and the ones counted
nominal = true(K, 1);  armed = true(K, 1);  shadowAlarm = false(K, 1);
if ~isempty(spfLog)
    nL = min([K, double(spfLog.count), numel(spfLog.mode)]);
    nominal(:) = false;  armed(:) = false;
    nominal(1:nL) = double(spfLog.mode(1:nL)) == 1;
    armed(1:nL)   = logical(spfLog.armed(1:nL)) & nominal(1:nL);
    shadowAlarm(1:nL) = nominal(1:nL) & ~armed(1:nL) & (any(spfLog.ssRatio(1:nL, :) > 1, 2) | any(spfLog.cpiRatio(1:nL, :) > 1, 2));
end

%% the bank, indexed by the number of increments a window has taken
n = numel(spfMeasLog(1).postState);
A = max(windows) - 1;
sep = zeros(n, A);  cov = zeros(n, n, A);  valid = false(1, A);
havePrev = false;  covPrev = zeros(n);
need = NaN(K, nW, nAx);  ratio = NaN(K, nW, nAx);  ratioCst = NaN(K, nAx);
sigAge = NaN(K, A, nAx, 'single');
canCompare = ~isempty(spfLog) && (nCst - 1 <= A) && (nCst >= 2);
for k = 1:K
    s = spfMeasLog(k);
    good = nominal(k) && all(isfinite(s.postState(:))) && all(isfinite(s.priorState(:))) && all(isfinite(s.postCov(:))) ...
        && all(isfinite(propTelLog(k).accumPhi(:))) && all(isfinite(propTelLog(k).accumQ(:)));
    if ~good
        valid(:) = false;  havePrev = false;
        continue
    end
    p = SPF_coastPropTel(propTelLog(k));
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
            end
        end
        if canCompare
            j = 1:(nCst - 1);  j = j(ok(j));
            if ~isempty(j), ratioCst(k, ia) = max(dAbs(j) ./ (kCst * sg(j) + biasCst(ax))); end
        end
    end
    if shadowAlarm(k)                                       % the warm-up closes its windows on a shadow alarm and opens none
        valid(:) = false;  havePrev = false;
    else
        covPrev = postCov;  havePrev = true;
    end
end

%% the clean stretch: the B each length needs, sigma_SS by age, the slowest drag caught
clean = armed;
if ~isempty(tWin), clean = clean & (t < tWin(1)); end
needB = zeros(nW, 3);  needAt = NaN(nW, nAx);
for w = 1:nW
    for ia = 1:nAx
        x = need(:, w, ia);  x(~clean) = NaN;
        [mx, im] = max(x);
        if isfinite(mx)
            needB(w, axes(ia)) = max(mx, 0);  needAt(w, ia) = t(im);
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
vFloorGiven = NaN(nW, nAx);  vFloorNeed = NaN(nW, nAx);  vFloorAge = NaN(nW, nAx);
for w = 1:nW
    a = (1:(windows(w) - 1))';
    for ia = 1:nAx
        ax = axes(ia);
        sm = sigMed(a, ia);  okA = isfinite(sm);
        if any(okA)
            vg = (kFa(w) * sm(okA) + biasW(w, ax)) ./ (a(okA) * dt);
            vn = (kFa(w) * sm(okA) + needB(w, ax)) ./ (a(okA) * dt);
            aa = a(okA);
            [vFloorGiven(w, ia), ig] = min(vg);  vFloorAge(w, ia) = aa(ig) * dt;
            vFloorNeed(w, ia) = min(vn);
        end
    end
end

%% the comparison with the log at the gate's own length
matchCount = NaN;  matchOf = NaN;  matchMaxDiff = NaN;
if canCompare
    nL = min([K, double(spfLog.count), size(spfLog.ssRatio, 1)]);
    cmp = false(K, 1);  cmp(1:nL) = armed(1:nL);
    a = ratioCst(cmp, :);  a(~isfinite(a)) = 0;             % the gate logs 0 where no window was testable
    b = double(spfLog.ssRatio(cmp, :));
    dif = abs(a - b);
    same = all(dif <= 1e-6 * max(1, abs(b)), 2);
    matchCount = sum(same);  matchOf = numel(same);
    if ~isempty(dif), matchMaxDiff = max(dif(:)); end
end

%% the spoofed run: from tOn to the last epoch before the first latch
firstAlarm = NaN(nW, nAx);  maxRatio = NaN(nW, nAx);  exactUntil = NaN;
if ~isempty(tWin)
    kOn = find(t >= tWin(1), 1);
    if ~isempty(kOn)
        kEnd = K;
        kOff = find(~nominal(kOn:end), 1);
        if ~isempty(kOff), kEnd = kOn + kOff - 2; end
        if kEnd >= kOn
            exactUntil = t(kEnd);
            span = false(K, 1);  span(kOn:kEnd) = true;  span = span & armed;
            for w = 1:nW
                for ia = 1:nAx
                    x = ratio(:, w, ia);  x(~span) = NaN;
                    kA = find(x > 1, 1);
                    if ~isempty(kA), firstAlarm(w, ia) = t(kA); end
                    if any(isfinite(x)), maxRatio(w, ia) = max(x); end
                end
            end
        end
    end
end

%% printout
axName = 'NED';
fprintf('ssReplay: %d epochs at %.2f s, %d in NOMINAL, %d armed; window lengths', K, dt, sum(nominal), sum(armed));
fprintf(' %d', windows);
fprintf(' epochs; B from the %s\n', biasSrc);
if abs(kCst - sqrt(2) * erfcinv(pFaMinus / nCst)) > 1e-6
    fprintf('   note: K_FALSE_ALERT on the path (%.4f) is not the budget''s value at WINDOW_LENGTH %d (%.4f): the lengths below use the budget of kujur_params\n', ...
        kCst, nCst, sqrt(2) * erfcinv(pFaMinus / nCst));
end
if canCompare
    fprintf('   the replay at the gate''s own length (%d epochs) against the log''s ssRatio: equal on %d of %d armed epochs, largest difference %.2g\n', ...
        nCst, matchCount, matchOf, matchMaxDiff);
elseif ~isempty(spfLog)
    fprintf('   no comparison with the log: the longest length asked is shorter than the gate''s WINDOW_LENGTH (%d)\n', nCst);
end
fprintf('--- what the clean stretch needs: %d armed NOMINAL epochs', sum(clean));
if ~isempty(tWin), fprintf(' before tOn = %.1f s', tWin(1)); end
fprintf(' ---\n');
fprintf('  window         k_FA   |  B given [m]          |  B the stretch needs [m] |  its worst epoch [s]       |  sigma_SS at the full length [m]\n');
fprintf('  [ep]    [s]           |%s\n', axisHeader(axName, axes));
for w = 1:nW
    fprintf('  %4d  %5.1f  %6.3f   |', windows(w), (windows(w) - 1) * dt, kFa(w));
    fprintf(' %6.2f', biasW(w, axes));       fprintf('   |');
    fprintf(' %7.2f', needB(w, axes));       fprintf('  |');
    fprintf(' %8.1f', needAt(w, :));         fprintf(' |');
    fprintf(' %7.3f', sigMed(windows(w) - 1, :));  fprintf('\n');
end
fprintf('--- the slowest drag each length catches, for a drag the filter follows without lag [m/s] ---\n');
fprintf('  window         |  with the B given       |  with the B the stretch needs |  window age at which the B given is passed [s]\n');
for w = 1:nW
    fprintf('  %4d  %5.1f   |', windows(w), (windows(w) - 1) * dt);
    fprintf(' %7.2f', vFloorGiven(w, :));    fprintf(' |');
    fprintf(' %8.2f', vFloorNeed(w, :));     fprintf('    |');
    fprintf(' %7.1f', vFloorAge(w, :));      fprintf('\n');
end
if ~isempty(tWin)
    fprintf('--- the spoof, tOn = %.1f s: the records are the host''s own updates up to %.1f s ---\n', tWin(1), exactUntil);
    fprintf('  window         |  first alarm with the B given, s after tOn |  largest ratio |d| / (k_FA sigma_SS + B)\n');
    for w = 1:nW
        fprintf('  %4d  %5.1f   |', windows(w), (windows(w) - 1) * dt);
        for ia = 1:nAx
            if isfinite(firstAlarm(w, ia)), fprintf(' %s %7.1f', axName(axes(ia)), firstAlarm(w, ia) - tWin(1));
            else, fprintf(' %s    none', axName(axes(ia))); end
        end
        fprintf('          |');
        fprintf(' %7.2f', maxRatio(w, :));   fprintf('\n');
    end
end

res = struct('t', t, 'windows', windows, 'kFa', kFa, 'dt', dt, 'axes', axes, 'nominal', nominal, 'armed', armed, 'clean', clean, ...
    'bias', biasW, 'need', need, 'ratio', ratio, 'sigAge', sigAge, 'needB', needB, 'needAt', needAt, 'sigMed', sigMed, ...
    'sig95', sig95, 'vFloorGiven', vFloorGiven, 'vFloorNeed', vFloorNeed, 'vFloorAge', vFloorAge, 'matchCount', matchCount, ...
    'matchOf', matchOf, 'matchMaxDiff', matchMaxDiff, 'window', tWin, 'exactUntil', exactUntil, 'firstAlarm', firstAlarm, ...
    'maxRatio', maxRatio);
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
