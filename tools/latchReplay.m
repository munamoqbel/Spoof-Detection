function [res] = latchReplay(spfMeasLog, propTelLog, tKf, spfLog, kStart, tCarry)
%LATCHREPLAY  A latch of a run read again from its saved records: the coast the gate falls back on there.
%   res = latchReplay(spfMeasLog, propTelLog, tKf)                  the gate replayed from the first record to its first latch
%   res = latchReplay(spfMeasLog, propTelLog, tKf, spfLog)          with the gate log of the run the records come from: the
%                                                                   latch read is that run's first, and the replay stops on
%                                                                   it at the latest
%   res = latchReplay(spfMeasLog, propTelLog, tKf, spfLog, kStart)  the replayed gate started on record kStart, not the first;
%                                                                   the latch read is then the logged run's first from there on
%   res = latchReplay(..., spfLog, kStart, tCarry)                  the difference of the two coasts carried on to the times
%                                                                   tCarry (s, on tKf, after the latch); kStart may be []
%   spfMeasLog: the per-epoch spfMeas records as the gate received them (struct array or cell). propTelLog: the propTel
%   of the same epochs (struct array or cell). tKf: their times (s). The three, and the log, are read as the same epochs
%   from the first on, as ssReplay reads them. spfLog may be [] for none. On the path: the gate's files with the
%   CST_spfParam to try, the host's own with the switch asked.
%
%   What is replayed. SPF_protectedNav itself, from a fresh state, fed the records one by one; an empty record, or one
%   with a value that is not finite, starts the gate again on the next good one, as SPF_gate does. Up to a latch the
%   gate hands the host no correction and takes no update from it, so the records of a run up to that run's latch are
%   what a gate with other switches would have been fed too. Beyond the run's own latch the records are those of a
%   host in a hold, so the replay stops on its first latch, and with spfLog on the logged latch if it has not latched
%   by then. The switches that choose the coast of a latch, CST_spfParam.SS_ANCHOR_OWN and CPI_ANCHOR_BEFORE, act on
%   the latch epoch alone: the records of a run made with one setting replay the latch of the other. A gate with
%   other constants that latches before the run's own did is replayed as well, to its own latch; one that would latch
%   later is not, and the printout says so.
%   The replay starts the gate on the first record. A run whose gate started later, or was started again on the way,
%   an alignment or a re-initialisation, may then arm on another record than the replay does; the printout says since
%   which record each was armed and whether the margins of the replay at the latch are the logged ones. Where the
%   replay does not latch on the logged record, start it later with kStart, some minutes before the logged latch.
%   A later latch of the run is read the same way, kStart after the hand-back before it.
%   What is printed, in sections of short lines and tables: THE REPLAY, THE LATCH, DID THE CPI'S ALARM CREEP UP?,
%   THE COAST THE GATE TOOK, EPOCHS MARKED BEFORE THE LATCH, WHAT EACH COAST TAKES OUT OF THE SOLUTION and HOW TO READ
%   THE TABLE.
%   What they hold. The latch of the replay: its record and time, which detector alarmed and on which axis, and the
%   coast the gate fell back on. With the CPI alarming, the read the choice between the anchor and the older coast is
%   made on (CST_spfParam.CPI_ANCHOR_BEFORE): per axis, how many of the epochs of the anchor's own window, the CPI's
%   last clean close, had the reading beyond the allowance on one side, the mean size of the reading over the earlier
%   half of them and over the later half, and the mark that follows, crept with all but one epoch at most and the
%   later above the earlier; the older coast is taken where the CPI alarms on an axis marked so. Where the replay was
%   armed on the epoch before its latch only, the anchor is the one seeded at the arming, no window behind it, and
%   the printout says so. And over the epochs of the replay from its arming to the latch, on how many the anchor
%   carried the mark on each axis: with the switch on, a jump of the GNSS on the epoch after one of them, alarming on
%   that axis, is sent back to the older coast as a drag is, where the separation holds a window of that age. The
%   count runs to the latch, so the last epochs of a spoof that was on before its alarm are in it, a drag's creep
%   among them: the clean part of a record ends where its scenario starts. These are the gate's own readings, the
%   clocks carried as the gate carries them.
%   Then a table read from the records alone, at the logged latch when a log is given
%   and at the replay's otherwise: what a fall-back on each of the two coasts of a latch by the CPI takes out of the
%   solution on the monitored position states and their velocity states. The anchor, the coast of the CPI's last clean
%   close, WINDOW_LENGTH increments back; and the coast that started before the alarming window, 2 * WINDOW_LENGTH - 1
%   increments back. Each is the separation of the solution from the INS-only coast of that start: the filter's
%   increments since, carried by the gate's Phi (E28), in the sign of the filter's states. A third row gives their
%   difference: what the filter took in between the two starts, carried to the latch. The anchor keeps it and the
%   older coast leaves it out of the hold, where its velocity part goes on growing, by the hold's length; the states
%   the table does not print, attitude and biases, act on a coast as well and are in res. The rows are the filter's own
%   solution. A navigation output that is fed from the filter's state over several epochs trails that solution, so the
%   output's error from the truth at the latch is the smaller and is not what the rows are set against; and on a host
%   whose output moves by the negative of a state increment the signs are the reverse of the nav's error.
%   With tCarry the difference is carried on from the latch to each time asked by the logged Phi of the epochs in
%   between, every state acting, attitude and biases with position and velocity: where the anchor's coast stands from
%   the older coast at that time, were both left to coast from the latch, in the sign of the filter's states. It is
%   what a hold on the one coast ends further off than a hold on the other, to the first order: for a drag, what the
%   older coast spares the hold; for a step, where both coasts start before it, what the older coast costs the hold
%   in the filter's last corrections. On a host whose output moves by the negative of a state increment the row reads
%   as the older coast's nav minus the anchor coast's nav.
%   res: latched, k and t (the record and time of the replay's first latch, NaN without), ssAlarm, cpiAlarm,
%   alarmPerAxis, cpiAlarmPerAxis, coast ('return', 'own', 'before', 'anchor', 'none'), anchorEpoch (the gate's stamp),
%   crept [1 x axes] (the mark the anchor carried at the latch), creepCount, creepEarly and creepLate [1 x axes] (the
%   read of the anchor's window behind the mark, NaN where the anchor is a seed), armedEpochs (the epochs of the
%   replay from its arming to the latch, the arming's own and the latch's left out) and markedEpochs [1 x axes] (those
%   on which the anchor carried the mark), correction [n x 1] (the gate's), armedSince (the record the replay was
%   armed from at its latch),
%   logLatch and logArmedSince
%   (the same of the logged run, NaN without a log or without a logged latch from kStart on), sameMargins (the
%   replay's margins at the latch are the logged ones), kRead (the record the table is read at), kAnchor and kBefore
%   (the records the two coasts start on), takesAnchor and takesBefore [n x 1] (NaN where the records do not give it),
%   anchorKeeps [n x 1] (takesBefore minus takesAnchor, every state), tCarry as given, kCarry (the record each time
%   falls on, NaN where nothing was carried) and carried [n x numel(tCarry)] (anchorKeeps carried to those records).
if nargin < 4, spfLog = []; end
if nargin < 5 || isempty(kStart), kStart = 1; end
if nargin < 6, tCarry = []; end
tCarry = double(tCarry(:))';
nCpi = double(CST_spfParam.WINDOW_LENGTH);  nBack = 2 * nCpi - 1;
axes = double(CST_spfParam.MONITORED_AXES(:))';
vels = double(CST_spfParam.COAST_VEL_STATES(:))';
K = min([numel(spfMeasLog), numel(propTelLog), numel(tKf)]);
if kStart < 1 || kStart > K
    error('latchReplay:start', 'the start record %d is outside the %d records', kStart, K);
end
need = {'innovation', 'innovationCov', 'obsMatrix', 'measNoiseCov', 'numMeas', 'numMeasClamped', 'priorState', 'postState', 'postCov'};
n = 0;
for k = kStart:K                                             % the first record that holds an spfMeas gives the state count
    r = recAt(spfMeasLog, k);
    if isstruct(r) && ~isempty(r)
        for i = 1:numel(need)
            if ~isfield(r, need{i})
                error('latchReplay:records', 'the records lack the field %s: latchReplay reads the spfMeas as the gate received it', need{i});
            end
        end
        n = numel(r.postState);
        break
    end
end
if n == 0
    error('latchReplay:records', 'no record from %d on holds an spfMeas', kStart);
end

% the logged run's first latch from the start record on, and the record it was armed from there
logLatch = NaN;  logArmedSince = NaN;
if ~isempty(spfLog) && isfield(spfLog, 'evLatch') && ~isempty(spfLog.evLatch)
    later = double(spfLog.evLatch(double(spfLog.evLatch) >= kStart));
    if ~isempty(later)
        logLatch = later(1);
        if isfield(spfLog, 'armed')
            off = find(~logical(spfLog.armed(1:logLatch)), 1, 'last');
            if isempty(off), logArmedSince = 1; else, logArmedSince = off + 1; end
        end
    end
end
kStop = K;
if isfinite(logLatch), kStop = min(K, logLatch); end

% the gate over the records
sys = STRUCT_SPF.zeroSys;  started = false;  armedSince = NaN;
latched = false;  kL = NaN;  tel = [];  telPrev = [];
markAt = false(K, numel(axes));  armedAt = false(K, 1);       % the mark the anchor carried after each epoch from the arming to the latch
for k = kStart:kStop
    r = recAt(spfMeasLog, k);  pt = recAt(propTelLog, k);
    if ~recordUsable(r, pt)
        started = false;  armedSince = NaN;  tel = [];
        markAt(:) = false;  armedAt(:) = false;               % the gate starts again: the count with it
        continue
    end
    if ~started
        sys = STRUCT_SPF.zeroSys;  sys.coastCov = r.postCov;  started = true;
    end
    telPrev = tel;
    [sys, tel] = SPF_protectedNav(sys, r, pt, k);
    armedNow = false;
    if tel.info.armed
        if ~isfinite(armedSince), armedSince = k;  armedNow = true; end
    else
        armedSince = NaN;
        markAt(:) = false;  armedAt(:) = false;               % back in the warm-up: the count starts again with the arming
    end
    if tel.info.eventLatched
        latched = true;  kL = k;
        break
    end
    if tel.info.armed && ~armedNow && (double(tel.info.mode) == double(CST_spfMode.NOMINAL)) && isfield(tel.info, 'anchorCrept')
        armedAt(k) = true;  markAt(k, :) = logical(tel.info.anchorCrept(1:numel(axes)));   % the arming epoch itself seeds the anchor: left out
    end
end

res = struct('latched', latched, 'k', kL, 't', NaN, 'ssAlarm', false, 'cpiAlarm', false, 'alarmPerAxis', false(1, numel(axes)), ...
    'cpiAlarmPerAxis', false(1, numel(axes)), 'crept', false(1, numel(axes)), 'creepCount', NaN(1, numel(axes)), ...
    'creepEarly', NaN(1, numel(axes)), 'creepLate', NaN(1, numel(axes)), 'armedEpochs', sum(armedAt), 'markedEpochs', sum(markAt, 1), ...
    'coast', 'none', 'anchorEpoch', NaN, 'correction', NaN(n, 1), 'armedSince', armedSince, 'logLatch', logLatch, ...
    'logArmedSince', logArmedSince, 'sameMargins', false, 'kRead', NaN, 'kAnchor', NaN, 'kBefore', NaN, ...
    'takesAnchor', NaN(n, 1), 'takesBefore', NaN(n, 1), 'anchorKeeps', NaN(n, 1), ...
    'tCarry', tCarry, 'kCarry', NaN(1, numel(tCarry)), 'carried', NaN(n, numel(tCarry)));
% the printout: short sections, one fact a line, the numbers of the axes in tables
names = cell(1, numel(axes));
for a = 1:numel(axes), names{a} = axisName(a); end
switchOn = double(CST_spfParam.CPI_ANCHOR_BEFORE) > 0;
fprintf('\nlatchReplay\n');
headLine('THE REPLAY', '');
factLine('records', sprintf('%d to %d', kStart, kStop));
factLine('windows', sprintf('CPI %d epochs, separation %d epochs', nCpi, double(CST_spfParam.SS_WINDOW_LENGTH)));
factLine('switches', sprintf('SS_ANCHOR_OWN %d, CPI_ANCHOR_BEFORE %d', double(CST_spfParam.SS_ANCHOR_OWN), double(CST_spfParam.CPI_ANCHOR_BEFORE)));
sameLatch = latched && isfinite(logLatch) && (kL == logLatch);
headLine('THE LATCH', '');
if latched
    info = tel.info;
    res.t = tKf(kL);  res.ssAlarm = logical(info.ssAlarm);  res.cpiAlarm = logical(info.cpiAlarm);
    res.alarmPerAxis = logical(info.alarmPerAxis(:))';
    res.anchorEpoch = double(info.eventAnchorEpoch);  res.correction = tel.nav.correction;
    coastKey = 'started';
    if info.eventReturn
        res.coast = 'return';  coastName = 'the long INS coast: a return';
    elseif info.eventOwnAnchor
        res.coast = 'own';     coastName = 'the alarming separation window''s own coast';
    elseif isfield(info, 'eventAnchorBefore') && info.eventAnchorBefore
        res.coast = 'before';  coastName = 'the older coast, from before the CPI''s alarming window';
    elseif info.anchorMissing
        res.coast = 'none';    coastName = 'none: no usable anchor, the solution frozen as it stood';
    else
        res.coast = 'anchor';  coastName = 'the anchor, the CPI''s last clean close';  coastKey = 'clean close';
    end
    if sameLatch && isfield(spfLog, 'ssRatio') && isfield(spfLog, 'cpiRatio')
        res.sameMargins = max(abs([double(spfLog.ssRatio(kL, :)) - double(info.ssRatio(:))', double(spfLog.cpiRatio(kL, :)) - double(info.cpiRatio(:))'])) < 1e-6;
    end
    factLine('record', sprintf('%d, at %.2f s', kL, res.t));
    factLine('armed since', sprintf('record %d', armedSince));
    factLine('alarmed', whoAlarmed(res.cpiAlarm, res.ssAlarm));
    if sameLatch
        factLine('logged run', sprintf('the same record; armed since record %d; the same margins: %s', logArmedSince, yesNo(res.sameMargins)));
    elseif isfinite(logLatch)
        factLine('logged run', sprintf('latched later, on record %d, %.2f s; armed since record %d', logLatch, tAt(tKf, logLatch), logArmedSince));
        factLine(' ', sprintf('its gate did not start on record %d, or was started again on the way:', kStart));
        factLine(' ', 'give the record to start the replay on as the fifth argument');
    end
    axisHead(names);
    axisRow('separation margin', numCells(info.ssRatio, '%.2f', numel(axes)), 'alarm above 1');
    axisRow('CPI margin', numCells(info.cpiRatio, '%.2f', numel(axes)), 'alarm above 1');
    axisRow('alarmed on', flagCells(res.alarmPerAxis), '');
    if res.cpiAlarm && isfield(info, 'anchorCrept')
        % the read the choice between the anchor and the older coast is made on: the anchor's own window
        res.cpiAlarmPerAxis = double(info.cpiRatio(1:numel(axes))) > 1;  res.cpiAlarmPerAxis = res.cpiAlarmPerAxis(:)';
        res.crept = logical(info.anchorCrept(1:numel(axes)));  res.crept = res.crept(:)';
        % the anchor is a clean close of the epoch before the latch where the replay was armed before that epoch; armed on
        % that epoch only, it is the seed of the arming
        fromClose = ~isempty(telPrev) && isfield(telPrev.info, 'cpiCreepCount') && isfinite(armedSince) && (armedSince < kL - 1);
        if fromClose
            res.creepCount = double(telPrev.info.cpiCreepCount(1:numel(axes)));  res.creepCount = res.creepCount(:)';
            res.creepEarly = double(telPrev.info.cpiCreepEarly(1:numel(axes)));  res.creepEarly = res.creepEarly(:)';
            res.creepLate  = double(telPrev.info.cpiCreepLate(1:numel(axes)));   res.creepLate  = res.creepLate(:)';
            headLine('DID THE CPI''S ALARM CREEP UP?', sprintf('the %d epochs before the latch, the gate''s own reading', nCpi));
        else
            headLine('DID THE CPI''S ALARM CREEP UP?', 'the anchor is the one seeded at the arming: no window behind it');
        end
        axisHead(names);
        axisRow('epochs beyond', countCells(res.creepCount), sprintf('of %d: the reading beyond the allowance, on one side', nCpi));
        axisRow('earlier half, m', meanCells(res.creepEarly, res.creepCount), 'the mean size of the reading over those epochs');
        axisRow('later half, m', meanCells(res.creepLate, res.creepCount), '');
        axisRow('marked crept', flagCells(res.crept), sprintf('%d or more beyond, and larger later than earlier', nCpi - 1));
        axisRow('CPI alarm on it', flagCells(res.cpiAlarmPerAxis), '');
        if ~switchOn
            factLine('verdict', 'CPI_ANCHOR_BEFORE is off: the anchor whatever the read');
        elseif any(res.crept & res.cpiAlarmPerAxis)
            factLine('verdict', sprintf('crept up on%s: the older coast is the one to take', axisList(res.crept & res.cpiAlarmPerAxis)));
        else
            factLine('verdict', 'did not creep up: the anchor is the one to take');
        end
    end
    headLine('THE COAST THE GATE TOOK', '');
    factLine('coast', coastName);
    if ~strcmp(res.coast, 'none')
        factLine(coastKey, sprintf('record %d, %.2f s', res.anchorEpoch, tAt(tKf, res.anchorEpoch)));
    end
    if strcmp(res.coast, 'anchor') && switchOn && any(res.crept & res.cpiAlarmPerAxis)
        factLine('why the anchor', sprintf('armed %d epochs before the latch: no window %d epochs old opened while armed,', kL - armedSince, 2 * nCpi));
        factLine(' ', 'or the separation''s bank is shorter than that');
    end
    if isfield(info, 'anchorCrept')
        headLine('EPOCHS MARKED BEFORE THE LATCH', sprintf('the %d epochs from the arming to the latch', res.armedEpochs));
        axisHead(names);
        axisRow('epochs marked', countCells(res.markedEpochs), '');
        for a = 1:numel(axes)
            if res.markedEpochs(a) > 0
                factLine(sprintf('%s marked from', names{a}), runList(markAt(:, a), tKf));
            end
        end
        if any(res.markedEpochs > 0)
            if switchOn
                factLine('meaning', 'a jump right after a marked epoch, alarming on that axis, goes to the older coast');
            else
                factLine('meaning', 'CPI_ANCHOR_BEFORE is off: the mark changes nothing');
            end
        end
    end
else
    if isfinite(logLatch) && (kStop == logLatch)
        factLine('latch', sprintf('none up to record %d, %.2f s, where the logged run latched', kStop, tKf(kStop)));
        factLine('logged run', sprintf('armed since record %d', logArmedSince));
        factLine(' ', sprintf('its gate started on another record than %d, or this gate would latch later;', kStart));
        factLine(' ', 'beyond the run''s own latch the records are those of a hold');
    else
        factLine('latch', sprintf('none in the records %d to %d', kStart, kStop));
    end
end

% what each coast takes out of the solution, from the records alone
kRead = NaN;
if isfinite(logLatch) && (logLatch <= K), kRead = logLatch; elseif latched, kRead = kL; end
res.kRead = kRead;
if isfinite(kRead)
    res.kAnchor = kRead - nCpi;  res.kBefore = kRead - nBack;
    [res.takesAnchor, whyAnchor] = separationSince(spfMeasLog, propTelLog, res.kAnchor, kRead, n);
    [res.takesBefore, whyBefore] = separationSince(spfMeasLog, propTelLog, res.kBefore, kRead, n);
    headLine('WHAT EACH COAST TAKES OUT OF THE SOLUTION', sprintf('at the latch of record %d, %.2f s', kRead, tKf(kRead)));
    fprintf('   %-28s %11s  %s  %s\n', 'coast', 'from / at', colHeads(numel(axes), 'm'), colHeads(numel(vels), 'v'));
    rowOut(sprintf('anchor, %d increments back', nCpi), tAt(tKf, res.kAnchor), res.takesAnchor, whyAnchor, axes, vels);
    rowOut(sprintf('older coast, %d back', nBack), tAt(tKf, res.kBefore), res.takesBefore, whyBefore, axes, vels);
    if isempty(whyAnchor) && isempty(whyBefore)
        res.anchorKeeps = res.takesBefore - res.takesAnchor;
        rowOut('difference', NaN, res.anchorKeeps, '', axes, vels);
        % the difference carried on through the hold by the logged Phi, to the times asked in their order
        carriedNow = res.anchorKeeps;  kNow = kRead;  whyCarry = '';
        [tSorted, order] = sort(tCarry);
        for j = 1:numel(tSorted)
            kEnd = find(tKf(1:K) <= tSorted(j), 1, 'last');
            if isempty(kEnd) || (kEnd <= kRead)
                rowOut(sprintf('carried to %.2f s', tSorted(j)), NaN, carriedNow, 'not after the latch: nothing to carry', axes, vels);
            else
                while isempty(whyCarry) && (kNow < kEnd)
                    pt = recAt(propTelLog, kNow + 1);
                    if isstruct(pt) && ~isempty(pt) && all(isfinite(pt.accumPhi(:)))
                        carriedNow = pt.accumPhi * carriedNow;
                        kNow = kNow + 1;
                    else
                        whyCarry = sprintf('the propTel of record %d is empty or holds a value that is not finite', kNow + 1);
                    end
                end
                if isempty(whyCarry)
                    res.carried(:, order(j)) = carriedNow;  res.kCarry(order(j)) = kNow;
                end
                rowOut('difference, carried to', tAt(tKf, kEnd), carriedNow, whyCarry, axes, vels);
            end
        end
    end
    if latched && (kL == kRead)
        rowOut('taken by the gate', NaN, -res.correction, '', axes, vels);
    end
    headLine('HOW TO READ THE TABLE', '');
    pointLine('each row: what a fall-back on that coast takes out, the filter''s increments since the coast started');
    pointLine('difference: what the filter took between the two starts; the anchor keeps it, the older coast leaves it out');
    if ~isempty(tCarry)
        pointLine('carried to: that difference later in the hold, every state acting; what the one coast ends further off than the other');
    end
    pointLine('the numbers are the filter''s own states, in the filter''s sign');
    pointLine('an output that moves by the negative of a state increment reads them reversed');
    pointLine('an output fed from the filter over several epochs trails them');
    pointLine('more: help latchReplay');
end
fprintf('\n');
end

function headLine(titleText, sub)
% a section head of the printout: a blank line, the title, and what the section covers
if isempty(sub), fprintf('\n%s\n', titleText); else, fprintf('\n%s   %s\n', titleText, sub); end
end

function factLine(key, value)
% one fact of the printout: its name and its value
fprintf('   %-18s %s\n', key, value);
end

function pointLine(txt)
% one point of a list
fprintf('   - %s\n', txt);
end

function axisHead(names)
% the column heads of a table with one column per monitored axis
fprintf('   %-18s%s\n', ' ', sprintf('%9s', names{:}));
end

function axisRow(label, cells, note)
% one row of such a table: its name, one cell per axis, and a note
if isempty(note)
    fprintf('   %-18s%s\n', label, sprintf('%9s', cells{:}));
else
    fprintf('   %-18s%s    %s\n', label, sprintf('%9s', cells{:}), note);
end
end

function [c] = numCells(v, fmt, count)
% the first count values as text
c = cell(1, count);
for i = 1:count, c{i} = sprintf(fmt, v(i)); end
end

function [c] = countCells(v)
% counts as text, a dash where there is none to give
c = cell(1, numel(v));
for i = 1:numel(v)
    if isfinite(v(i)), c{i} = sprintf('%d', round(v(i))); else, c{i} = '-'; end
end
end

function [c] = meanCells(v, counts)
% means as text, a dash where no epoch stands behind them
c = cell(1, numel(v));
for i = 1:numel(v)
    if isfinite(v(i)) && isfinite(counts(i)) && (counts(i) > 0.5), c{i} = sprintf('%.2f', v(i)); else, c{i} = '-'; end
end
end

function [c] = flagCells(flags)
% flags as yes and no
c = cell(1, numel(flags));
for i = 1:numel(flags), c{i} = yesNo(flags(i)); end
end

function [txt] = yesNo(flag)
if flag, txt = 'yes'; else, txt = 'no'; end
end

function [txt] = whoAlarmed(cpiAlarm, ssAlarm)
% which detector alarmed, in words
if cpiAlarm && ssAlarm, txt = 'the CPI and the separation';
elseif cpiAlarm, txt = 'the CPI; not the separation';
elseif ssAlarm, txt = 'the separation; not the CPI';
else, txt = 'neither detector';
end
end

function [r] = recAt(log, k)
% record k of a struct array or of a cell
if iscell(log), r = log{k}; else, r = log(k); end
end

function [t] = tAt(tKf, k)
% the time of record k, NaN outside the records
if isfinite(k) && k >= 1 && k <= numel(tKf), t = tKf(k); else, t = NaN; end
end

function [ok] = recordUsable(r, pt)
% a record the gate would have run on: an spfMeas and a propTel, every value finite (the input check of SPF_gate)
ok = isstruct(r) && ~isempty(r) && isstruct(pt) && ~isempty(pt);
if ok
    ok = all(isfinite(r.innovation(:))) && all(isfinite(r.innovationCov(:))) && all(isfinite(r.obsMatrix(:))) && all(isfinite(r.measNoiseCov(:))) ...
        && all(isfinite(r.priorState(:))) && all(isfinite(r.postState(:))) && all(isfinite(r.postCov(:))) ...
        && all(isfinite(pt.accumPhi(:))) && all(isfinite(pt.accumQ(:)));
end
end

function [sep, why] = separationSince(spfMeasLog, propTelLog, kOpen, kNow, n)
% the separation at record kNow of the coast that starts on the solution of record kOpen: the increments since,
% each carried on by the gate's Phi (E28). NaN, with the reason in why, where the records do not give it
sep = NaN(n, 1);  why = '';
if kOpen < 1
    why = 'the records do not reach that far back';
else
    acc = zeros(n, 1);  ok = true;
    for i = (kOpen + 1):kNow
        r = recAt(spfMeasLog, i);  pt = recAt(propTelLog, i);
        if ~recordUsable(r, pt)
            ok = false;
            why = sprintf('record %d on the way is empty or holds a value that is not finite', i);
            break
        end
        pt = SPF_coastPropTel(pt);
        acc = pt.accumPhi * acc + (r.postState(:) - r.priorState(:));
    end
    if ok, sep = acc; end
end
end

function [txt] = axisName(i)
% the name of monitored axis i
names = {'N', 'E', 'D'};
if i <= numel(names), txt = names{i}; else, txt = sprintf('%d', i); end
end

function [txt] = runList(flags, tKf)
% the runs of marked epochs: the time of the first epoch of each and its length in epochs, eight at the most
d = diff([false; flags(:); false]);  first = find(d > 0);  len = find(d < 0) - first;
txt = '';
for i = 1:min(numel(first), 8)
    if i > 1, txt = [txt '; ']; end %#ok<AGROW>
    txt = [txt sprintf('%.2f s for %d', tKf(first(i)), len(i))]; %#ok<AGROW>
end
if numel(first) > 8, txt = [txt sprintf('; and %d more', numel(first) - 8)]; end
if ~isempty(txt), txt = [txt ' epochs']; end
end

function [txt] = axisList(flags)
% the monitored axes that alarmed, by name
names = {'N', 'E', 'D'};
txt = '';
for i = 1:numel(flags)
    if flags(i)
        if i <= numel(names), txt = [txt ' ' names{i}]; else, txt = [txt sprintf(' %d', i)]; end %#ok<AGROW>
    end
end
if isempty(txt), txt = ' none'; end
end

function [txt] = colHeads(count, kind)
% the column heads of one block of the coasts' table: positions in m ('m') or velocities in m/s ('v'), north, east and
% down for three axes, numbered otherwise
if kind == 'v', three = {'vN m/s', 'vE m/s', 'vD m/s'};  unit = 'm/s'; else, three = {'north m', 'east m', 'down m'};  unit = 'm'; end
txt = '';
for i = 1:count
    if count == numel(three), name = three{i}; else, name = sprintf('%d %s', i, unit); end
    txt = [txt sprintf('%10s', name)]; %#ok<AGROW>
end
end

function rowOut(label, tStart, sep, why, axes, vels)
% one row of the coasts' table
if isfinite(tStart), tText = sprintf('%.2f s', tStart); else, tText = ' '; end
if ~isempty(why)
    fprintf('   %-28s %11s  %s\n', label, tText, why);
else
    fprintf('   %-28s %11s  %s  %s\n', label, tText, sprintf('%+10.3f', sep(axes)), sprintf('%+10.4f', sep(vels)));
end
end
