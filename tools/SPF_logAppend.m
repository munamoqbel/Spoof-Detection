function spfLog = SPF_logAppend(spfLog, spfTel, spfMeas, nis)
%SPF_LOGAPPEND  Append one epoch of gate telemetry to the log from
%   SPF_logInit. Call right after SPF_gate in the 2 Hz function:
%
%     spfLog = SPF_logAppend(spfLog, spfTel, spfMeas, nis);
%
%   nis (optional, recommended): the host KF's normalised innovation
%   squared for this epoch, y' * S^-1 * y / numMeas, formed from the live
%   rows of spfMeas. It is the KF's own consistency check: near 1 when R
%   and P are honest, well above 1 when the measurements are noisier than
%   R says (jamming, multipath), which is what the monitors then see too.

k = spfLog.count + 1;
spfLog.count = k;
if k > spfLog.numEpochs, return; end          % log full: keep counting, stop storing

info = spfTel.info;
m = double(spfMeas.numMeas);
spfLog.mode(k)        = double(info.mode);
spfLog.armed(k)       = info.armed;
spfLog.numMeas(k)     = m;
spfLog.ssAlarm(k)     = info.ssAlarm;
spfLog.cpiAlarm(k)    = info.cpiAlarm;
spfLog.alarmAxis(k,:) = info.alarmPerAxis;
spfLog.ssRatio(k,:)   = info.ssRatio;
if isfield(info, 'ssSeparation')                 % a gate before these fields leaves them at zero
    spfLog.ssSep(k,:) = info.ssSeparation;
    spfLog.ssSig(k,:) = info.ssSigma;
end
spfLog.cpiRatio(k,:)  = info.cpiRatio;
if isfield(info, 'anchorCrept') && isfield(spfLog, 'anchorCrept')   % a gate or a log from before the creep read has neither
    spfLog.creepCount(k,:)  = info.cpiCreepCount;
    spfLog.creepEarly(k,:)  = info.cpiCreepEarly;
    spfLog.creepLate(k,:)   = info.cpiCreepLate;
    spfLog.anchorCrept(k,:) = info.anchorCrept;
end
spfLog.pl(k)          = info.maxProtectionLevel;
axes = CST_spfParam.MONITORED_AXES;
for a = 1:min(3, numel(axes))
    spfLog.sigmaPos(k, a) = sqrt(max(spfMeas.postCov(axes(a), axes(a)), 0));
end
if isfield(spfTel, 'nav') && isfield(spfTel.nav, 'sigmaPosition')   % the protected solution's sigma: the coast's own in COAST and PROBATION,
    spfLog.coastSig(k, :) = spfTel.nav.sigmaPosition(:)';           % where sigmaPos above is the refused update's (COAST) or the trial's
end
spfLog.qReval(k)      = info.qReval;
spfLog.revalDone(k)   = info.revalComputed;
if m > 0
    spfLog.revalThr(k) = CST_spfParam.REVAL_THRESHOLD_TABLE(min(m, numel(CST_spfParam.REVAL_THRESHOLD_TABLE)));
end
spfLog.dwell(k)       = info.dwellCount;
spfLog.coastEpochs(k) = info.coastEpochs;
spfLog.resetInhibit(k) = info.resetInhibit;
spfLog.budgetOut(k)   = info.coastBudgetExceeded;
spfLog.inputFault(k)  = info.inputFault;
spfLog.solveFault(k)  = info.solveFault;
spfLog.clamped(k)     = info.numMeasClamped;
if m > 0
    y = spfMeas.innovation(1:m);
    spfLog.innMean(k) = mean(y);
    spfLog.innStd(k)  = std(y);
end
if nargin >= 4
    spfLog.nis(k) = nis;
elseif m > 0
    S = spfMeas.innovationCov(1:m, 1:m);
    spfLog.nis(k) = (y' * (S \ y)) / m;
end
if info.eventLatched,          spfLog.evLatch(end+1)     = k; end
if info.eventProbationStarted, spfLog.evProbStart(end+1) = k; end
if info.eventProbationVetoed,  spfLog.evVeto(end+1)      = k; end
if info.eventHandback,         spfLog.evHandback(end+1)  = k; end
if info.anchorMissing,         spfLog.evNoAnchor(end+1)  = k; end
if isfield(info, 'eventOwnAnchor') && isfield(spfLog, 'evOwnAnchor')   % a gate or a log from before the field has neither
    if info.eventOwnAnchor, spfLog.evOwnAnchor(end+1) = k; end
end
if isfield(info, 'eventAnchorBefore') && isfield(spfLog, 'evAnchorBefore')   % likewise
    if info.eventAnchorBefore, spfLog.evAnchorBefore(end+1) = k; end
end
if isfield(info, 'eventReturn')
    if info.eventReturn,   spfLog.evReturn(end+1) = k; end
    if info.returnChecked
    spfLog.returnWander(k)  = info.returnWander;
    spfLog.returnLanding(k) = info.returnLanding;
    if isfield(info, 'returnYardstick'), spfLog.returnYardstick(k) = info.returnYardstick; end   % a gate before the yardstick logs none
end
if isfield(info, 'handbackUncertified'), spfLog.hbUncertified(k) = info.handbackUncertified; end   % a hand-back past the hold limit
if isfield(info, 'longAge') && info.longAge > 0                                                   % the oldest long INS coast
    spfLog.longSep(k, :) = info.longSeparation;
    spfLog.longSig(k, :) = info.longSigma;
    spfLog.longAge(k)    = double(info.longAge);
end
end
end
