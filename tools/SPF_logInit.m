function spfLog = SPF_logInit(numEpochs)
%SPF_LOGINIT  Preallocate a per-epoch log of the gate telemetry (MATLAB
%   desktop use, not code generation). Fill it with SPF_logAppend once per
%   2 Hz epoch, then plot with SPF_plotLog.
%
%   spfLog = SPF_logInit(numEpochs)

spfLog.numEpochs   = numEpochs;
spfLog.count       = 0;
spfLog.mode        = zeros(numEpochs, 1);        % CST_spfMode as double (1 NOMINAL, 2 COAST, 3 PROBATION)
spfLog.armed       = false(numEpochs, 1);        % monitors active (false during the warm-up after init)
spfLog.numMeas     = zeros(numEpochs, 1);
spfLog.ssAlarm     = false(numEpochs, 1);
spfLog.cpiAlarm    = false(numEpochs, 1);
spfLog.alarmAxis   = false(numEpochs, 3);
spfLog.ssRatio     = zeros(numEpochs, 3);        % |d| / (k_FA sigma_SS), alarm at > 1
spfLog.ssSep       = zeros(numEpochs, 3);        % d of the window with the largest SS margin per axis [m]
spfLog.ssSig       = zeros(numEpochs, 3);        % its sigma_SS [m]: a clean run's largest |d| is the host's B (SS_NOMINAL_BIAS)
spfLog.cpiRatio    = zeros(numEpochs, 3);        % q / T_N of windows closed this epoch, alarm at > 1
spfLog.creepCount  = NaN(numEpochs, 3);          % of the CPI window closed this epoch: its epochs with the reading beyond the allowance
                                                 % on the side that holds more of them; NaN where the gate gave no such read
spfLog.creepEarly  = NaN(numEpochs, 3);          % m: the mean size of the reading over the earlier half of them
spfLog.creepLate   = NaN(numEpochs, 3);          % m: and over the later half; the window is marked crept with all but one epoch
                                                 % at most and the later above the earlier
spfLog.anchorCrept = false(numEpochs, 3);        % the mark the anchor carries after this epoch; on a latch epoch the one the coast
                                                 % was chosen on (CST_spfParam.CPI_ANCHOR_BEFORE)
spfLog.pl          = zeros(numEpochs, 1);        % max protection level [m]
spfLog.sigmaPos    = zeros(numEpochs, 3);        % sqrt(P+) on MONITORED_AXES [m] (host covariance honesty check)
spfLog.qReval      = zeros(numEpochs, 1);
spfLog.revalThr    = zeros(numEpochs, 1);        % chi-square threshold for this epoch's numMeas
spfLog.revalDone   = false(numEpochs, 1);
spfLog.dwell       = zeros(numEpochs, 1);
spfLog.coastEpochs = zeros(numEpochs, 1);
spfLog.resetInhibit = false(numEpochs, 1);       % host protective reset held off by the gate
spfLog.budgetOut   = false(numEpochs, 1);        % coastBudgetExceeded: past the hold limit, the host may reset
spfLog.nis         = zeros(numEpochs, 1);        % host KF consistency y' S^-1 y / numMeas (optional)
spfLog.innMean     = zeros(numEpochs, 1);        % mean of the live innovations [m]: common-mode part (receiver clock)
spfLog.innStd      = zeros(numEpochs, 1);        % spread of the live innovations [m]: geometry part (position)
spfLog.inputFault  = false(numEpochs, 1);
spfLog.solveFault  = false(numEpochs, 1);
spfLog.clamped     = false(numEpochs, 1);
spfLog.evLatch     = [];                         % epochs of each event
spfLog.evProbStart = [];
spfLog.evVeto      = [];
spfLog.evHandback  = [];
spfLog.evNoAnchor  = [];
spfLog.evReturn    = [];                         % epochs of each return (the nav corrected back to the long coast)
spfLog.evAnchorBefore = [];                      % epochs of each latch that fell back on the coast from before the CPI's alarming window
spfLog.evOwnAnchor = [];                         % epochs of each latch that fell back on the alarming separation window's own
                                                 % coast instead of the anchor (CST_spfParam.SS_ANCHOR_OWN)
spfLog.returnWander  = NaN(numEpochs, 1);        % m: the nav's horizontal wander from the long coast, where the return check ran
spfLog.returnLanding = NaN(numEpochs, 1);        % m: where the GNSS landed, horizontal, from the long coast
spfLog.returnYardstick = NaN(numEpochs, 1);      % m: the yardstick of both return tests that epoch, K_MD * sigma of the long coast
                                                 % (horizontal) + B, the two radii never below it
spfLog.hbUncertified = false(numEpochs, 1);      % a hand-back past the hold limit: re-admitted on the coast's own covariance, not certified
spfLog.longSep       = NaN(numEpochs, 2);        % m: the oldest long INS coast, nav minus coast on N and E (the INS's own wander over its age
                                                 % while the GNSS is trusted; in COAST the nav coasts too, so it holds)
spfLog.longSig       = NaN(numEpochs, 2);        % m: that coast's sigma on N and E
spfLog.longAge       = zeros(numEpochs, 1);      % epochs since that coast started (80 to 120 s once the bank is full), 0 with none
spfLog.coastSig      = NaN(numEpochs, 3);        % m: sigma of the protected solution on MONITORED_AXES, the gate's nav.sigmaPosition: the
                                                 % host's P as the gate reads it in NOMINAL, the coast's own covariance, not the bounded
                                                 % one, through COAST and PROBATION; K_MISSED_DETECTION times it is the coast's PL
end
