%% HOST_2HZ_WIRING.m   (read-me file - do not run)
% Decision tables (setKF per case, trial handling, what each mode compares
% against, gate outputs per event): docs/HOST_DECISIONS.md
% How the host's 2 Hz function drives SPF_gate. Written against the
% host's own design: operational KF struct 'KF' (.states, .covariance,
% .stateFB); the 100 Hz function extrapolates states and covariance every
% tick (state = phi*state), applies KF.stateFB to the mechanization and
% resets it (biases excluded), and accumulates propTel.accumPhi / accumQ
% in spfAccumProp. The navigation output sees ONLY stateFB; KF.states is
% used only for estimation and extrapolation.
%
% HOST setKF AS IT EXISTS TODAY (feedback gain GAIN, one constant)
%   normal        stateFB = GAIN*xPlus;  states = xPlus - GAIN*xPlus;  cov = PPlus
%   no satellite  stateFB zeroed except biases; states = xPlus except the
%                 pressure-altitude state (1-GAIN)*xPlus; cov = PPlus
%   invalid       stateFB = 0, states = 0
%
% WHY INCREMENTS. The gate never uses an absolute state: it accumulates
% the update increments  dx = xPost - xPrior  (= K*y) of whichever filter
% is ACTIVE, propagated with the host's own interval matrices. The filter's
% estimate moves by exactly dx per update whatever GAIN does with it, so
% the monitors are invariant to the feedback split. Every decision the gate
% returns is either a mode or a complete (x+, P+) with the SAME definition
% as the kfUpdate outputs, to be passed through the normal setKF.
%
% HOST BEHAVIOUR ADDED WITH THE GATE
%   COAST         no measurement update of the operational KF: its states
%                 and covariance are those the 100 Hz side extrapolated, and
%                 the one setKF of the epoch is called on them (DRAIN IN
%                 COAST below). The feedback that call writes is applied to
%                 the mechanization like any other: it is what carries the
%                 latch correction into the navigation output. Keep the
%                 coast PURE (no baro update either): the gate's coast
%                 covariance is Phi*P*Phi' + Q of exactly this filter.
%   propTel       unchanged on the wire: accumPhi, accumQ as the host
%                 accumulates them. With CST_spfParam.COAST_Q_DATASHEET the
%                 gate replaces accumQ for its own coasts (SPF_coastQ); the
%                 host's filter never sees that Q.
%   kfMeas S      the nominal S as the host builds it. The gate adds its
%                 own floors and a clock floor to the copy its monitors
%                 read (SPF_floorInnovCov, CST_spfParam.CPI_CLOCK_*); the
%                 host's filter never sees that S.
%   LATCH/COMMIT  nav.applyCorrection: (nav.state, nav.covar) through the
%                 NORMAL setKF case, nothing else that epoch. A RETURN (the
%                 end of a followed spoof, read against the gate's long
%                 INS-only coast, info.eventReturn) is applied the same way;
%                 it comes at a latch or on a COAST epoch. At a latch and
%                 at a return nav.covar is the coast's covariance with the
%                 gate's sigma floors taken back out (SPF_unfloorCov); at a
%                 commit it is the trial's own. The host's filter never
%                 carries the floors.
%   invalid epoch present it to the gate as numMeas = 0 with xPost = xPrior,
%                 PPost = PPrior (no GNSS, no increment).
%
%   DRAIN IN COAST (decided: smooth transition). The normal setKF leaves
%   (1-GAIN)*nav.state in KF.states at the latch and nothing would feed it
%   while coasting, so the OUTPUT would keep the GAIN fraction of the
%   spoof offset. Therefore on every COAST epoch apply the normal split to
%   the EXTRAPOLATED state of the operational KF instead of zeroing feedback:
%       input to setKF: states = extrapolated KF.states, covar = KF.covariance
%       setKF normal case then gives stateFB = GAIN*states,
%       states = states - GAIN*states, covar unchanged (pos/vel/att; biases as today)
%   The estimate does not move (only where it is held), so the gate's coast
%   covariance stays valid. The leftover decays by (1-GAIN) per epoch:
%   with GAIN = 0.4, a 30 m latch correction shows 18 m after the latch
%   epoch, 3.9 m after 3 epochs, 0.1 m after 10 epochs (5 s), no step.
%   A smaller GAIN in this branch only slows the transition further.
%   PROBATION: no drain. The trial shares the mechanization: a share fed
%   from KF.states during a probation moves the mechanization under the
%   trial, which reads the move as an innovation it did not predict. On
%   PROBATION epochs the operational KF keeps its extrapolated states
%   whole and feeds nothing (the no-satellite case of setKF on the prior),
%   and the drain resumes on a veto. What the drain has not delivered when
%   a probation opens waits in KF.states: under 1 % of the latch value
%   after the dwell's ten COAST epochs with GAIN = 0.4, a third of it with
%   GAIN = 0.1 (tests/hostSplitSim.m drains in COAST only and shows the
%   drain in PROBATION as wrong). The TRIAL never goes through setKF: it
%   has no mechanization of its own, its states must keep the full
%   increments, and at COMMIT its x+ goes through the normal setKF once.
%   The size of the latch correction is bounded by the protection level
%   (the monitors fire before the spoofer gets further), not by the attack.
%   Verified by tests/test_feedback_split.m (tests/hostSplitSim.m emulates
%   this setKF; estimate identical to the bare host to 1e-15 for GAIN 0.1,
%   0.4 and 1.0; residual < 2 % after 10 drained epochs).
%   The check on a host's own logs: after a latch the logged position moves
%   by nav.correction within the epochs of the drain and stays there, and
%   the re-validation's q does not fall while the spoof is still on.
%
%   A HOST WHOSE MECHANIZATION TAKES NO FEEDBACK WHILE THE GATE HOLDS (its
%   fast side applies KF.stateFB in its aided mode only and is in its
%   inertial mode through COAST and PROBATION, as in a GNSS outage). The
%   drain cannot be used there. A split written on a COAST epoch takes its
%   share out of KF.states and nothing takes it into the mechanization, so
%   the correction leaves the ESTIMATE itself at the rate of the drain and
%   the gate re-admits a spoof it had refused (measured on the vehicle
%   data: the re-validation refused a dragging GNSS on the first epochs of
%   a hold, its q fell on every epoch as the states were split, and it
%   passed 4 s after the latch with the spoof still moving away). Such a
%   host delivers the correction whole, once:
%     - on an epoch with nav.applyCorrection whose mode after the gate
%       call is not NOMINAL (a latch, or a return in COAST) the feedback
%       is the whole of nav.state on every row, with the signs and the
%       cumulative rows of the normal case, and KF.states is zero after
%       it: the normal case with a gain of one;
%     - the fast side takes that one feedback before it leaves its aided
%       mode (the inertial mode starts one application later on such an
%       epoch);
%     - nothing else changes: with KF.states at zero the calls of COAST
%       and PROBATION have nothing to move, the trial starts from zero
%       states, and the commit goes through the normal case as before.
%   The navigation output then steps once, by the size of the correction,
%   and coasts on the gate's coast from there. The end of the hold is the
%   same as with a drain, which hands over the same total: the estimate is
%   the same on every epoch, and only the output of the first epochs
%   differs. Holding the correction in KF.states instead (neither split
%   nor fed from the latch to the commit) keeps the estimate and the
%   gate's decisions right as well, but leaves the output on the solution
%   of the latch epoch, with the velocity a followed spoof had given it,
%   until after the hand-back.
%   tests/test_feedback_split.m runs the three on the harness host: the
%   whole correction on the latch epoch, the correction held, and the
%   split written with nothing taken.
%
%   THE DRAIN FOR A FIXED NUMBER OF EPOCHS, for such a host when a step in
%   its navigation output is not wanted: the fast side stays in its aided
%   mode for the epochs the drain needs and is fed by the drain alone, then
%   goes inertial for the rest of the hold. One countdown in the 2 Hz
%   function, drainLeft, and one host constant, DRAIN_EPOCHS:
%     newCorrection = nav.applyCorrection && (mode ~= NOMINAL)   a latch, or a return in COAST
%     if newCorrection, drainLeft = DRAIN_EPOCHS; elseif mode == NOMINAL, drainLeft = 0; end
%     draining = (mode == COAST) && (drainLeft > 0)
%     the one setKF call: latch, return and commit as before (nav.state,
%       normal case); on the other COAST and PROBATION epochs the
%       extrapolated prior, through the normal case while draining (the
%       drain) and through the case without rows otherwise (KF.states
%       kept whole, no feedback)
%     if draining && ~newCorrection, drainLeft = drainLeft - 1; end
%     the fast side is inertial when (mode ~= NOMINAL) && ~draining
%   The countdown needs no reading of the states: the share per epoch is
%   fixed, so what is left after n drained epochs is (1-GAIN)^(n+1) of the
%   velocity correction whatever its size, and the position follows it.
%   It is paused in PROBATION, where nothing may move under the trial, and
%   resumes after a veto. A host that does not want its fast side to change
%   mode for such a probation keeps it aided while the countdown is
%   pending, drainPending = (drainLeft > 0) taken BEFORE the decrement:
%   aided when (mode == NOMINAL) || drainPending. Nothing is fed in that
%   probation all the same, since the case without rows writes no position,
%   velocity or attitude feedback, which is the one thing this relies on.
%   The flag of the epoch decides for the feedback written on that epoch,
%   so one read after the decrement would drop the last share. The
%   countdown and its flags are the host's: they are not part of the
%   gate's telemetry. What is left at its end stays in KF.states: the
%   estimate keeps it, the output does not get it before the commit, so
%   DRAIN_EPOCHS is chosen for the share of a followed spoof's velocity
%   that may stay in the output through a hold. The gate is not touched by
%   any of this: it reads the estimate, which is on the coast from the
%   latch epoch on. tests/test_feedback_split.m case 6.
% ----------------------------------------------------------------------
%  inputs the gate needs from kfUpdate (this epoch, first numMeas rows)
% ----------------------------------------------------------------------
%   kfUpdate must add four outputs it already computes internally:
%   y       = z - h(x)        the innovation actually used by the update,
%             recomputed at kfUpdate level with the PRIOR states. With the
%             host's definitions z = rho(p_nav) - rho_meas and
%             h(x) = rho(p_nav) - rho(p_nav - dp), y is the residual of the
%             KF-corrected position: the prior enters through h(x), so NO
%             extra H*xPrior term is added.                          [numMeas x 1]
%   H       = H(xPrior)       Jacobian                                [numMeas x 60]
%   R       = diag(measurementZ)^2                                    [numMeas x numMeas]
%             THE NOMINAL R: the measurement noise the design assumes under
%             no spoof. A host that scales R up on large innovations (its
%             spike handling) or leaves rows out of its own update hands the
%             gate the nominal R on ALL the rows it built, taken before that
%             logic runs, and its own R beside it:
%               kfMeas = STRUCT_SPF.kfMeasFromUpdateBoth(y, H, R_nominal, R_host, numMeas, xPrior, PPrior, xPost, PPost);
%             (or setKfMeasBoth with both S; a row the host did not apply at
%             a very large variance in R_host). The monitors read the nominal
%             pair only; the host's pair travels for the record. Measured on
%             the vehicle data: with the host's R a 20 m step read 0.85 of the
%             CPI threshold and a 30 m coast re-validated into the spoof (q at
%             0.42 of its threshold); with the nominal R the 20 m step latches
%             at its second epoch and the re-validation holds.
%   numMeas                   valid rows this epoch (0 = no GNSS)
%   NOT needed from kfUpdate: S. The gate forms S = H*P_bar*H' + R from
%   P_bar = activeKF.covariance as it goes INTO kfUpdate (extrapolated at
%   100 Hz), so the SVD-based inverse deep inside stays untouched.
%   ALL ROWS AS THE FILTER USES THEM: y, H, R may keep the pressure-altitude
%   row and numMeas is the host's total valid row count (>= 1 even in a
%   GNSS outage). The monitors treat the baro as the genuine measurement it
%   is; CST_spfParam.REVAL_MIN_MEAS (4 rows) keeps baro-only or
%   single-satellite epochs from counting as a re-validation pass in COAST.
%   xPrior  = activeKF.states going INTO the update
%   xPost, PPost = x+, P+ straight OUT of kfUpdate, BEFORE setKF's
%                  feedback / gain bookkeeping. The host's kfUpdate returns
%                  x+ = activeKF.states + stateUpdate with stateUpdate = K*y,
%                  so xPost - xPrior = K*y is the increment the gate uses;
%                  keep returning x+ itself (the gate hands back nav.state in
%                  the same absolute states space), not the update term alone.
%   propTel.accumPhi, .accumQ from spfAccumProp (published before its reset)
%
%   kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H, R, numMeas, xPrior, PPrior, xPost, PPost);
%   (arrays may be exact-size or padded to CST_spfParam.MAX_MEAS, which is
%    your CST_gnssHybrid.MAX_MEASURES = 51;
%    a host that does have S can call STRUCT_SPF.setKfMeas instead)
%   This single-R call records the same R as the gate's and as the host's
%   (measNoiseCov and measNoiseCovHost are one matrix). A host whose update
%   scales R on large innovations, weights rows, or drops satellites must
%   use STRUCT_SPF.kfMeasFromUpdateBoth(y, H, R_nominal, R_applied, numMeas,
%   xPrior, PPrior, xPost, PPost) with R_applied the matrix its gain was
%   built from, taken after every scaling: the gate reads R_nominal, the
%   record keeps R_applied, and the diagnostics (dopplerCheck, updateStepCheck,
%   measNoiseCheck) read measNoiseCovHost as the R the update used.
%   A host whose setup sets R from each row's misclosure against the
%   filter slows its own corrections most where the INS is most wrong
%   (docs/HOST_DECISIONS.md section 16). The alternative is one call in
%   the measurement setup, after the rows are assembled and before the
%   pressure row, the loops as they are:
%     [measVector, numDropped, droppedFlag, fitShift] = SPF_rowScreen(measH, measZ, measVector, ...
%         numGnssRows, overrideFlag, CLOCK_STATES, DRIFT_STATES, [SQRT_R_RANGE SQRT_R_DOPPLER], SCREEN_K, DROP_FACTOR);
%   with CLOCK_STATES the clock bias states (one per constellation, the
%   host's [16 18 21]), DRIFT_STATES the drift states ([17 19 22]),
%   SCREEN_K 3 and DROP_FACTOR 1e6 as host constants. R is then
%   diag(measVector) as before, and the gate reads the same matrix: a row
%   the screen drops is a row the host did not apply (HOST_DECISIONS
%   section 11), and a drop by consensus cannot hide a spoof, which moves
%   every row together; the record call may stay the Both form with
%   measVector for both R.
%   The Doppler episode screen (HOST_DECISIONS section 17) is one call in
%   the state update, after the innovation is formed and before the R of
%   the range-rate rows is final. The host's innovation is total-state,
%   predicted minus measured minus H times the prior error state, so the
%   velocity the rows are measured against is the mechanisation velocity
%   less the prior state's velocity, and that difference does not move at
%   a feedback: the screen takes the two and the previous update's step:
%     [dopScreen, dropRateRows, dopInfo] = SPF_dopplerScreen(dopScreen, velNav, priorVel, ...
%         measH, innov, numGnssRows, DRIFT_STATES, STRUCT_SPF.dopplerScreenParam);
%     if dropRateRows
%         measVector(dopInfo.rateRows) = R_DOPPLER_MAX;   % the range-rate rows out of this update, layout unchanged
%     end
%     ... the update ...
%     dopScreen.incPrev = stateStep(VEL_STATES)';         % the velocity step this update added to the state; zeros when none
%   dopScreen persists in the state update (STRUCT_SPF.dopplerScreenState at
%   init); velNav is the NED mechanisation velocity at the measurement time,
%   the one the rows were predicted with; priorVel the velocity components
%   of the prior error state the update starts from; incPrev, written after
%   the update, the velocity step the update added to the state (VEL_STATES
%   the host's 4:6), so the screen's increment is the IMU's alone with no
%   hand-over in it and no assumption about how the mechanisation applies
%   one. At the hold limit the screen re-anchors its coast on velNav less
%   priorVel, the filter's own velocity, which has run without the range-rate
%   rows for the whole hold, so the ranges' aiding must keep working while the
%   flag is on: only the range-rate rows go to the maximum R. The row layout
%   stays, the ranges and the pressure row update as before, and the gate
%   reads every row at the nominal R; the flag may go to it as telemetry,
%   never as a blank row.
%   The altitude cross-check (HOST_DECISIONS section 18) is one call per
%   epoch, anywhere the receiver's altitude and the static pressure of that
%   epoch are at hand; it reads neither the filter nor the gate:
%     [altCheck, altXCheck] = SPF_altCheck(altCheck, pressAlt, pressAltValid, ...
%         rxAlt, rxAltValid, sourceShift, altCheckPrm);
%   altCheck persists (STRUCT_SPF.altCheckState at init) and altCheckPrm is
%   STRUCT_SPF.altCheckParam with the host's BARO_NOMINAL_BIAS; pressAlt is the
%   pressure altitude in metres from the host's own conversion of the static
%   pressure, rxAlt the receiver's altitude in metres, each with its valid
%   flag; sourceShift is true for as long as an event shifts the static
%   source itself (a change of configuration, or of the flow around the port
%   with speed or load factor), which starts the calibration afresh.
%   altXCheck.changeSuspected and altXCheck.absSuspected are telemetry: the
%   first is an event that ages out, so a host that acts on it latches it
%   and clears it with the reset; altXCheck.armed and noiseSigma say whether
%   and how finely the change test is judging. In the simulation the
%   receiver's solution must carry the injected offset for the function to
%   see anything (tools/spoofInjectSol beside tools/spoofInject).
%
% ----------------------------------------------------------------------
%  2 Hz function (complete skeleton; ONE setKF per epoch, never two)
% ----------------------------------------------------------------------
% function [KF, ...] = twoHzFunction(KF, navMode, propTel, satData, ...)
%
% persistent trialKF spfMode kfCommand
% if isempty(trialKF)
%     trialKF   = KF;                        % set once as a KF structure
%     spfMode   = CST_spfMode.NOMINAL;
%     kfCommand = STRUCT_SPF.zeroCommand;
%     firstCall = true;
% else
%     firstCall = false;
% end
%
% inProbation = (spfMode == CST_spfMode.PROBATION);   % mode BEFORE this epoch's gate call
%
% % ---- 1. active filter: trial in PROBATION, operational KF otherwise ----
% if inProbation
%     if kfCommand.startTrial
%         % probation opened last epoch: the trial starts as the coasting KF.
%         % KF has ALREADY been extrapolated to this epoch by the 100 Hz side,
%         % so copy it as is (states AND covariance) and do not propagate.
%         trialKF = KF;
%     else
%         % bring the trial to this epoch with the SAME interval matrices the
%         % 100 Hz side used for KF (the trial has no 100 Hz extrapolation)
%         trialKF.states     = propTel.accumPhi * trialKF.states;
%         trialKF.covariance = propTel.accumPhi * trialKF.covariance * transpose(propTel.accumPhi) + propTel.accumQ;
%         trialKF.covariance = (trialKF.covariance + transpose(trialKF.covariance)) / 2;
%     end
%     activeKF = trialKF;
% else
%     activeKF = KF;                         % NOMINAL: normal; COAST: scratch copy
% end
%
% % ---- 2. your pipeline on the active filter ----
% measurement       = calMeas(satData, ..., activeKF);     % z and h(x) with the ACTIVE states
% [kfPost, spfMeas] = kfUpdate(measurement, activeKF);
% %   inside kfUpdate: spfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H, R, numMeas, ...
% %       activeKF.states, activeKF.covariance, kfPost.states, kfPost.covariance)
% %   with the INPUT states/covariance as the prior; on an invalid update pass
% %   numMeas = 0, kfPost.states = activeKF.states, kfPost.covariance = activeKF.covariance
% %   (or set the gate's resetRequest = kfPost.failed; a NaN that slips through
% %   is caught by the gate's input check and reported as info.inputFault).
% %   A GNSS message whose TOW equals the previous call's is the previous
% %   epoch's observables, 0.5 s stale: drop its rows (numMeas = 0 when no
% %   constellation is fresh). The gate neither counts nor resets its
% %   re-validation dwell on an epoch with too few rows to test.
% %   (kfPost, not 'kfUpdate': a variable named like the function shadows it.)
%
% % ---- 3. gate: EVERY 2 Hz epoch, also with numMeas = 0 ----
% spfTel    = SPF_gate(spfMeas, propTel, navMode.navigation, firstCall);
% %   navActive = false (alignment): the gate returns zeroTel (NOMINAL, no
% %   commands), drops its state and epoch counter and re-initialises on the
% %   first active call. firstCall is your persistent-init flag only.
% %   The gate only reads this fourth input, so it need not be the host's
% %   own reset: a value of the gate's own may raise it on other calls as
% %   well, for a transient the host knows of such as a launch (see "a
% %   transient the host knows of" below).
% spfMode   = spfTel.info.mode;              % mode AFTER the gate call
% kfCommand = spfTel.kfCommand;              % startTrial acted on at the START of the next epoch
%
% % ---- 4. apply the epoch's result: exactly ONE setKF on the operational KF ----
% %  Your setKF (normal / no-satellite / failed cases) is not changed. The
% %  INPUT is selected before the call:
% kfEstimatedUpdate = kfPost;
% if spfTel.nav.applyCorrection
%     % LATCH (x+ of the operational KF minus the anchor separation), a
%     % RETURN (the long INS coast's separation taken out, at a latch or in
%     % COAST, info.eventReturn) or
%     % COMMIT (the trial's x+): a complete (x+, P+) for the OPERATIONAL KF,
%     % through the normal case. Never write KF.states / KF.covariance
%     % directly and then call setKF on kfPost: that overwrites the clean
%     % state with the scratch update.
%     kfEstimatedUpdate.states = spfTel.nav.state;
%     kfEstimatedUpdate.covar  = spfTel.nav.covar;
%     kfEstimatedUpdate.failed = false;      % force the normal case (kfPost may be failed / no-sat)
% elseif spfMode == CST_spfMode.PROBATION
%     % PROBATION: the trial shares the mechanization, so nothing is fed and
%     % KF.states keeps what the drain has not delivered. The EXTRAPOLATED
%     % prior through the no-satellite case of setKF (states kept, position /
%     % velocity / attitude feedback zero): set the field that selects that
%     % case, whatever kfPost holds.
%     kfEstimatedUpdate.states = KF.states;
%     kfEstimatedUpdate.covar  = KF.covariance;
%     kfEstimatedUpdate.failed = false;      % a failed scratch update must not reset the KF
% elseif spfMode == CST_spfMode.COAST
%     % COAST: the operational KF is the INS-only coast. Feed
%     % the EXTRAPOLATED prior (KF is untouched at this point), not the
%     % scratch update. setKF reads only its input struct, so with this
%     % input its normal case IS the drain:
%     %   stateFB = GAIN*kfEstimatedUpdate.states
%     %   states  = kfEstimatedUpdate.states - GAIN*kfEstimatedUpdate.states
%     %   covar   = kfEstimatedUpdate.covar (= the extrapolated covariance)
%     %   imuDrift integrates as usual.
%     kfEstimatedUpdate.states = KF.states;
%     kfEstimatedUpdate.covar  = KF.covariance;
%     kfEstimatedUpdate.failed = false;      % a failed scratch update must not reset the KF
% end
% % NOMINAL (and alignment): kfPost as today, your existing cases apply.
% KF = setKF(kfEstimatedUpdate, KF);
%
% % ---- 5. trial bookkeeping ----
% if inProbation
%     trialKF = kfPost;                      % trial keeps its update (no setKF, no drain);
% end                                        % on VETO it is simply never used again
%
% % ---- 6. protective reset: only when the gate allows ----
% %  The host's reset (position difference GNSS vs INS beyond a limit ->
% %  reset + re-align from GNSS) reacts to the same event as the gate, and
% %  it lands the nav on the receiver's solution, which a real attack has
% %  moved. While the gate is armed the discrepancy is the gate's to
% %  judge: it alarms on a step (margins far above 1 on a converged
% %  filter), latches and holds GNSS off, or there is no discrepancy to
% %  act on. info.resetInhibit is therefore true whenever the gate is
% %  armed, in NOMINAL as through a hold. A genuine lost INS (long outage)
% %  has let the protection level pass ARM_PL_MAX: the gate is in shadow,
% %  not armed, and the reset is allowed as today.
% if spfTel.info.resetInhibit && ~spfTel.info.coastBudgetExceeded
%     % gate armed: skip the reset check
% else
%     % your reset check as today. coastBudgetExceeded means that the hold
%     % has lasted COAST_BUDGET_EPOCHS, the hold limit, and nothing else:
%     % the coast's own protection level is not in the flag (it passes
%     % ARM_PL_MAX within the first minute of a hold, and a reset freed
%     % that early lands on the receiver's solution). Past the limit the
%     % gate re-admits by itself a GNSS that lies within the coast's own
%     % covariance, through its normal probation, and that hand-back
%     % carries info.handbackUncertified; a GNSS outside it stays refused,
%     % and the reset, free again, is yours: integrity is not assured
%     % across it.
% end
% %  Limitation: during the warm-up, and in shadow after a long gap
% %  (info.armed = false), the gate cannot alarm, so a step spoof met there
% %  still triggers the reset.
% %
% %  The inhibit is a state, not the event of one epoch: its value from the
% %  2 Hz call before is as good as this call's. A reset check living in
% %  the 100 Hz, evaluated before the 2 Hz call on the same fix and however
% %  many cycles before it, needs no deferral and no flag of its own for
% %  the gate's sake:
% %
% %    if newGnssFix && (positionDiff > LIMIT)
% %        if ~spfTel.info.resetInhibit || spfTel.info.coastBudgetExceeded
% %            % reset and re-align exactly as today
% %        end
% %    end
% %
% %  The same holds for a host whose row screen drops the rows that jump:
% %  the gate has nothing to alarm on until they return, and the reset
% %  stays inhibited meanwhile because the gate is still armed.
% %
% %  Step spoof: the reset is refused, the gate latches once the rows reach
% %  it, and the reset is refused on every epoch after, until the hold
% %  limit. Long outage: the gate is in shadow, the reset fires as today.
%
% Epoch-by-epoch this gives:
%   NOMINAL->NOMINAL   setKF(kfPost)
%   NOMINAL->COAST     setKF(nav.state, nav.covar)    (latch)
%   COAST->COAST       setKF(KF prior) = drain        (KF coasts)
%   COAST->PROBATION   no drain; next epoch trialKF <- KF (start trial)
%   PROBATION->PROB.   no drain; trialKF <- kfPost    (trial: no setKF ever)
%   PROBATION->COAST   drain                          (veto, trial dropped)
%   PROBATION->NOMINAL setKF(nav.state, nav.covar)    (commit)
%
% Same-epoch alternative: copy the trial right after the gate call
% (trialKF = KF, states and covariance) and
% then step 1 propagates it on EVERY probation epoch. Do not mix the two.
%
% ----------------------------------------------------------------------
%  alignment vs navigation mode, and GNSS outages
% ----------------------------------------------------------------------
%   propTel is only accumulated in NAVIGATION mode; in ALIGNMENT the host
%   publishes the defaults (accumPhi = I, accumQ = 0). The gate must not
%   run on those: with Q = 0 its coast covariance never grows, the SS
%   variance sigma_SS^2 = P_C - P_KF is underestimated, false alarms
%   follow, and a latch/COAST during alignment would stop the KF updates
%   the alignment needs. Hence the navActive input: pass
%   navMode.navigation; the gate handles the rest (zeroTel, reset, re-init
%   on the first navigation epoch, then the warm-up: the anchor follows the
%   solution and no latch is possible until the monitors arm, see
%   ARM_EPOCHS / ARM_PL_MAX in CST_spfParam and info.armed).
%
%   GNSS outage. In this host the 2 Hz function runs only when the
%   receiver delivers data, so during an outage there is no update at all
%   (no baro-only epoch either) and the gate is simply not called. That is
%   acceptable on two conditions:
%     - propTel keeps accumulating across the whole gap and is consumed
%       by the next 2 Hz call: the gate then propagates windows, anchor
%       and coast covariance over the gap in one step (Phi product, Q sum),
%       which is exact for the linear error model. If anything resets the
%       accumulation without a gate call, the gap is lost and P_C is too
%       small at re-acquisition.
%     - every gate counter (window length, dwell, probation, warm-up,
%       coastEpochs) counts CALLS, not seconds. An outage does not
%       advance them. The hold limit COAST_BUDGET_EPOCHS, and with it
%       coastBudgetExceeded, counts calls like the rest; the coast
%       covariance (propagated with Phi, Q) does grow across a gap. A
%       window open across a gap closes N calls after it opened, whatever
%       the elapsed time.
%   If the host ever delivers rows it does not apply (validity false while
%   the receiver still reports), the "invalid update" rule below applies.
%
%   GNSS present but NOT applied by the host (validity flag false, RAIM
%   rejection, any "invalid update" path): the gate must see what the
%   filter used, i.e. numMeas = 0, xPost = xPrior, PPost = PPrior (the
%   "invalid update" row of the setKF table). Feeding it the scratch
%   update's rows and x+ while the operational solution stays on the INS
%   tells the gate "25 rows accepted, solution did not move": the increments
%   it accumulates are corrections the host never applied, they pile up as
%   the INS drifts, and after a while that is indistinguishable from a
%   spoofer pulling on the solution: a latch, then latch / probation /
%   commit cycles because the host ignores the hand-back too.
%
%   Shadow mode (decisions not applied) exercises NOMINAL only. After a
%   shadow latch the gate's COAST and PROBATION run against a host that
%   keeps updating and never starts a trial, so the re-validation and the
%   probation verdicts in that state mean nothing (typically probation /
%   veto every few epochs). Judge shadow runs on the alarms, not on what
%   follows them.
%
% ----------------------------------------------------------------------
%  a transient the host knows of (the launch of an air vehicle)
% ----------------------------------------------------------------------
%   A host that has been in navigation for ARM_EPOCHS quiet epochs has the
%   gate armed. Where the host knows of a transient through which a clean
%   GNSS and the INS may part by more than the monitors allow, a launch
%   for one (a heading that nothing observes on a launcher standing still,
%   a receiver or an IMU pushed past its range for a moment), it can keep
%   the armed monitors out of it: pass resetRequest = true on the 2 Hz
%   call where the transient begins, or on every call through its
%   seconds. The gate starts afresh, its windows, anchor and long coasts
%   gone, unarmed, and arms again after ARM_EPOCHS quiet epochs; a shadow
%   alarm restarts the count, so a transient that lasts delays the arming
%   by itself.
%
%     gateReset = firstCall;                        % as in the skeleton
%     if transientBegins && ~transientResetGiven    % the first 2 Hz call of the transient
%         gateReset           = true;
%         transientResetGiven = true;               % kept from call to call, cleared with the host's own reset
%     end
%     spfTel = SPF_gate(spfMeas, propTel, navMode.navigation, gateReset);
%
%   - The gate only reads the input. It need not be the host's own reset,
%     and here it must not be: nothing of the host's 2 Hz function or
%     filter is reset. The gate reports NOMINAL, not armed, no correction.
%   - One call, or the calls of the transient, and no more: an input left
%     true re-initialises the gate on every call and it never arms.
%   - The price is the time to the next arming without monitors. Through
%     it info.resetInhibit is false, the gate not being armed, so the
%     host's protective reset is free there, as in the warm-up (step 6 of
%     the skeleton).
%   - A reset request while the gate is in COAST or PROBATION ends the
%     hold on the spot, with no hand-back and no re-admission test: the
%     host is back on the GNSS at once. A host that wants a hold to
%     outlast the transient passes the request in NOMINAL only.
%
% ----------------------------------------------------------------------
%  what the 100 Hz side must do
% ----------------------------------------------------------------------
%   - nothing new: spfAccumProp already provides propTel; KF.stateFB is
%     only written by setKF and is applied in every gate mode: the latch
%     and commit corrections and the drain of COAST arrive
%     through that one path. A 100 Hz side that withholds the position and
%     velocity feedback while the gate coasts leaves the latch correction
%     in KF.states, where the drain then removes it without the navigation
%     output ever receiving it: the hold runs on the solution as it was at
%     the latch, and the innovations against the coast fade back to it at
%     the rate of the drain.
%   - optional annunciation: spfTel.info.mode, .alarmPerAxis,
%     .maxProtectionLevel, .coastEpochs, .armed (false during the warm-up
%     after a gate initialisation: no latch is possible until the filter
%     has had ARM_EPOCHS converged epochs, see CST_spfParam).
%
% ----------------------------------------------------------------------
%  sign convention check (do once)
% ----------------------------------------------------------------------
%   nav.state is built from this epoch's x+ of the active filter in your
%   own state space (x+ minus the anchor separation at LATCH; the trial's
%   x+ at COMMIT), so setKF sees exactly what a kfUpdate result looks like
%   and no sign is chosen by the gate. Verify with the QUICKSTART step-0 test
%   (zTest = z + 10*H(:,idxD); xPost(idxD) - xPrior(idxD) must be ~+10), then
%   with a scripted latch in shadow mode.
