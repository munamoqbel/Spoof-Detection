# Host integration decisions

Companion to `HOST_2HZ_WIRING.m`. Records what the host's 2 Hz function does
with the operational `KF`, the `trialKF` and the gate outputs in every case,
and what each gate mode compares against. `GAIN` is the host's constant
feedback gain (0.4). "Mode" is the gate mode **after** this epoch's call to
`SPF_gate`; "in probation" is the mode **before** it.

## 1. Definitions

| Symbol | Meaning |
|---|---|
| `xPrior` | `activeKF.states` captured before calling `kfUpdate` (extrapolated at 100 Hz) |
| `xPost` | `kfUpdate` output: `activeKF.states + K*y` |
| `PPrior`, `PPost` | `activeKF.covariance` before, `kfUpdate` covariance after |
| `y`, `H`, `R`, `numMeas` | innovation `z - h(xPrior)`, Jacobian, the NOMINAL measurement noise, all the rows the host built (pressure row included; `numMeas = 1` on a GNSS outage with the baro row alone, 0 with none). A host that scales R on large innovations or rejects rows for its own update passes those beside the nominal pair (`setKfMeasBoth`, `kfMeasFromUpdateBoth`): the monitors read the nominal pair only (section 8) |
| increment | `xPost - xPrior = K*y`: the only thing the monitors consume |
| separation | sum of Phi-propagated increments since a reference epoch = host solution minus the coast of that reference |
| anchor | last alarm-free closed window: `separation` (kept live) and coast covariance |
| `probSep` | sum of the trial's increments since probation opened |
| `nav.state`, `nav.covar` | a complete `(x+, P+)` for the operational KF, same definition as the `kfUpdate` outputs |
| active filter | operational `KF` in NOMINAL and COAST, `trialKF` in PROBATION |

The gate never stores an absolute state. Every quantity it keeps is a
difference between two solutions that share the same mechanization history,
which is what makes it invariant to how `setKF` splits `xPost` between
`stateFB` and `KF.states` (verified: `tests/test_feedback_split.m`, identical
estimate for `GAIN` 0.1, 0.4 and 1.0).

## 2. Operational KF: what `setKF` sets in every case

Exactly one `setKF` call per epoch on the operational KF. `stateFB` rows are
position/velocity/attitude; bias and clock feedback follow the existing
cumulative rule in every case.

| Case | Gate flags | `stateFB` | `KF.states` | `KF.covariance` | Scratch `xPost`, `PPost` |
|---|---|---|---|---|---|
| NOMINAL, normal update | none | `GAIN * xPost` | `xPost - GAIN * xPost` | `PPost` | used |
| NOMINAL, no satellite | none | zero except biases | `xPost` except pressure-alt `(1-GAIN)*xPost` | `PPost` | used (existing rule) |
| NOMINAL, invalid update | none | zero | zero | as today | to the gate: `numMeas = 0`, `xPost = xPrior`, `PPost = PPrior` |
| LATCH (NOMINAL -> COAST) | `nav.applyCorrection`, `info.eventLatched` | `GAIN * nav.state` | `nav.state - GAIN * nav.state` | `nav.covar` (anchor coast covariance, the gate's sigma floors taken out, section 13) | discarded |
| COAST (stays) | none | `GAIN * states_extrap` (drain) | `states_extrap - GAIN * states_extrap` | input `KF.covariance` unchanged (extrapolated) | discarded; only `y, H, R, numMeas` feed the gate |
| COAST -> PROBATION | `kfCommand.startTrial`, `info.eventProbationStarted` | zero except biases: no drain | `states_extrap`, kept whole | input unchanged | discarded; next epoch `trialKF = KF` (states and covariance, already extrapolated) |
| PROBATION (stays) | none | zero except biases: no drain | `states_extrap`, kept whole | input unchanged | belongs to the trial (see section 3) |
| VETO (PROBATION -> COAST) | `info.eventProbationVetoed` | drain, as COAST | drain, as COAST | input unchanged | trial discarded |
| COMMIT (PROBATION -> NOMINAL) | `nav.applyCorrection`, `info.eventHandback` | `GAIN * nav.state` | `nav.state - GAIN * nav.state` | `nav.covar` (trial `PPost`) | `nav.state` is the trial's `xPost` |
| No usable anchor at alarm | `info.anchorMissing`, no correction | as COAST | as COAST | input unchanged | discarded |
| Alignment (`navActive = false`) | gate called, returns `zeroTel` and re-arms itself | as today | as today | as today | as today |
| GNSS outage in navigation (pressure row only) | gate called with `numMeas = 1`; cannot pass re-validation (`REVAL_MIN_MEAS = 4`) | as today (no-satellite case) | as today | as today | used |

Implementation: `setKF` itself is unchanged. The host selects its input
before the one call per epoch: `nav.state` / `nav.covar` on latch and commit,
the extrapolated `KF.states` / `KF.covariance` on COAST (the normal case on
the prior is the drain) and on PROBATION (the no-satellite case on the
prior: the states kept, nothing fed), `kfPost` otherwise. On the overriding
branches the fields that select the case (`failed`, satellite count) are
forced, to the normal case on latch, commit and COAST and to the
no-satellite case on PROBATION, so a failed or no-satellite scratch
update can neither zero the clean state nor trigger the 100 Hz reset.

Rules behind the table:

- Whatever is fed to the mechanization is removed from `KF.states` in the same
  call. The drain applies the normal split to the extrapolated state, so the
  leftover of the latch correction reaches the output smoothly, by `(1-GAIN)`
  per epoch, instead of sitting in `KF.states` for the whole coast.
- In PROBATION nothing is fed. The trial shares the mechanisation, and a
  share drained under it reaches the trial as an innovation it did not
  predict. What the drain has not delivered when a probation opens waits
  in `KF.states`, under 1 % of a latch correction after the dwell's ten
  epochs at GAIN 0.4 and a third of it at GAIN 0.1, and the drain resumes
  on a veto (`tests/hostSplitSim.m` drains in COAST only).
- The covariance in COAST and PROBATION is never the scratch `PPost` (it was
  reduced by a measurement being refused) and never the gate's output (only
  meaningful on latch and commit epochs; equal to the extrapolated covariance
  otherwise).
- The coast is pure INS for now: no baro update in COAST or PROBATION. A
  baro-only aiding loop during the coast is a later gate extension.
- The latch correction is bounded by the protection level, since the monitors
  fire before the spoofer gets further; it is not the size of the attack.
  With a separation window longer than the CPI's (section 19) it is what a
  followed drag had put into the nav by the alarm, tens of metres.

A host whose mechanisation takes no feedback while the gate holds, its fast
side in its inertial mode through COAST and PROBATION as in an outage,
cannot drain: a split written on a COAST epoch takes its share out of
`KF.states` and nothing takes it into the mechanisation, so the correction
leaves the estimate itself and the gate re-admits what it had refused
(measured on the vehicle data, and `tests/test_feedback_split.m` case 5).
Such a host feeds the whole of `nav.state` once, on the epoch of the latch
or of a return in COAST, through the normal case with a gain of one, taken
by the fast side before it leaves its aided mode; `KF.states` is zero after
it and nothing is left for the hold to move. The rows of the table then
read: LATCH `stateFB = nav.state`, `KF.states = 0`; COAST, PROBATION and
VETO nothing to feed; COMMIT as it stands. The output steps once by the
size of the correction; the estimate and the end of the hold are those of
the drain. Holding `nav.state` in `KF.states` from the latch to the commit,
neither split nor fed, keeps the gate's decisions right as well and leaves
the output on the solution of the latch epoch until after the hand-back.
Where a step in the output is not wanted, the drain runs for a fixed number
of COAST epochs after a correction with the fast side kept in its aided
mode for them, fed by the drain alone, and inertial after: a countdown in
the 2 Hz function, paused in PROBATION, with what is left at its end held
in `KF.states` (`docs/HOST_2HZ_WIRING.m`, `tests/test_feedback_split.m`
case 6).

## 3. Trial KF (PROBATION only)

| Step | Action |
|---|---|
| Probation opens (`startTrial`, acted on at the start of the next epoch) | `trialKF = KF`, states and covariance as the 100 Hz side extrapolated them; no propagation on that epoch. The operational KF does not drain through the probation: what is left in its states is in the trial's copy as well, and the mechanisation must not move under the trial |
| Start of each PROBATION epoch | `trialKF.states = accumPhi * trialKF.states`; `trialKF.covariance = accumPhi * P * accumPhi' + accumQ`, symmetrised (the trial has no 100 Hz extrapolation of its own) |
| Update | `kfUpdate(measurement, trialKF)`; `h(x)` must use the states of the struct passed in |
| After the gate call | `trialKF = kfUpdate result` (states and covariance). No `setKF`, no feedback, no drain: the trial has no mechanization of its own and its states must keep the full increments |
| Veto | trial dropped |
| Commit | trial `xPost`, `PPost` go through the normal `setKF` as `nav.state`, `nav.covar`; trial no longer used |

## 4. What each mode compares, and against what

| Mode | Active filter | Test | Compares | Against | Statistic and threshold | Result |
|---|---|---|---|---|---|---|
| NOMINAL, warm-up (`info.armed = false`) | operational KF, updated normally | none: the monitors arm after `ARM_EPOCHS` (10) consecutive epochs with `numMeas >= REVAL_MIN_MEAS` and `K_MISSED_DETECTION * sigma_pos(P+) < ARM_PL_MAX` (100 m); a PL above the limit restarts the count, a row dropout with the PL inside pauses it, and an alarm of the monitors, run in shadow meanwhile, restarts it as well (section 10); armed until a PL above `ARM_PL_MAX` returns the monitors to shadow (section 15) or the gate is re-initialised | | | | no windows, no alarms, no latch; the anchor follows the current solution so it is fresh when the monitors start |
| NOMINAL | operational KF, updated normally | SS, every open window of its bank (`SS_WINDOW_LENGTH`, section 19), every monitored axis, every epoch | window separation (increments since the window opened) | that window's INS-only coast | `abs(d_axis) > K_FALSE_ALERT * sqrt(P_C - P_KF) + SS_NOMINAL_BIAS(axis)` (the allowance is 0 in the repository; the host sets the nominal GNSS excursion it tolerates) | any alarm: LATCH to the anchor, or with `SS_ANCHOR_OWN` to the alarming window's own coast when the separation alone alarms on an older window (section 19), or to the long coast when the return check passes (section 12) |
| NOMINAL | same | CPI, when a window of its bank reaches N = `WINDOW_LENGTH` = 10 | normalised innovation projections on the axis beyond the allowance, `xi = max(abs(f'S^-1 y) / sqrt(f'S^-1 f) - CPI_NOMINAL_BIAS(axis) * sqrt(f'S^-1 f), 0)` | N(0,1) under no attack | `sum(xi^2) > CPI_THRESHOLD` (Gamma, 45.64) | any alarm: LATCH to the anchor, or with `CPI_ANCHOR_BEFORE`, where the alarm crept up, to the coast that started before the alarming window (section 20); a window alarm-free for its whole life refreshes the anchor and marks it, per axis, crept or not |
| COAST | operational KF **not** updated (scratch update feeds `y, H, R` only) | re-validation, every epoch | raw innovation `y` (all rows) | the INS-only coast (the operational KF's own prior) with its covariance bounded by `COAST_SIGMA_MAX` on the `COAST_BOUND_STATES`, never below the coast's sigma at the latch (section 9); past the hold limit `COAST_BUDGET_EPOCHS` the coast covariance itself | `y' (H P_bound H' + R)^-1 y < chi2inv(1 - 1e-3, numMeas)` and `numMeas >= REVAL_MIN_MEAS` (4); baro-only epochs cannot pass | with the row below: 10 consecutive epochs on which both pass: PROBATION; a fail of either resets the dwell; an epoch with fewer than `REVAL_MIN_MEAS` rows (no GNSS, baro only, a repeated message the host dropped) holds it |
| COAST | same | CPI against the coast, the windows of the CPI bank over the last N epochs; the separation has no update to read and does not run | the same innovations, projected per axis beyond the allowance | N(0,1) under no attack, with `S = H P_bound H' + R` | `sum(xi^2) > CPI_THRESHOLD` fails the epoch: GNSS the monitors would latch on is not re-admitted; not a condition past the hold limit | as above; the margin is logged as `cpiRatio` through the coast. No alarm and no latch in this mode. The return check of section 12 is read on every epoch with rows |
| PROBATION | trial KF, updated | SS and CPI on the trial, same as NOMINAL | trial increments | the coast: the first window opens on the coast itself, separation zero and the coast covariance bounded by `COAST_SIGMA_MAX`, so the trial's first update counts in it (section 9); the later ones on the trial's own solution. Past the hold limit they open on the coast's own covariance | as NOMINAL | any alarm: VETO to COAST (dwell reset); 18 quiet epochs: COMMIT, flagged `handbackUncertified` when the probation opened past the hold limit |
| PROBATION | same | re-validation, diagnostic only | `y - H * (-Phi * probSep)` | the coast | same statistic, logged as `info.qReval` | no decision |

Why two stages: the COAST tests read the rows against the coast and pass an
offset inside their band, some 15 to 20 m with the bound of section 9 and as
wide as the coast covariance without it. PROBATION lets a filter follow the
GNSS and runs the full monitor bank on it, with NOMINAL sensitivity, without
touching the operational solution. None
of these tests reads `KF.states`; the residual shrinking during the coast is
the estimate having no information, not a sign that the attack ended.

## 5. Gate outputs per event

| Event | Flags | `nav.state` | `nav.covar` | `kfCommand` |
|---|---|---|---|---|
| Latch | `applyCorrection`, `eventLatched`, `eventAnchorEpoch` | operational `xPost - anchor.separation` | `anchor.covariance` | none |
| Latch by the separation alone on an older window, `SS_ANCHOR_OWN` (section 19) | `applyCorrection`, `eventLatched`, `eventOwnAnchor`, `eventAnchorEpoch` (the epoch that window opened) | operational `xPost` minus that window's separation | that window's coast covariance | none |
| Latch with the CPI alarming on an axis the anchor's window is marked crept on, `CPI_ANCHOR_BEFORE` (section 20) | `applyCorrection`, `eventLatched`, `eventAnchorBefore`, `eventAnchorEpoch` (the epoch that coast started, `2 * WINDOW_LENGTH - 1` epochs back) | operational `xPost` minus the separation of the coast that started before the alarming window | that coast's covariance | none |
| Return at a latch | `applyCorrection`, `eventLatched`, `eventReturn`, `eventAnchorEpoch` (the long coast's start) | operational `xPost - longCoast.separation` | the long coast's covariance | none |
| Return in COAST | `applyCorrection`, `eventReturn`, `eventAnchorEpoch` (the long coast's start) | coasting `xPrior - longCoast.separation` | the long coast's covariance | none; the mode stays COAST, the dwell restarts |
| Probation opens | `eventProbationStarted` | none | none | `startTrial = true` |
| Veto | `eventProbationVetoed` | none | none | none |
| Commit | `applyCorrection`, `eventHandback`, `handbackUncertified` (the probation opened past the hold limit `COAST_BUDGET_EPOCHS`: re-admitted on the coast's own covariance, integrity not assured across it) | trial `xPost` | trial `PPost` | none |
| Alarm without usable anchor | `eventLatched`, `anchorMissing` | none | none | none; mode still COAST |
| Every epoch | `mode`, `ssAlarm`, `cpiAlarm`, `alarmPerAxis`, `maxProtectionLevel`, `qReval`, `dwellCount`, `coastEpochs`, `ssRatio` (SS margin per axis, alarm > 1), `ssSeparation` and `ssSigma` (the separation `d` and its `sigma_SS` per axis of the window with the largest SS margin; the margin is `|d| / (K_FALSE_ALERT sigma_SS + B)` with B the separation's `SS_NOMINAL_BIAS`, so the largest clean `|d|` of a run is the `B` the host sets), `cpiRatio` (CPI margin per axis, alarm > 1), `cpiCreepCount`, `cpiCreepEarly` and `cpiCreepLate` (of the CPI window closed on that epoch, per axis: its epochs with the reading beyond the allowance on the side that holds more of them, and the mean size of the reading over the earlier and the later half of them, m) and `anchorCrept` (the mark the anchor carries, per axis; on a latch epoch the one the coast was chosen on, section 20), `longSeparation`, `longSigma` and `longAge` (the oldest long INS coast: nav minus coast on N and E, its sigma, its age in epochs; while the GNSS is trusted the separation is the INS's own wander over the last 80 to 120 s as the GNSS corrected it), `armed` (monitors active; false during the warm-up after init), `resetInhibit` (the gate is armed, which it stays through COAST and PROBATION: the host must not apply its protective reset on the GNSS-vs-INS discrepancy; false in the warm-up and in shadow after a long gap, where the gate cannot judge), `coastBudgetExceeded` (`COAST_BUDGET_EPOCHS` of COAST and PROBATION have passed, the hold limit: the host may reset, integrity not assured; the limit alone raises it, the coast's own PL is in `nav.sigmaPosition` and frees nothing) | | `coastCov` (diagnostic) | |
| Fault telemetry | `inputFault` (non-finite input: epoch dropped, gate re-initialises on the next good epoch), `numMeasClamped` (host passed more than `MAX_MEAS` rows), `solveFault` (an S or residual covariance was not positive definite: that CPI epoch counts `xi = 0`, re-validation cannot pass) | | | |

The `nav.covar` of a latch and of a return is the coast's covariance with
the gate's sigma floors taken back out by `SPF_unfloorCov`, section 13; with
the floor lists empty it is the coast's covariance as it is.

After a commit the anchor is the committed solution (separation zero,
covariance the trial's `PPost`), the probation windows carry over, and a new
attack goes through the same cycle with no limit on the number of cycles.

## 6. Exception handlers (audit of the runtime path)

| Hazard | Where | Handling |
|---|---|---|
| `S^-1 y`, `S^-1 f` on the padded S | `SPF_cpiMonitor` | live-row variances must be positive; padding diagonal filled with the largest live variance so the matrix is non-singular; then the host's `matrixInv` (flags non-finite / singular input); a flagged epoch is dropped (`xi = 0`), `solveFault` |
| `r' S_r^-1 r` on an unusable residual covariance | `SPF_revalidation` | live-row variances must be positive, then the host's `matrixInv`; `q` must be finite and `>= 0` to pass; flagged: no pass, `solveFault` |
| `numMeas > MAX_MEAS` slicing fixed buffers | `setKfMeas`, `kfMeasFromUpdate`, `SPF_cpiMonitor`, `SPF_revalidation` | clamped at ingress and defensively at use; `numMeasClamped` |
| NaN / Inf in any input (failed host update, uninitialised `propTel`) | `SPF_gate` | `isfinite` check on every input; epoch dropped with `inputFault`, state and epoch counter reset, re-init on the next good epoch (mirrors the host's own failed-update reset) |
| `sqrt` of a negative variance (`P_C - P_KF`, `P_C`, `coastCov` diagonal) | `SPF_ssMonitor`, `SPF_protectedNav` | guarded: test reported undefined (no alarm), sigma 0 |
| division `gamma / sqrt(sigma2)` with `sigma2 = 0` (axis unobservable) | `SPF_cpiMonitor` | guarded: `xi = 0` |
| startup anchor stamped with epoch 0 (the "no anchor" sentinel) and propagated once too often | `SPF_protectedNav` | during the warm-up the anchor is re-seeded every epoch with that epoch's `(x+, P+)` and stamp, so the first armed epoch starts from a fresh anchor |
| false latch on an unconverged filter right after (re)initialisation (few rows, large P, interval matrices just reset) | `SPF_protectedNav` | warm-up arming: no window and no latch until `ARM_EPOCHS` consecutive epochs qualify (`numMeas >= REVAL_MIN_MEAS`, PL < `ARM_PL_MAX`); `info.armed` |
| `uint32` epoch differences, `uint8` counters and loop variables | all | checked: no wrap possible (`anchor.epoch <= epoch`), classes consistent |
| `REVAL_THRESHOLD_TABLE(numMeas)` index | `SPF_revalidation` | `numMeas` clamped to `MAX_MEAS` (= `CST_gnssHybrid.MAX_MEASURES`), table has 60 entries and the index is clamped to its length |

Covered by `tests/test_error_handlers.m`. On a host update flagged `failed`, pass the epoch as `numMeas = 0`, `xPost = xPrior`, `PPost = PPrior`, or set `resetRequest = true` on that call; a NaN slipping through is caught by the input check.

## 7. Deferred

- Baro-only aiding during COAST and PROBATION (vertical channel).
- Coast budget (Implementation Guide rule 4), kept as the hold limit:
  `info.coastBudgetExceeded` is raised once `COAST_BUDGET_EPOCHS` of COAST
  and PROBATION have passed, and the host may reset on it. Past the limit
  the gate re-admits as the paper does, on the coast's own covariance
  (section 9), and flags the hand-back `handbackUncertified`. The guide's
  budget on the coast's protection level, `K_MD * sigma_C > ARM_PL_MAX`,
  decides nothing. As a trigger of the re-admission it was measured and
  withdrawn: on run-wide floors it comes at 50 s against 3 m of real drift
  and would hand a 100 s step spoof to the spoofer at 70 s. As a part of
  the flag it freed the host's reset 30 to 50 s into a hold, on the
  receiver's solution, which a real attack has moved, and was taken out:
  the limit alone raises the flag. The gate does not declare dead
  reckoning itself.
- `MAX_ANCHOR_AGE` is a startup-only guard today.
- Warm-up arming: `ARM_EPOCHS` qualifying epochs (rows, a PL below
  `ARM_PL_MAX`) on which the monitors, run in shadow, would not have
  alarmed (section 10). `ARM_EPOCHS` is 10 in the repository (simulation
  references); the host runs with 120 (60 s). A row dropout pauses the
  count; a PL above `ARM_PL_MAX` or a shadow alarm restarts it.
- Outage re-arm (disarm after a long GNSS outage so re-acquisition goes
  through the warm-up): not needed on the jammed data set, where the host's
  own reset already re-initialises the gate; relevant only for outages that
  end below the host's reset limit.

## 8. The measurement noise the gate reads

The CPI normalises each epoch's innovation by S = H P H' + R and the
re-validation compares the GNSS rows with the coast through H P_C H' + R.
Both are tests against the null hypothesis, so their R is the noise the
design assumes under no spoof, not the weight the host chose for its own
update. A host that scales R up on large innovations normalises a spoof
innovation to about one sigma before the gate sees it, and a host that
drops a satellite whose range or range rate jumps between epochs (this
host: for 30 epochs) removes, at a step onset, the rows that see the step
most, for 15 s, and the same rows again for 15 s at the step back. Measured
on the vehicle data (`tools/cpiReplay`, `tools/matrixRow`): a 10 m step on
every constellation read 0.09 of the CPI threshold with the host's R and
0.30 with the nominal one (no latch either way, as designed); a 20 m step
read 0.85 with the host's R and crossed the threshold at its second epoch
with the nominal one; a 30 m step latched after 4.8 s with the host's R,
and in COAST the re-validation passed on 48 of 48 epochs with q at 0.42 of
its threshold on a nearly full row set, handing the nav back into the spoof
24 s after the latch; with the nominal R the same residuals give q near
twice the threshold. Decision: the gate's `innovationCov` and
`measNoiseCov` carry the nominal R on all the rows the host built, taken
before the host's spike handling; the host's own S and R travel beside them
(`innovationCovHost`, `measNoiseCovHost`) for the record. The host's update
keeps its scaling and its rejections. With the nominal R the gate also sees
the receiver's own events whole; on 55 minutes of the clean vehicle run the
CPI then needs an epoch floor of 8 range rows (reflections in a partial
outage read as tens of metres on a one-axis projection) and reads two
recording slips of one epoch as 16 m jumps; the real near misses stay
below 0.65 of the threshold (`tools/cpiReplay` with the mode `nominal`).

## 9. Re-admission bounded by COAST_SIGMA_MAX

Run 5 of the vehicle matrix (30 m step on every constellation, the gate
handed S with the nominal R): latch at 600.78 s, 0.8 s after onset, the
coast pure (the innovation projection stayed at 31 to 35 m), and yet the
re-validation passed on all rows at 644.87 s and the probation committed
at 658.01 s, 42 s before the spoof ended. The chi-square compares the rows
with the coast through H P_C H' + R, and the coast sigma had grown from
1.0 m at the latch to about 6 m; 30 m then reads as 1.5 sigma per row. The
probation did not veto because the trial, starting from that covariance,
absorbed 85 % of the offset in its first update, before any window was
open, and sat still afterwards. In the paper's terms the offset was inside
the protection level, about 60 m at that moment, and the recovery admits
an error within the PL. For a gate whose purpose is to keep the nav off a
spoof that is not acceptable, so the re-admission tests use the coast
covariance bounded by `COAST_SIGMA_MAX` (3 m, `STRUCT_SPF.boundCoastCov`,
a congruence scaling that keeps the matrix positive semi-definite) on the
`COAST_BOUND_STATES`, the NED position and the receiver clock bias: every
range row carries the clock, so an offset common to all rows is absorbed
by a clock variance that grows freely through the coast (run 4 of the
matrix, a 20 m D step, with the position bounded alone: the chi-square
passed on 60 % of the coast epochs and the coast CPI fell from 6 to 2
over the 100 s, the spoof held only by the CPI against the coast). With
the clock bias bounded as well the run was repeated and the chi-square
still passed on 57 % of the coast epochs: a D offset is nearly common to
all rows, and a single-direction signal of about five sigma is diluted
over the 25 degrees of freedom of the chi-square, which then sits at its
threshold. The chi-square is the paper's test and stays as a condition of
the dwell; what holds a common-mode offset is the CPI against the coast,
the directional test, at 2 to 7 times T_N on that run. The clock bound
stays for a host whose clock variance grows through the coast (the
synthetic case D of test_coastBound), and
the first probation window opens on the coast with that covariance so the
trial's first update counts. With 5 m range rows the re-validation then
refuses any offset above about 24 m for as long as it lasts, the probation
vetoes a trial that jumps by more than k_FA sigma_SS + B, about 17 m, and
clean GNSS is still re-admitted after a real coast whose drift stays below
those figures, two to three minutes on this INS. Beyond that the gate
stays in COAST until the hold limit `COAST_BUDGET_EPOCHS`; past it the
re-validation and the probation's windows run on the unbounded P_C and
the CPI against the coast is no longer a condition, the paper's
recovery, so a GNSS within that covariance is re-admitted through the
normal dwell and probation, the hand-back flagged `handbackUncertified`
when the probation opened past the limit, and one outside it stays
refused (measured on the long run: a followed 0.3 m/s drag whose 30 m
step back latched left the clean GNSS refused to the end, the nav
INS-only and 1.5 km off after 15 minutes; the limit bounds that loss to
the drift over its length). Offsets
below about 17 m would still be admitted by the chi-square, which is one
epoch at a time at 1e-3 on all rows, while the CPI latches from about
20 m. So the dwell also requires the CPI statistic of the innovations
against the coast over the last N epochs (the pool's windows, S with the
bounded covariance, a zero increment so the SS stays silent, B and T_N as
in NOMINAL) to stay below T_N: GNSS the monitors would latch on is not
re-admitted. With 5 m range rows and the allowance B of that run this refuses offsets from
about 14 m, below what the gate detects, and admits clean GNSS after a
real coast whose drift stays below about 13 m, some 100 s on this INS;
beyond that the gate stays in COAST until the hold limit, then re-admits as above.
The CPI margin is logged through the coast (cpiRatio), so the plots show
how far the coast is from re-admission.

The dwell and the CPI's window have one length, `REVAL_DWELL_REQUIRED`
and `WINDOW_LENGTH` both 10, and the dwell must not be set shorter. At a
latch the gate closes every window. The first window against the coast
opens on the first COAST epoch and closes on the tenth, the epoch on
which a dwell that passed from the start would be complete: its verdict
comes in time, with no epoch to spare, and a shorter dwell would open a
probation before the CPI has spoken. Through those nine epochs the
logged CPI margin is zero, which says that no window closed, not that
the GNSS agrees with the coast. Measured on the 20 m north step of the
matrix: the chi-square passed from the first COAST epoch and on two
epochs of three through the hold, the dwell stood at 9 on the ninth
epoch, the first window closed on the tenth at twice T_N and reset it,
and the CPI against the coast held the step at 2 to 6 times T_N to its
end.

## 10. Arming on the monitors' silence

On every vehicle run the gate latched at 83.1 s, 7 s after it armed, on
the start transient of 82.6 to 84.6 s (both constellations 12 m off for
five epochs while the heading was still 4 degrees off; it converges at the
first manoeuvre near 200 s). The host's alignment flag is true from the
start and cannot carry the heading, so `navActive` cannot hold the gate
off, and a longer `ARM_EPOCHS` would be tied to this trajectory. The
monitors therefore run in shadow through the warm-up: windows open and
close as in NOMINAL, the margins are logged (the grey part of the plots),
nothing latches and the alarm flags stay down, and a shadow alarm restarts
the arming count. The gate arms only after `ARM_EPOCHS` epochs on which it
would not have alarmed, whatever the cause of a transient, and the pool
carries over into NOMINAL so the first windows after the arming are
already old. On this data the 83 s transient restarts the count and the
gate arms near 143 s; the manoeuvre at 200 s alarmed in no run.

## 11. The host's spike filter and the gate

The host drops a satellite for 30 epochs (15 s) when its range or range
rate jumps between consecutive epochs beyond a limit. It runs on the raw
measurements, before the innovation, in every mode. For the gate this
means: a ramp that keeps the range rate inside the limit does not trip
it, and the gate sees every row; a faster ramp trips it at its onset on
the satellites whose line of sight projects it most, as a step does
(measured on the 3 m/s drag of section 20: from the first epoch of the
drag the gate was handed 13 of its 29 rows or fewer for 10.5 s, read 13
to 17 m on the drag's axis where the rows left, fitted with their clocks
free, put 24 to 31 m, with the CPI between 0.03 and 0.34, and alarmed
within a second of the rows' return; an earlier wording here said a ramp
never trips it, written before a fast ramp was measured);
at a step onset the satellites whose line of sight projects the step most
are gone for 15 s and come back carrying the spoof, which the gate then
reads whole (run 5: 6 range rows at the first spoofed epoch, 14 again
from 618 s); at the step back the same happens to the clean rows, so a
hand-back comes about 15 to 20 s after the spoof ends (13.6 and 18.5 s
measured). The one risk is inside those 15 s in COAST: the chi-square
runs on the rows that saw the step least and can pass on a spoofed epoch
(one isolated pass at 604.30 s in three runs); the dwell of ten
consecutive passes and the CPI against the coast cover it. The gate takes
the rows as the host gives them. That passing the dropped rows as well
is not needed was concluded on steps, which the rows left still carry.
The fast ramp says otherwise: its latch 11.4 s into the drag is the
rows' absence, and the anchor that started inside the drag follows from
it (section 20). Whether the host hands the gate the rows of the
satellites it drops, unused in its own update, is open and the host's
to weigh.

## 12. The return path

Run 5 of the vehicle matrix, a 0.3 m/s east ramp for 100 s: followed, as
every ramp below about 3.6 m/s is on this host (1.5 m per 5 s window
against a gate near 18 m, an innovation offset of the rate times the 3 s
filter lag under the deadband), 30 m by the end. At the step back the
gate latched, 2 s later on the rows the spike filter had left, and the
bound refused the clean GNSS for the rest of the run: the coast, which
had inherited the ramp's velocity, moved away at 0.3 m/s, 57 m by the end.
"The GNSS is 30 m from the nav" reads both as a spoof that has jumped and
as a spoof that has ended; the paper re-admits both after about 60 s, the
bound refuses both. The inertial sensors tell them apart: in a followed
spoof the nav has wandered from where the INS alone would have carried it
over the last minutes, and the returning GNSS lands on that INS coast
within its drift (7 to 11 m over two minutes on this host); an onset lands
away from both the nav and the INS coast, and the nav had not wandered.

The gate therefore keeps `RETURN_BANK` long INS-only coasts beside the
anchor (host solution minus a coast, propagated as the anchor is, started
in turn every `RETURN_RESTART` epochs so that the oldest spans 80 to 120 s;
they start with the arming and again after a return and a hand-back). At
a latch, and on every COAST epoch with rows (the clean GNSS reaches the
gate only once the spike filter has released its rows, and a followed drag
can end while the gate already coasts on a later onset), it reads the
position the rows ask for, the CPI projection with the full S, against the
oldest long coast: a return when the nav before the event (the anchor at
a latch, so that a latch a few epochs late still reads right; the coasting
nav in COAST) had wandered from it horizontally by more than the yardstick
and the GNSS lands within the yardstick of it, the yardstick being that
coast's own horizontal protection level at its age, `K_MISSED_DETECTION *
sigma_long + B` from the long coast's covariance, never below
`RETURN_WANDER` / `RETURN_RADIUS` (`returnYardstick` in the telemetry). On a return the nav is corrected back to the long
coast, velocity included (`nav.applyCorrection`, in COAST relative to the
coasting KF), the coast's uncertainty becomes that coast's own and is the
floor of the bound (`boundCoastCov(P_C, sigmaLatch)`: no sigma above the
larger of `COAST_SIGMA_MAX` and the coast's sigma at the latch), so the
clean GNSS re-validates and the hand-back follows in about 15 s. The first
probation window keeps the short bound whatever opened the probation, so a
trial that jumps more than about 20 m is still vetoed. Otherwise nothing
changes: an onset latches on the anchor as before, and the long coasts
follow the nav through the correction.

The two floors, 15 m, sit below the smallest step the gate latches on
(about 20 m), so no onset qualifies through them; the yardstick above
them keeps the INS's own drift out. Fixed radii alone were not enough:
sized above a two-minute INS drift of 7 to 11 m, they met a vehicle whose
long coast drifted 15 m in 100 s, where a 20 m onset landed 15 m from that
coast while the nav had wandered 15 m from it, read as a return, loosened
the re-validation to the long coast's own uncertainty and handed the nav
to the spoofer (the matrix on the long run, step N 20 m). With the
yardstick the return path reaches only followed spoofs larger than the
INS's own drift uncertainty at that age, so its reach is the IMU's grade
through `sigma_long`; a smaller followed spoof that ends with a latch is
held on the clean GNSS until the hold limit, where the paper's recovery
re-admits it, flagged. What a spoofer can get
through the door is a hand-back within the yardstick of the long coast,
after a drag of at least the yardstick the spoofer could make anyway, and
the first window caps the probation's jump. Vertical returns are not
read (the GLONASS clock-height pattern reads 7 to 11 m on single epochs
in D); a ramp longer than the horizon has its last two minutes undone and
the rest must fit the loosened re-admission; an INS drift beyond 15 m in
two minutes makes the gate miss a return, which is the stranding of
before, not a new failure. `test_coastBound` cases E and G hold a
followed ramp's end and a drag-then-step's end on the synthetic host.

## 13. The gate's own coast covariance

Every gate threshold is k times a coast sigma: the separation gate, the
protection level, the re-validation's S, the long
coasts' covariance that floors the bound after a return. Until now the
gate propagated its coasts with the host's accumQ, and the host's Q is a
filter tuning: inflated to keep the filter responsive under the GNSS, it
overstated the drift of an INS-only coast about three times in sigma on
the vehicle host (section 9, `tools/coastDriftCheck`), which is why the
re-admission had to be bounded by hand and why the budget flag, which
then rose with the coast's protection level, came at 68 s. The IMU model was then brought to the datasheet and its Allan plots
(`tools/imuModelCheck`, `tools/imuModelTerms`), and the host's Q to the
sensor on the attitude and bias blocks with its remaining terms named
(the position block for the receiver's 0.11 s offset, the horizontal
velocity for the heading's unobserved drift on a wheeled vehicle). What
the host cannot give up, the gate does not need: it builds its own Q.

With `COAST_Q_DATASHEET` the gate replaces accumQ, once per epoch and for
every coast it propagates, by `SPF_coastQ`: on the inertial states the
datasheet, the velocity from the VRW, the attitude from the ARW, the two
bias blocks from their in-run stability read as a walk over a coast plus
their bias walk, the position block without noise of its own, integrated
over the interval the host's accumPhi covers as dt/2 (Phi Qc Phi' + Qc);
on every other state, clock, pressure, GNSS states, the host's accumQ as
it comes. The host's propTel is unchanged on the wire; the host sets the
flag and the `IMU_*` and `COAST_*_STATES` constants in its CST_spfParam,
the states in its own layout. At two minutes the velocity block alone then
contributes 0.2 m of position sigma where the host's tuning gave 23 m,
and the coast sigma is the sensor's: about 5 m from the ARW plus what the
filter's errors at the latch grow into.

Those errors at the latch are the other half, and the host's P does not
state them honestly on every state: on a wheeled vehicle without heading
aiding the heading is unobserved on straight legs and drifts a degree in
a quarter of an hour with a P of 0.03 degree (`tools/navConsistency`,
the heading row at 0.1 with the mean out; the tilt and the horizontal
velocity at 0.4 through the turns). The gate therefore reads the host's P
through `COAST_SIGMA_FLOOR_STATES / _VALUES`: the listed diagonals are
raised to the sigma the consistency read measured, once per epoch on
kfMeas.postCov, before the P starts a window, an anchor or a long coast
and before the separation test subtracts it, so the floor cancels in the
separation and only its growth through the dynamics remains. At a commit
the host takes its own P back, not the floored one. The lists are empty in
the repository; a host whose P reads consistent leaves them empty.

The order of honesty is therefore: the sensor from its datasheet and its
Allan plots, the host's Q from the sensor plus named terms, the gate's
coasts from the sensor, and the host's P floored where its own
consistency read says so. `test_coastQ` checks the Q against the formula
and the floor against its definition; the test references, run with the
flag off and empty floors, stand unchanged.

The floors are the gate's instrument for its own tests, not a tuning of
the host's filter, and the commit already kept them out of it. A latch and
a return did not: the covariance they hand over is a coast's, every coast
starts from the floored P, and the host takes that covariance as its own.
Measured on the vehicle host, on a clean run with radio interference and
two short holds by the CPI, against the same run with the gate's decisions
not applied: to the first latch the two filters carry the same sigmas to
the third digit; at the latch epoch every floored state of the filter with
the gate stands on its floor, the sensor biases, the tilt and the heading
several times the filter's own sigmas; through the hold the filter runs on
by itself, as in its inertial mode; the hand-back's updates bring the tilt
and the heading most of the way back, the horizontal accelerometer biases
and the gyro biases hardly, and those sigmas then stand for minutes. A
filter moves an estimate by how unsure it is of it: at the next manoeuvre,
on disturbed GNSS, the filter with the gate learned its biases anew and
its estimates were thrown several times as far as the other filter's,
which showed as tilt in the outage that followed. A latch had re-tuned
the host's filter, which no decision asked for.

Decision: the covariance handed over at a latch and at a return is the
coast's with the floors taken back out, by `SPF_unfloorCov`. On every
floored state the host carries below its floor, the variance the floor
adds to the host's own of that epoch, floor^2 - P, is taken off the
coast's variance, the row and the column of the state scaled by
congruence, so that the matrix stays a covariance and the cross terms
follow: what the host takes is its own variance and what the coast grew
by over its age. A state at or above its floor and a state without one
pass as they came, no variance goes below the host's own, and the host's
own P at a commit passes unchanged. The scaling gives the sigmas back but
leaves the links between floored states at the coast's, weaker than the
host's own, which the filter builds up again from its updates; the exact
way, a second covariance without floors carried along every coast, would
double the gate's work each epoch. The gate's own coast covariance stays
as it is, so the separation, the re-validation, the CPI against the
coast, the bound and the return read what they read before: no threshold
moves, and a hold runs as before up to the probation, the host's state
there not depending on its covariance. From the probation on the trial
starts from the host's own sigmas where it started from the floors.
`test_unfloorCov` checks the function against its definition and, through
the gate with floors on the path, that the host takes its own sigmas at
a latch while the gate's sigma of the hold keeps the floor, that the
hand-back gives the trial's own P, and that a host which keeps its own P
at the latch is held the same epochs; with empty lists the covariance
handed over is the coast's, so the test references stand.

## 14. The monitors' S carries the gate's covariance

Two latches survived on the clean 2000 s run with the allowance B and the
floors in, at 446 s on D and at 1262 s on E, and the host's R was scaled
on neither (`tools/measNoiseCheck`; `tools/cpiReplay` with the mode
`host` reads the same sums): what the gate reads is the host's S with
the nominal R, normalised by the host's P, and the host's P is honest
about the clock only right after a gap. At 446 s two satellites dropped
and the clock shift of both systems stepped by 16 m together for two
epochs, back by 447 s, a common mode the CPI projection, holding the
clocks at the host's P after seven minutes of aiding, read as 26 m on D;
with the clocks free the rows put the shift at 1.4 m. A 58 m step at
322 s, right after a gap, latched nothing, because the host's clock P had
grown there. At 1262 s the rows agreed on a 16 m east shift of their own
solution while the nav sat 9 m east of the truth: a real disagreement,
held in the innovations for nine epochs by a host that takes about a
tenth of it per epoch.

Decision: the S the monitors read is the host's S plus H dP H'
(`SPF_floorInnovCov`), dP the increase of the floored P over the host's
on every state (`COAST_SIGMA_FLOOR_*`) and, on the receiver clock bias
states (`CPI_CLOCK_STATES`), the variance of `CPI_CLOCK_SIGMA` over the
host's. It is applied once per epoch at the top of the gate, so the CPI
in NOMINAL and the monitors on the trial in PROBATION read it, and to
the S the CPI against the coast reads in COAST; the re-validation keeps
the bounded clock of section 9, since a vertical spoof is mostly a
common mode and must not be re-admitted. A shift common to every range
is a clock by definition: with the clock free the projection reads the
position shift the rows agree on, the same quantity at every epoch of
every run, where before it read a common mode as position by a share
that followed the aiding history. That share is sigma^2 over sigma^2 +
R / n, the rows' own clock resolution: 56 % at the host's 2 m, 89 % at
5 m, 97 % at 10 m, 99.7 % at 30 m; above ten times
sqrt(R_range / REVAL_MIN_MEAS) the value is immaterial, 25 m with 5 m
rows and four of them, 30 m for the host, and no run is involved in it.
The host lists one clock bias state per constellation it ranges on
([16 18 21] in its layout): each system's rows carry their own column,
so a floor on one system alone would still read the other's common mode
as position; a state whose rows are absent adds nothing, and the clock
drift states belong to the rate rows and stay out. The same holds for
`COAST_BOUND_STATES` of section 9, which bounds one clock per
constellation on such a host.

Measured on the clean run (`tools/cpiReplay` with the floors as its
ninth argument): the two windows read 0.81 and 0.00 against 1.42 and
1.84, no other window rises, the sigma of the reading goes from 2.84,
2.31, 2.26 m to 3.92, 3.37, 5.47 m on N, E, D, and the offset one window
latches on rises with it: by 2 m on the horizontal axes and 7 m on the
vertical, where the clock and the altitude share a signature and the SS
and the baro row keep the vertical. The
repository leaves the clock states empty and the sigma at 0, and the
floor lists empty, so the references stand; `test_floorInnovCov` checks
the matrix against its formula and the two CPI readings, a clock jump
and a position step.

## 15. The monitors return to shadow above the protection level limit

On the long vehicle run the receiver is gone for 450 s (2400 to 2850 s).
The INS drifts 383 m north and 328 m east in the gap, the heading being
2.5 degrees off, while the host's position sigma reaches about 25 m and
the protection level passes 100 m for 342 s (`coastBudgetExceeded` on
684 epochs, as the flag then was). At the reacquisition the first window reads the 350 m jump
at 14 sigma on N and latches (`tools/matrixRow`: CPI 2.77 at 2870.48 s).
The run was in shadow, so the host went on updating and the gate's coast
was the host's own prior, back on the GNSS: the re-validation then read
the host's innovations, 0.49 of its threshold on 31 rows once the spike
filter released them, and handed back at 2905.52 s. An acting gate would
have held the nav on the drifted INS, 500 m from the truth, and the
re-validation against that coast would have failed until the hold
limit, where the paper's recovery re-admits the GNSS, flagged.

The arming rule already says what the gate can certify: the monitors arm
only when the protection level is below `ARM_PL_MAX`, because above it
the INS-only solution cannot judge the GNSS. Arming was sticky, so a gap
in which the PL passes the limit left the monitors armed on a solution
they could not judge. Decision: on an armed NOMINAL epoch whose
protection level exceeds `ARM_PL_MAX` the monitors return to shadow, the
count from zero, exactly as after a re-initialisation; the windows and
margins go on being logged, nothing latches, a shadow alarm restarts the
count, and the gate re-arms after `ARM_EPOCHS` qualifying epochs on the
re-converged host. `info.armed` says so through the gap and for the
60 s after it, which is the honest statement: after a gap that long the
INS cannot certify the first fix, and a spoofer who jams and then
transmits is met by the host's own filter, not by a coast that is 500 m
wrong. `test_shadowArm` case D: a gap long enough for the PL to pass the
limit disarms the monitors, an 80 m jump at the reacquisition raises no
latch, the gate re-arms `ARM_EPOCHS` epochs after the last shadow alarm
and a 30 m step afterwards latches within two epochs. No constant was
added.

## 16. The host's R rule and the row screen

What the records showed (long run, the braking before the tunnel at 2355
to 2396 s, and the quiet legs at 1000 to 1500 s). The host's measurement
setup sets each row's R from the row's misclosure against the filter:
nominal within one nominal sigma, the misclosure squared above it, a cap
at three sigma on the ranges and at fifteen on the range rates. Read from
the records with both R on them (`updateStepCheck`, `dopplerCheck`): the
state takes exactly the Kalman step for the R the gain is built with, and
the covariance is updated with the same R, so the host is a consistent
filter, but two to seven times slower than the nominal R would make it,
and slowest where the INS is most wrong. A row that disagrees with the
filter by more than one sigma is weighted down until it counts as one
sigma, so the filter never experiences a disagreement larger than one
sigma on any row and corrects an error at the rate of a one-sigma
innovation whatever its size. In the braking, 35 to 9 m/s under 21 mrad
of heading error, the honest Doppler rows sat at four to six sigma, were
weighted down 25 to 42 times, and the north velocity error grew to
0.55 m/s, the heading error times the speed lost, against fifteen rows
that pointed at it every epoch. The manoeuvres that should correct a
heading are where the rule bites hardest; with the heading and gyro bias
process noise small, P shrinks over the hour to 0.34 mrad against a 21 mrad
error. The lock-in is these two together, both in the host.

The rule confuses two things that need opposite treatment. One row
disagreeing with the other rows is an outlier, multipath, a cycle slip, a
bad satellite, and deserves to be weighted down or dropped. The rows
agreeing among themselves and disagreeing with the filter together are the
filter's own error, or under attack a spoof, and must pass at full weight:
following consistent rows is the host's job, deciding whether they are
honest is the gate's, and the gate reads the nominal R by design (sections
11 and 14, `STRUCT_SPF.setKfMeasBoth`).

Two steps, in order. First, constants only: the host's thresholds moved
from one to three nominal sigma and the caps brought down to meet them, so
the rule reads nominal weight within three sigma of the filter and a ninth
beyond, on both row types. That restores the quiet legs and bounds the loss
in a manoeuvre; it still cannot tell an outlier from a filter error.
Second, when the manoeuvres still come up short, `SPF_rowScreen`: the rows
of each type fitted alone, ranges to a position shift and one clock per
constellation, range rates to a velocity and one drift per constellation,
the worst row beyond `SCREEN_K` (3) times its residual's own sigma dropped
(the standardised residual of Baarda's w-test, so a low satellite that
pulls the fit toward itself is judged on what it hides), the fit repeated
while a row of redundancy remains; kept rows at the nominal R whatever
their misclosure, dropped rows at the nominal R times `DROP_FACTOR`. It is
one call in the host's measurement setup after the rows are assembled and
before the pressure row, with the loops left as they are; the host's
override keeps its own branch. The same screen is the row screen of
`cpiReplay`. `test_rowScreen`: a 60 m single row dropped; a 40 m row on a
10 degree satellite dropped behind an 80 m one; 20 m and 0.5 m/s on every
row, five sigma against the filter, nothing dropped and every row nominal;
a 30 m jump on one constellation read as its clock; no redundancy, no
decision; the override untouched.

## 17. The Doppler episode screen

What the records showed (long run, against the reference). The receiver's
Doppler goes wrong on every row at once under strong transient dynamics:
at the bend before the tunnel the rows sat 0.4 to 0.5 m/s from the
reference for 20 s, the error turning from east to north with the heading,
and the hour holds 36 such episodes of 1.5 to 7 s, most in the urban
stretches, one 40 s stretch with the rows reversing by 0.4 m/s every epoch.
No consensus test can see them, since the rows agree among themselves, and
the row screen of section 16 passes them by construction. The filter
believed the portal and put the disagreement on the tilt, and the tilt is
most of what the 475 s coast integrated into the coast error of runs 9 and
10. With the heading brought down by the process-noise changes, this one
receiver fault is what is left of that error.

The screen (`SPF_dopplerScreen`). The host's innovation is total-state,
predicted minus measured minus H times the prior error state, so the
velocity the rows are measured against is the mechanisation velocity less
the prior state's velocity, and that difference does not move at a
feedback: a hand-over moves the mechanisation and the state by the same
amount. The range-rate rows are fitted alone to a velocity and one clock
drift per constellation, and the velocity they say, that difference less
the fit, is held against a coast that follows the change of the same
difference every epoch with the previous update's own step added back,
which is the IMU's increment less the error growth the filter's model
expects; no hand-over enters and nothing is assumed about how the
mechanisation applies one. Every accepted epoch re-anchors the coast on the rows
through a slow filter, a tenth of the difference, so the anchor is the
recent honest rows and not one epoch, and a slow drift of the rows passes
by design. The tolerance is the floor, 0.2 m/s, grown with the time the
coast has run on the IMU alone, 0.005 m/s per second for the tilt and bias
drift, and with a 5 mrad heading error on the speed change since the
anchor. Two consecutive epochs beyond it start an episode; while it lasts
the rows are held out and the coast runs on the IMU; four consecutive
epochs back within the tolerance end it, plus one more for every ten
epochs the rows have been out, so rows that were wrong for long must agree
for longer; the coast is kept at a release, so rows that came only half
way back are flagged again at once. The IMU alone carries the coast for
forty epochs, flagged or without rows alike. At forty epochs of a hold the
episode is closed and the coast is re-anchored on the filter's own
velocity, nav less prior, which has run without the range-rate rows for
the whole hold and carries the ranges' aiding, a Doppler-free second
opinion the pure-IMU coast is not; the tolerance is kept as grown, so rows
within it are accepted again and rows still beyond it start a new episode,
and a long fault is held out for as long as the filter's velocity
disagrees with it. After forty epochs without rows the coast is lost and
the next rows anchor it afresh, so a tunnel does not leave a coast metres
per second off to flag the honest rows at its exit. The end of an episode
is a return to the coast, and nothing fires there. With the two rules in,
run 10's records read 18.7 percent of the Doppler flagged, 77 false flags
in 12 runs and 318 release tails against 31.6 percent, 531 and 501 before,
every episode caught; the anchor's share was then set from the same
records, a twentieth, a tenth and three twentieths giving 1041, 903 and
896 flagged epochs with 40, 40 and 39 episodes caught, so a tenth, the
largest share that loses none.

Run 11, the first with the screen in the host. The host caught the portal,
its three episodes flagged at 83, 100 and 100 percent in its own log, and
the coast came out at 950 m north and 500 m east against 1033 and 487 in
runs 9 and 10. So the portal Doppler was not what set the tilt at the
tunnel entry; what is left is the filter's own tilt accuracy, 0.03 to 0.05
degrees by its pitch and roll sigma, and 0.04 degrees over 475 s is 800 to
1000 m on its own. That coast moves only with a better tilt before the
entry or with motion information inside the tunnel, for a land vehicle the
non-holonomic constraints or an odometer, a host design question outside
the screen. The screen itself held 60 percent of the Doppler in the host
against 17 for the emulation on the same records, and the heading wandered
to 0.7 degrees mid-run with the filter starved of rows. Where host and
emulation judged the same epoch they agreed to 0.01 m/s, so the inputs
were right; the difference was the epoch they refused to judge. The host
fits only when the rate rows outnumber the unknowns, three velocity axes
plus one drift per constellation present, seven rows with three
constellations, while the emulation fitted with four; in the urban
stretches the host left many epochs unjudged, and an episode in progress
then stood with its hold frozen, since the hold advanced only on judged
epochs, so holds that should end in 20 s ran for as long as the rows stayed
few. Hence: the hold is time, advancing on every call while an episode is
on, judged or not, with the hold limit and its re-anchor applying on an
unjudged call too, since the re-anchor needs no rows; an unjudged call
neither confirms nor releases; and the emulation fits under the host's
redundancy rule, so it reproduces the host instead of flattering it. Under
that rule run 11's records read 15.9 percent flagged, 21 false flags in 6
runs and 260 release tails, 42 of 42 episodes caught, the number to expect
once the hold is time.

What run 11 settled about the coast. The horizontal acceleration error at
the tunnel entry, the slope of the velocity error over the first 40 s of
the coast, is the same in runs 10 and 11 to a few percent, about 0.009 m/s²
in the coast's direction: holding the portal out did not move it, so the
residual is systematic and the portal was the wrong suspect. It is tilt,
inside the filter's own sigma, and its source is the yaw-rate slope the
rows have carried from the start, about 0.4 m per rad/s: in every turn the
rows are 0.2 to 0.3 m/s off the same way in the body frame, which the
filter believes and puts into tilt, the bias steps at hard turns being its
signature. The host's own log of its lever-arm term shows the term formed
from a real rate, so the slope is not an uncompensated arm; the other thing
with that signature is a pairing latency, whose error in a turn is the
centripetal acceleration times the latency, and the time-pairing read has
given 30 ms on every run, which at 15 m/s is 0.45 m per rad/s. The two
part with speed, an arm's slope constant, a latency's in proportion, and
the tool reads them jointly against the reference. On run 11 the across
slope read the same at 6 and at 11 m/s, a point offset and not a latency,
and a ten-minute replay with the arm input at zero gave the arm as the data
see it: the configured length to within a few centimetres, the direction
7 degrees off in the IMU's horizontal axes, the antenna 0.3 m less to one
side than the drawing says, by the host's own view and against the
reference alike. The residual run 11 carried against the reference, 0.36 m
per rad/s, is that geometry difference; the host's own view of it, 0.55 m,
is inflated by the filter's response in turns, as the synthetic had shown;
and the 30 ms the time-pairing read gave on every run was this residual
arm, since an arm under a centripetal acceleration reads as a latency of
its length over the speed, which the zero-arm replay confirmed by reading
150 ms for 2.47 m. A transient episode the screen holds out; a consistent
error at every turn no screen can, and that fix is the arm's components in
the IMU's axes, from the data for the next run and from a survey of the
mounting for the product. The two coast forms,
compared on run 11 with the hand-over logged, read 0.0053 against
0.0052 m/s per epoch and 21 against 5 false flags in the hour, so the host
function stays on the update's step. The
flag is one input to the measurement setup: the range-rate rows' R goes to
the host's maximum while it is on, the layout stays, the ranges and the
pressure row update as before, and the gate reads every row at the nominal
R, as for the host's own reject (section 11). A wrong Doppler row in a
turn does not help the heading, it damages it; in an honest turn the rows
and the IMU agree and nothing is flagged, so the heading keeps the turns.

Emulated offline on run 10 (`dopplerEpisodeCheck`, the same logic on the
records and the run; this first form took the nav velocity alone and the
host's velocity correction from a log): all 36 episodes caught, the portal
half a second after the rows leave the reference and held to the tunnel;
false flags 1.2 percent of the hour's Doppler, release tails 4 percent,
and 5 percent in the band where the rows are 0.15 to 0.25 m/s off, which
the screen holds out and the scoring counts as neither clean nor wrong.
That emulation needed four reads on its inputs before it could be
trusted, each a tool option now: a lever-arm term in the rows' velocity,
the reference point's own offset from the IMU, how much of the host's
velocity correction the logged velocity carries and when, and the time
pairing of the rows, which is sound. The total-state form above reads the
prior and the update's step from the records and needs no correction log;
the third read becomes a check, the share of the state left in the
increment, which is zero when the mechanisation takes the whole hand-over
and the prior is the state the rows were predicted with. In the host the
screen reads the mechanisation velocity, the prior and the update's step
directly and needs none of the reads.

Run 10 under the total-state form, no correction log: every one of 40
episodes caught, the portal half a second after the rows leave the
reference; the hand-over cancels on the quiet epochs, the share of the
state left in the increment reading 0.001, so the mechanisation takes the
whole hand-over and the delivery question is closed. But 31.6 percent of
the Doppler flagged, false flags 531 epochs in 35 runs of 10 to 20 s and
release tails 501, against 1.2 and 4 percent under the first form. Runs of
that length are sparse steps in nav minus prior that the trimmed share
read does not see, and the suspect is a feedback branch in which the state
loses more than the mechanisation receives, so the difference steps by
what was lost and not taken. The tool now classes every epoch by the
state's loss between an update and the next prior, as a share of the
posterior, and reads per class how much of the loss the nav took; a class
that lost more than the nav took is named LOSS NOT TAKEN, and the per-epoch
table carries the loss and the increment's error. The read on run 10:
no class lost more than the nav took, the limited branch included, so the
host function's increment from the update's step is exact at every epoch,
and the increment's error against the reference is 0.001 to 0.006 m/s per
epoch through the false-flag runs. The cost is plain IMU coast drift: the
rows sat in the grey band from 468 s, the coast lost its anchor and ran on
the IMU alone for 27 s, arrived 0.27 m/s off, and from 498 s, the rows
clean again, drifted on at about the tolerance's own growth rate, so the
flags lasted to 545 s. The tool now carries the coast's own error against
the reference as a table column and reads its drift rate over every
flagged stretch of 10 epochs or more against DRIFT_RATE. On run 10 that
drift reads a median near zero over the 50 long holds, which mostly sit on
true episodes where the coast is right, a 90th percentile of 0.006 and a
worst of 0.013 m/s per second, and the table through 465 to 500 s shows
the mechanism: the anchor filter at a twentieth followed a drifting IMU with a
standing lag of the drift per epoch over ALPHA, about 0.1 m/s there, a
21-epoch stretch without rows then adds 0.12, and the clean rows that
return sit 0.36 from the coast while the tolerance has grown to 0.21. Two
constants are undersized for this IMU in these stretches, not the design:
ALPHA, which at 0.15 brings the standing lag to about 0.03, and DRIFT_RATE,
which at 0.010 covers the 90th percentile with margin; the floor can stay.
The variants on the records said otherwise: ALPHA 0.15 took the false
flags from 531 to 422 and lost one small episode, DRIFT_RATE 0.010 changed
nothing, since a tolerance growing at the coast's own drift rate never
catches a coast that starts 0.24 off, and a floor of 0.25 dropped the
portal's coverage to 40 percent, which settles the floor at 0.2. The
attribution of the false runs then gave the real shape: the coast error at
the runs' start had a median of 2.98 m/s, the twelve early runs all under
0.4, so the other 23 were the hour after the tunnel, where a coast carried
blind for 475 s was metres per second off and flagged the honest rows at
the exit for the rest of the run; the first form had hidden this, its rows'
velocity carrying the state and so looking like the nav itself after the
tunnel. Hence the two rules above, the blind limit and the re-anchor on
the filter's own velocity at the hold limit, both from quantities the
screen already has; on run 10's records, where the filter did use the
rows, the emulation of the second shows its best case, and run 11 shows
the real one. The same read, on the epochs without rows,
gives the real error growth as 1.47 times what the filter's model expects,
so the total-state coast, which removes the modelled part, is the better
of the two forms by a factor of three. The other coast form is
in the tool for the comparison on
the first run that logs the hand-over: the rows' velocity total-state in
both, the increment either from the prior and the step or from the
mechanisation's change plus the correction it applied, the two differing
by the error growth the filter's model expects between updates, with one
line giving each coast's error against the reference; the smaller decides
which the host function takes, and if it is the hand-over the host passes
the applied velocity correction in place of the update's step. Open: the
loss read on run 10; that comparison; the floor, left at 0.2 for the first
run with the screen; the reversing stretch at 304 to 344 s, a receiver
behaviour to look at in its raw output.

## 18. The altitude cross-check

What it is for. A receiver computes its position from the signals it
tracks, so under a real attack its own altitude sits at the spoofed
height. The pressure altitude is the one height reference a spoofer of
the GNSS signals cannot touch. `SPF_altCheck` is a function for the host,
beside the gate and not inside it: it reads the receiver's altitude
against the pressure altitude and returns two flags as telemetry. It sees
an attack only through its vertical part; a spoof that keeps the height
true is invisible to it. The gate's own vertical floor is the 21.7 m of
section 14 for one window and above 30 m on a host run, so a second
vertical reading that does not go through the filter has its place.

Why the difference itself is a poor statistic. The pressure altitude is
the height in a standard atmosphere, the receiver's a geometric one. The
two differ by about 8 m per hPa of surface pressure off the standard, by
about 4 % of the height per 10 K off the standard temperature, and by up
to 107 m of geoid when the receiver gives a height above the ellipsoid;
no datasheet of the pressure sensor changes this, a typical sensor being
right to a hPa while the weather moves the difference by hundreds of
metres. A limit on the difference therefore has to be loose,
`ABS_BASE + ABS_SLOPE` times the pressure altitude, 440 m and a tenth of
the height here, the geoid and 40 hPa at 8.3 m per hPa and a temperature
25 K off. It is kept as the second flag because it needs no history: it
is the only test that can see a spoof already on at start-up or placed at
a reset.

The change test. What a spoof moves is the difference in time, and the
difference also moves by itself: with the height through the temperature
error, 4.8 m/s at a sink of 120 m/s in an atmosphere 4 % off, and with
the sink rate through the time between the two samples. A filter on the
change alone flags every descent. So the difference is held against a
calibration of three terms learned while the two agree, a Kalman filter
of the offset at the present height, its slope with height and what goes
with the sink rate. The height change and the sink come from the
pressure altitude's earlier samples, and both are taken as zero while
the sink is within three sigma of what the noise alone gives its
smoothed rate: a regressor made of noise is read as a slope, minus one
when it holds the current sample, and with the earlier ones still 375 m
per km after an hour of level flight, after which a descent of 500 m was
flagged in 140 of 200 clean flights. The scatter is read from the
sample-to-sample changes of the difference as a median absolute
deviation, so it follows a noisy phase within half a window and a jump
does not move it; with fewer changes than a window it is not read below
its starting value. The statistic is the median of the last
`WINDOW_LENGTH` innovations against the article's separation gate,
`K_FALSE_ALERT` times its sigma plus the allowance B: a shift moves the
median, a burst of noise does not. Three epochs over the gate set the
flag, ten judged epochs under it clear it. The calibration learns on
epochs that are not flagged, with the window median under its gate and
the sample within three sigma of that median: a single wild sample is
refused, and a shift the median confirms and the gate cannot call one is
learned. With the sample held against zero instead, a calibration that
started badly in a dive refused every later sample and ended the flight
frozen, hundreds of metres off, silent and still marked as armed.

The flag is an event, not a state. While the calibration is frozen its
variance grows, with time on a level leg and with the height crossed in a
descent, and the gate with it; when the gate has grown past the shift
the flag clears and the shift is learned in full. On a level leg a jump
of J metres that stays is flagged for about (J / K)^2 / `Q_OFFSET`
seconds, a minute and a half for 10 m and 13 minutes for 30 m; in a
descent of 120 m/s for 6 to 34 s, 60 to 400 m. A host that must act for
longer latches the flag itself and clears it with `reset`.

What the host gives and takes.

| item | from the host | note |
|---|---|---|
| `pressAlt`, `pressAltValid` | pressure altitude in metres, its own conversion of the static pressure | any standard-atmosphere formula; its error is what the calibration learns |
| `rxAlt`, `rxAltValid` | the receiver's altitude in metres | either datum, as long as it stays the same |
| state | `STRUCT_SPF.altCheckState` at start, carried from call to call | no persistent in the function |
| constants | `STRUCT_SPF.altCheckParam` | `BARO_NOMINAL_BIAS` is the host's, zero in the repository; `Q_HEIGHT` is provisional |
| `reset` | true while an event shifts the static source itself | a change of configuration, or of the flow around the port with speed or load factor; held until the shift is over |
| `altXCheck` | `changeSuspected`, `absSuspected`, `suspect`, `armed`, `valid`, `altDiff`, `innovation`, `sigma`, `ratio`, `excess`, `noiseSigma`, `calib` | telemetry; what the host does on a flag is its decision |

Measured, on a synthetic flight only: 120 s level at 8000 m, a dive at
1 g to a sink of 120 m/s, a steady descent, a pull-out and a level leg,
the atmosphere 4 % off the standard, the pressure sample 0.12 s late, its
noise 0.8 m level and 7 m in the descent with a burst at the start of the
dive, the receiver's altitude with 1.2 m of error correlated over 20 s
(`tests/test_altCheck.m`). Two independent reviews flew the function
through harsher cases and through thousands of flights; the corrections
above are theirs, and their figures are marked. Their detection shares
were taken before the last corrections, which cost a few points at the
edge of detection. The window is the function's own, 10 epochs, and its
counts are epochs: the delays and the reach here are for a call every
0.5 s and scale with both.

| case | result |
|---|---|
| clean flights, the start of the dive marked with `reset` | no flag at B = 0, the window median at most 0.68 of its gate and never within 1.6 m of it; review: none flagged and none frozen of 13 000 flights of eleven kinds |
| half an hour level, then 500 m down | no flag, the slope still at zero before the descent |
| the start of the dive not marked | flagged in 6 flights of 60 with a transient that decays, in 2 of them to the end of the flight with the calibration run away |
| jump on the level leg | 30 m flagged after 3.0 s; review: 4 m in a quarter of the flights, 5 m in three quarters, 6 m in nearly all |
| jump in the descent at 120 m/s | 100 m flagged after 3.0 s, for 15 of its 20 s; review: 60 m in four flights of five, 40 m in about one of eight |
| drag on the level leg | 1 m/s flagged after 9.5 s; review: 0.5 m/s after half a minute, 0.4 m/s in most flights, 0.3 m/s in one of seven, slower learned whole |
| drag in the descent | learned with the slope; review: up to a tenth of the sink rate is never flagged, 20 m/s after 6.5 s |
| jump placed at a reset | passes: review, some 300 m one way and 750 m the other at 8 km with no flag of either test |
| noise on the receiver's altitude | opens the gate; review: 20 m of noise, gate 51 m, a 30 m jump not flagged |
| gap of 15 s, tenfold noise burst | no flag; a standing flag holds across a gap; a jump inside the gap is flagged 10 s after the data return on the level and can pass in a descent |
| receiver's altitude valid on every second call | the scatter is read across the missing calls, a 10 m jump on the level is flagged after 6 to 7 s |

So on a level leg the test reads metres, in a fast descent tens of
metres, and at a marked event nothing below the absolute limit. The host
can close the last case itself: `altDiff` before the event against
`altDiff` after it, within the shift a clean event showed. An event that
is not marked is the function's weak case: what the transient teaches
the calibration in the first seconds of a dive can leave the flag
standing for the rest of the flight. The host marks the event, and
resets on a flag that stands with `ratio` growing. The slope's
process noise `Q_HEIGHT` sets the gate in a descent and nothing measures
it yet: at a ninth of its value a 40 m jump at 120 m/s was flagged in
72 % of the review's flights against 13 %. It is the host's, from the
wander of the learned slope along a clean descent. Reading the
telemetry: `noiseSigma` that grows in proportion to the sink rate and is
quiet on the level is the two samples apart in time or a sensor noisier
with speed, and pairing the samples by their time tags is the first
remedy; `noiseSigma` up from an event whatever the sink is the receiver
or the port after the event; a steady ramp of `altDiff` equal to the
slope times the sink is the atmosphere and not noise.

The allowance. B carries what the scatter cannot see, the receiver's
own slow height error. With the 1.2 m over 20 s of the synthetic flight
B = 0 gives a false flag in ten thousand hours of level flight; with
twice that error 2.6 an hour, and 0.045 an hour at B = 3 m (review).
`tools/altCheckReplay.m` replays the function over a logged clean flight
at any rate: per band of sink rate the scatter it reads and its largest
statistic, the largest excess over the gate held for three epochs, the
smallest B with which the flight raises no flag, and with that B what it
would catch, jumps and drags injected at one time after another. The B
of one flight is exceeded by the next about every second time, so
`BARO_NOMINAL_BIAS` is the largest over several clean flights with the margin
the host wants; the receiver's own steps and the port's own shifts that
are not marked with `reset` belong in it.

In the simulation. `tools/spoofInject.m` puts a spoof into the ranges
and range rates the host forms from a recording, and the receiver's own
solution in that recording stays truthful, so the cross-check, and
anything else on the host that reads the receiver's solution, a reset on
a gap between the nav and the receiver for one, sees nothing there.
`tools/spoofInjectSol.m` puts the same offset into the receiver's
position and velocity, through ECEF as the ranges have it: called once
per epoch beside `spoofInject`, it makes the receiver's solution what a
real attack would make it.

A simpler core was measured against it, the difference through a fast
low-pass less the same through a slow one, 79 statements against 171. On
the level leg it is as good and quicker on slow drags, 0.2 m/s after
54 s, which the calibrated test learns whole, its offset following the
difference in about 3.5 s. In the descent it is blind: without the
learned slope its gate has to allow the largest slope the physics gives,
330 m at 120 m/s, and it missed jumps of 60 to 300 m there and for a
minute after the pull-out. The learned slope is what sees in a descent,
so the calibrated test stays. Its blind side on the level leg, drags
under about 0.3 m/s, is set by `Q_OFFSET`, the host's figure for how
fast the offset may follow the weather; a slow reference beside the
calibration would be a second statistic and is not built.

Not decided: any role of the flags inside the gate. A study of the
pressure altitude as a reference found that it can show a height attack
has started and cannot show that any attack has ended, since the two
heights agree at the end of every attack and all through one that keeps
the height true, and that the filter's own pressure bias state is
calibrated by the GNSS it would judge; no veto rests on either.

## 19. Two detectors over one hold: the separation's own window

The need, measured. The article runs the CPI and the solution separation
on one window length. On the host that length is the CPI's, 10 epochs,
and at it the separation reached only drags of metres per second, which
the CPI latches first: no row of the injection matrix was latched by the
separation. On the vertical its test
was not defined on most epochs: over 4.5 s the coast's variance on D
does not exceed the filter's, sigma_SS is zero and the axis reports no
alarm. `tools/ssReplay` read the host's saved records of the clean run
at longer windows before the gate was touched:

| separation window, epochs | 10 | 20 | 40 | 80 | 120 | 240 |
|---|---|---|---|---|---|---|
| slowest drag caught with the allowance the clean run needs, N, m/s | 2.93 | 2.50 | 2.22 | 2.13 | 2.15 | 2.19 |
| E | 1.23 | 1.01 | 0.90 | 0.91 | 0.92 | 0.93 |
| D | 0.91 | 0.65 | 0.64 | 0.45 | 0.35 | 0.22 |
| D tested on, share of the armed epochs | 2.4 % | 3.2 % | 97.6 % | 100 % | 100 % | 100 % |

A row of the matrix between the two detectors, 1.5 m/s east for 100 s,
run on the gate at 10 epochs: followed to 147 m, no alarm, a latch only
at the step back and the clean GNSS then refused to the hold limit,
1.25 km off. Replayed on its records the separation alarms 19.8 s into
it at 40 epochs and 20.9 s at 80, never at 10 and 20. The CPI's floor on
that axis lies between 1.5 and 3 m/s.

The speeds are lower bounds, for a drag along one axis that the filter
follows without lag and an allowance without margin; with the host's
margin they sit higher and fall by about half from 10 to 80 epochs on N
and E. Beyond about 40 s nothing is gained on N and E:
sigma_SS grows as fast as a drag separates. The 1 m/s east row of the
matrix reached 0.95 of the threshold at 80 epochs and stayed uncaught.
On the filter's own P and Q it alarmed after 19 s, but there the
threshold sits a fifth above the largest separation of one clean run, an
allowance fitted to a trajectory; the coast covariance of section 13 is
the one the clean run confirms, having reached 2.5 to 2.8 of its
sigma_SS in 49 minutes. So the gain of a longer window is a factor of
about two on the horizontal, a vertical test that is defined at all, and
no reach below what the clean flight itself separates at, about 0.4 m/s
east and 0.8 m/s north over 40 s.

The decision. The two monitors are two detectors over one hold, one
recovery and one hold limit. The pool keeps two banks of windows, opened
on the same epochs (`SPF_monitorPool`, `STRUCT_SPF.openWindow`):

| | the CPI's bank | the separation's bank |
|---|---|---|
| length | `WINDOW_LENGTH` | `SS_WINDOW_LENGTH` |
| a window holds | its innovations, and the coast a clean close hands to the anchor | its separation and its coast covariance |
| tested | once, at the window's end, against `CPI_THRESHOLD`, with the deadband `CPI_NOMINAL_BIAS` | on every epoch of the window's life, against `K_FALSE_ALERT` sigma_SS plus `SS_NOMINAL_BIAS` |
| in COAST | opened and read against the coast | empty: with no update there is nothing to separate |

`K_FALSE_ALERT` is the article's threshold at the separation's own
length, its false-alert allocation shared over the axes and the epochs
of the window: 5.2331 at 10 epochs, 5.4836 at 40, 5.6049 at 80. With the
two lengths and the two allowances equal the pool is the single bank of
before: twelve scenarios through the gate came out byte for byte the
same, every telemetry field, the nav, the anchor, the coast covariance
and the CPI's windows.

The host sets `SS_WINDOW_LENGTH`, `K_FALSE_ALERT` at it, and
`SS_NOMINAL_BIAS` from the allowance `ssReplay` reads on its clean run
at that length, with the host's margin. The repository keeps the
published values, both lengths 10 and both allowances zero.

The anchor of a latch by the separation alone, `SS_ANCHOR_OWN`. At a
latch the gate falls back on the anchor, the coast of the CPI's last
clean close, 5 s back. For a drag latched after 20 s that coast opened
inside the drag, and `ssReplay` reads at the first alarm what each coast
holds: on the harness ramp the window that alarms, 7.5 s old, holds the
drag, 0.75 m and 0.10 m/s, and the coast 5 s back holds 0.02 m and
0.002 m/s. A coast opened inside a drag the nav follows has inherited
the drag's velocity and separates from nothing; a hold that starts on it
keeps the drag, as the 3 m/s row ended, stranded on what the drag had
left in its anchor. With the switch the gate falls back instead on the
own coast of the oldest separation window that alarms, every state with
it, as on a return, when three things hold:

| condition | why |
|---|---|
| the CPI does not alarm on that epoch | with the CPI alarming the event is in the last innovations and the coast for it is the anchor, or with `CPI_ANCHOR_BEFORE`, where that alarm crept up, the one from before the CPI's window (section 20); at the step back of a followed drag the older coasts ride the drag |
| the window opened before the anchor's, more than `WINDOW_LENGTH` increments back | otherwise the anchor is the older coast |
| the window opened in armed NOMINAL, from the arming or the hand-back epoch on | a window of the warm-up is a filter still converging, a window of a probation a trial or the coast of the hold just left: both are watched, neither is an anchor. The host's largest clean separations sit on warm-up windows just after an arming |

On the harness the nav went from 0.73 m and 0.099 m/s off to 0.02 m and
0.003 m/s at the latch, where the anchor left it at 0.75 m and
0.101 m/s. The switch is false in the repository, and with the
separation's window no longer than the CPI's it has no effect: twelve
scenarios came out byte for byte the same. `info.eventOwnAnchor` marks a
latch that used it, `eventAnchorEpoch` is then the epoch the window
opened, and the log lists such latches in `evOwnAnchor`.

On the vehicle data, a 1.5 m/s east drag of 100 s on the clean long run,
with a separation window of 80 epochs, the switch on, and the host
delivering the latch correction to its navigation output (section 2):
the separation alarmed 20.9 s into the drag with the nav 23.1 m east,
and the gate fell back on the window opened 0.6 s before the onset. The
re-validation refused the dragging GNSS on every epoch to the end of the
spoof, q from 119 against 55.5 on the first epoch to 2408 near its end,
the CPI against the coast at a median of 103. When the spoof ended the
nav stood N -9.1 E -0.5 m from the truth, the INS's own drift over 79 s.
The hand-back came 18.5 s after the spoof with the nav at N -15.1
E -1.7 m, a tenth of the coast's protection level, and the gate did not
latch again. On the gate at 10 epochs the same drag was followed to
147 m, and the step back at its end latched into a hold that ended
1.25 km off. With the switch off on the same host and everything else
equal, the gate fell back on the anchor 5 s back: the re-validation
passed from the first epoch, q at 0.72 of its threshold, and the gate
handed back into the spoof 14.0 s after the latch with the nav 35.8 m
east, twice its axis' protection level; the nav followed the drag to
146.5 m, the step back latched again and that hold ran to its limit.
With a separation window longer than the CPI's the switch is what makes
the catch hold.

What the switch costs, the host's to weigh before it is set:

- A false alarm. The GNSS is at `K_FALSE_ALERT` sigma_SS plus B or more
  from the coast the nav is put on, and the bounded re-admission of
  section 9 refuses it until it comes back. Right for a drag. For a
  false alarm of the separation on a window older than some seconds it
  turns a blip of about 14 s into a hold to `COAST_BUDGET_EPOCHS`. The
  allowance `SS_NOMINAL_BIAS` needs margin over the clean need, and the
  hold limit prices the rest.
- Every state goes back by the window's age, the clock states and the
  pressure bias with the INS states. The holds of the step rows
  re-validated after 115 s of coast, so some tens of seconds more of
  extrapolation on those states is within what the host has shown.
- The coast's sigma at the latch, the floor of the bound of section 9,
  is the older coast's, on the clock bias as on the position. Above
  `COAST_SIGMA_MAX` it widens what the dwell re-admits; the first
  probation window keeps the short bound.
- The protection level of the hold starts from the older coast's sigma
  and passes `ARM_PL_MAX` sooner, some 30 s into the hold measured. It was
  part of `coastBudgetExceeded` when this was written and freed the
  host's reset that early; the flag is the hold limit alone since.
- The separation's window stays shorter than the oldest long coast's
  shortest span, `RETURN_RESTART` times `RETURN_BANK` less one, 160
  epochs: the return check in COAST reads the nav against that coast,
  and a coast fallen back on that is older than it would read as a
  wander.

What a longer separation window brings with it, whatever the switch:

- `info.maxProtectionLevel` is the largest over the separation's windows
  and reads the oldest one's.
- The windows held at the arming were opened in the warm-up. On the
  host's clean run the largest vertical need at 40 epochs and more came
  10 s after the arming from such a window.
- From a hand-back the separation still tests the probation's windows
  for its own length, and an alarm on one of them latches on the anchor.

`tests/test_ssOwnWindow.m` runs the gate itself on constants other than
the repository's, a copy of `CST_spfParam.m` written to a temporary
folder and put first on the path: a drag between the floors of 10 and
40 epochs is not latched at equal lengths and is latched by the
separation on 40, at the epoch `ssReplay` names from the records without
a gate, and the replay gives the gate's log back at 3, 10 and 40 epochs. Every
latch of its runs is set against the rule, the windows recomputed one by
one from their own opens: which coast the gate fell back on and its
correction state by state, with the switch off and on, on a step both
detectors see, and on a step right after the arming, where windows of
the warm-up are over their threshold too and the gate takes the one
opened on the arming epoch.

## 20. The anchor of a latch by the CPI: the coast from before its alarming window

At a latch the gate falls back on the anchor, the coast of the CPI's
last clean close. The CPI's windows slide by one epoch, so the window
that closed clean on the epoch before the alarm shares all but one of
its innovations with the window that alarms, and its coast started
`WINDOW_LENGTH` increments back, 5 s. For a jump that coast started
before the jump. For a drag that takes longer than one window to alarm
it started inside the drag: the nav had followed the drag by then, the
coast has inherited a part of the drag's velocity, and the hold keeps
it.

Measured on the vehicle data, a 3 m/s east drag of 100 s on the clean
long run, the host delivering the latch correction to its navigation
output: the CPI alarmed 11.4 s into the drag and the anchor started
6.4 s into it. When the drag ended the nav stood 22.5 m from the truth,
outside the bounded re-admission of section 9. The clean GNSS was
refused to the hold limit, and the flagged hand-back came 526 s after
the drag with the nav 330 m off.

With `CPI_ANCHOR_BEFORE` a latch with the CPI alarming falls back
instead on the coast that started before the alarming window, where the
alarm crept up: the coast of the last window that closed before the
alarming one opened, `2 * WINDOW_LENGTH - 1` increments back, 9.5 s.
That window shares no innovation with the one that alarms: it is the
article's order, a clean batch and then the batch that alarms. Every
state goes back with it, as on the anchor. Where the alarm did not
creep up the anchor serves, as without the switch.

The separation's bank already holds that coast: a separation window
starts on the same solution as the CPI window opened on the same epoch
and carries the same separation and coast covariance, for its own
length. The gate reads the window `2 * WINDOW_LENGTH` epochs old, its
open counted. So the switch adds no state, and it needs
`SS_WINDOW_LENGTH` of at least `2 * WINDOW_LENGTH`; below that it has no
effect.

Which alarm crept up. The older coast is right for a drag and wrong
for a jump. For a jump both coasts start before it, and the older one
lacks the filter's corrections of the 4.5 s between the two starts;
what those are worth grows through the hold, 5 to 8 m at the end of a
100 s hold on the vehicle, measured below. So the gate has to tell the
two apart, and the anchor's own window does.

At each clean close of a CPI window the gate marks the window, per
axis. Crept: the reading of that axis, the position-domain innovation
`f'S^-1 y / f'S^-1 f` in metres, was beyond the allowance
`CPI_NOMINAL_BIAS`, on one side, on all the window's epochs but one at
most, and was larger on average over the later half of those epochs
than over the earlier half. The side is the one that holds more of the
epochs beyond the allowance; of an odd count the middle epoch is in
neither half. The mark stays with the anchor that close makes; an
anchor seeded at the arming or at a hand-back carries none. At a latch
the alarm crept up when the CPI alarms on an axis the anchor is marked
crept on.

| the window before the alarm reads | the mark | the coast |
|---|---|---|
| beyond the allowance on one side on all its epochs, or all but one, and larger late than early | crept | the one from before the alarming window |
| quiet | none | the anchor |
| a jump beyond the allowance and then a fall | none | the anchor |
| beyond the allowance on fewer of its epochs, or changing side | none | the anchor |

The measured basis, on the vehicle's clean long run and its 3 m/s drag.
In the drag the reading through the anchor's window was beyond the
allowance on all ten epochs and grew from one to the next, nearly
doubling. On the clean
record the CPI is off zero on a sixth of the armed epochs, in 23
spells, and the sixteen long ones have one shape. The reading jumps
beyond the allowance within one epoch, where the set of range rows the
host hands over changes, and then falls back over the next ten to
twenty epochs as the filter catches up; or it changes side from epoch
to epoch while two row sets alternate. None stays beyond the allowance
and grows. A mark without the growth, a window with no quiet close
among its last ones, would have sent a jump to the older coast on 7.9 %
of the clean epochs. Read off the replay of the reading
(`tools/cpiReplay`), the mark with the growth is set on none of them:
a handful of windows of the record hold nine or ten epochs beyond the
allowance on one side, all in one spell, and each reads 2 to 4 m
smaller over its later half than over its earlier. That replay holds
the clocks at the host's covariance where the gate carries them free,
so the gate's own count is the one `tools/latchReplay` prints. It is
none: replayed through the gate, the twenty minutes of clean data ahead
of the scenarios mark no close on any axis, the drag's window is marked
from 3 s before its alarm, and the far step's window, no epoch of it
beyond the allowance, is not marked and keeps the anchor that row ran
on.

All but one, and not all: a drag's reading can miss an epoch, with no
rows or with the row set changing under it, and did on that drag. The
two halves, and not the window's two end epochs: a jump the filter
then follows starts on its largest reading and falls, but a window
that opens one epoch before the jump starts on a small reading, and by
its ends alone it would read as growing. That window is in the clean
record, once. One side: a reading that changes side is two row sets
alternating, not a drag.

Which coast a latch takes, in this order:

| the latch | the coast | flag |
|---|---|---|
| the return check passes (section 12) | the long coast | `eventReturn` |
| the separation alone alarms, on a window older than the anchor's, with `SS_ANCHOR_OWN` (section 19) | that window's own coast | `eventOwnAnchor` |
| the CPI alarms on an axis the anchor is marked crept on, with `CPI_ANCHOR_BEFORE`, and the window `2 * WINDOW_LENGTH` epochs old opened in armed NOMINAL | the coast that started before the alarming window | `eventAnchorBefore` |
| any other alarm | the anchor | none |
| no usable anchor | none, the solution frozen as it stands | `anchorMissing` |

The window must have opened in armed NOMINAL, from the arming or the
hand-back epoch on, as for the separation's own coast: a window of the
warm-up is a filter still converging, a window of a probation a trial.
For the first 18 epochs after an arming or a hand-back the anchor
serves as before.

On the harness, `tests/test_cpiAnchorBefore.m`: a drag the CPI latched
14 epochs after its onset, the nav 1.47 m and 0.120 m/s off by then. The
anchor's window read it beyond the allowance on all ten epochs, 0.78 m
on average over the earlier half and 0.98 m over the later: crept.

| fall-back on | the coast started | left in the nav at the latch | the nav when the drag ended |
|---|---|---|---|
| the anchor | 4 epochs into the drag | 0.32 m and 0.022 m/s | 0.82 m |
| the coast from before the window | 5 epochs before the onset | under a millimetre | under a millimetre |

The same test sets every latch of its runs against the rule, the
windows recomputed one by one from their own opens, and the mark and
the read the gate logged against the anchor's window read again from
the records in plain code. What it runs, the readings set epoch by
epoch where the case needs it:

| the case | the gate takes |
|---|---|
| a separation window of 19 epochs | the anchor: the switch changes nothing, the whole log is the log without it |
| a creep that alarms 18 epochs after the arming or after a hand-back | the anchor, mark or no mark: no window of that age opened while armed |
| the same 19 epochs after | the coast that started on the arming or the hand-back epoch |
| a step out of quiet data, both detectors alarming, both switches on | the anchor, neither the older coast nor the oldest separation window over its threshold |
| a jump of the reading that falls through the window, then a step | the anchor: nine of ten epochs beyond the allowance, smaller late than early |
| the same behind a small reading beyond the allowance, the window's ends alone reading as growth | the anchor |
| a creep with one epoch inside the allowance, or one on the other side, in its middle or as its last | the older coast |
| a creep with two epochs inside the allowance | the anchor |
| a creep on the minus side | the older coast |
| a creep that stops, and a step ten epochs after it, the filter coming back in between | the anchor: the mark went with its window |
| a creep on north and a jump on east, the separation silent or alarming on north | the anchor: the mark answers to the CPI's alarm on its own axis |
| a latch by the separation alone | the alarming window's own coast, and with `SS_ANCHOR_OWN` off the anchor: the older coast needs the CPI's alarm |
| the step back of a followed drag, the reading inside the allowance through the drag | the anchor |
| a return, the anchor marked or not | the long coast |

Not run there: another `WINDOW_LENGTH`, other monitored axes, and
allowances that differ from axis to axis.

The long coasts of the return path move with the correction of a latch
on either coast.

On the vehicle data, the 3 m/s drag again with the switch on,
everything else as in the run above. The run was made with the switch
as first built, every latch by the CPI on the older coast, before the
mark. Replayed from its records with the mark, the latch takes the same
coast: the gate's own reading was beyond the allowance on all ten
epochs of the anchor's window and a quarter larger over its later half
than over its earlier, so the window is marked and the run stands as
the rule's. First without a run:
`tools/latchReplay.m` over the saved records of that run gave its latch
back with the logged margins and read what the filter had taken between
the two coasts' starts, 1.5 m and 0.065 m/s east, which the anchor had
kept. Then the run:

| | on the anchor | on the coast from before the window |
|---|---|---|
| the coast started | 6.4 s into the drag | 1.8 s into the drag |
| the nav when the drag ended | N -16.7 E +15.1 m, 22.5 m | N -11.3 E +1.6 m, 11.4 m |
| the probation 9.4 s after the drag | vetoed | passed without a veto |
| the hand-back | 526 s after the drag, past the hold limit and flagged, 330 m off | 18.5 s after the drag, N -18.2 E +1.2 m, inside the coast's protection level |
| largest horizontal error | 335.7 m | 18.4 m |

The latch is the same in both, 11.4 s into the drag on the CPI's east
margin at 1.62: the switch moves the coast, not the detection. Why the
latch came that late is in section 11: the host's spike filter had
taken the rows that see the drag out of the gate's set for the first
10.5 s. What the
nav still carried when the drag ended is the INS's own drift, 9.1 m
north on the two rows held on clean coasts over the same stretch, and
some 2 m more that the first 1.8 s of the drag left in the new coast.
No false alarm on the record.

Why the mark, and what the older coast costs where it is taken:

- As first built the switch sent every latch by the CPI back 9.5 s
  where it went back 5 s: 4.5 s more of INS-only extrapolation on every
  state, and the filter's own corrections of those 4.5 s left out with
  it. On the vehicle's far step, replayed from its records, the two
  coasts stood 0.3 to 0.5 m and 0.02 m/s apart at the latch, both
  started before the step. Carried through the hold by the logged Phi,
  every state acting, that is 5.6 m north and 5.0 m east when the step
  ended and 7.9 and 6.9 m at the hand-back: on the older coast the row
  would have stood 15.5 m off where it stood 9.1 m, and 25 m where it
  stood 16.8 m and was handed back, past the level a probation is
  vetoed at. The carry is checked on the drag above, where a run on
  each coast exists: it gives their difference when the drag ended,
  N +5.56 E -14.16 m, where the two runs stood N +5.4 E -13.5 m apart.
  So the older coast is right for an alarm that crept up and costs a
  sudden one the filter's last good corrections: the mark keeps it to
  the first.
- Where the older coast is taken, the coast's sigma at the latch, the
  floor of the bound of section 9, is that older coast's, and the GNSS
  sits where the filter's last 19 increments have put the nav from that
  coast, where it was 10.

What the switch does not do, the host's to weigh:

- A drag whose reading is inside the allowance, or on the other side,
  on two or more of the window's epochs reads as a jump and keeps the
  anchor, as without the switch. So does one whose reading has levelled
  before the alarm, the filter following at a steady lag: the later
  half is then above the earlier by chance alone.
- A jump on the epoch after a clean close that is marked goes to the
  older coast as a drag does, and pays the cost above. How often clean
  data carries the mark is the count `tools/latchReplay` prints for the
  epochs before a latch: never on the vehicle's clean twenty minutes.
- With a zero allowance every epoch with a reading counts on its side
  and the mark is left to the noise. White noise marks about one clean
  close in a hundred per axis: two in a hundred have nine of ten epochs
  on one side, and half of those read larger late than early. The
  harness, whose readings change side more often than white noise,
  marked one close in 11 000 per axis over eight clean runs.
- A drag that takes longer than 9.5 s to alarm: the coast from before
  started inside it as well, 4.5 s earlier than the anchor. On the
  vehicle drag above it starts 1.8 s into the drag.
- The step back at the end of a drag the nav followed to its end: both
  coasts started inside the drag and ride it, so the nav is left on the
  drag's track by either. On the harness, a drag followed to 3.05 m,
  the reading inside the allowance through it: no mark, the anchor,
  3.10 m, where the coast from before would leave 3.09 m. The return
  check of section 12 is the remedy there, where the wander is large
  enough.

`info.eventAnchorBefore` marks a latch that took the older coast,
`eventAnchorEpoch` is then the epoch that coast started, and the log
lists such latches in `evAnchorBefore`. `info.anchorCrept` is the mark
the anchor carries, per axis, and `info.cpiCreepCount`, `cpiCreepEarly`
and `cpiCreepLate` the read of the window closed on that epoch, so the
read behind the mark of a latch is the one of the epoch before it; the
log keeps them as `anchorCrept`, `creepCount`, `creepEarly` and
`creepLate`. `matrixRow` names the coast of a latch and, where the CPI
alarmed, prints the read of the anchor's window and whether the alarm
crept up.

`tools/latchReplay.m` replays the gate over the saved records of a run
up to its first latch and prints which coast the gate falls back on and
what each of the two takes out of the nav, recomputed from the records.
With the CPI alarming it prints the read the choice is made on, per
axis: on how many epochs of the anchor's window the reading was beyond
the allowance on one side, its mean size over the earlier and the
later half of them, the mark, and whether the CPI alarms on that axis.
And it counts the epochs from the arming to the latch on which the
anchor carried the mark, with their times: the gate's own measure of
how often clean data reads as a drag creeping up.
Up to its first latch a gate hands the host no correction and takes no
update from it, and the switch acts on the latch epoch alone: the
records of a run made with the switch off replay the latch with it on.
The table is the filter's own solution in the sign of the filter's
states: on a host whose navigation output moves by the negative of a
state increment its signs are the reverse of the nav's error, and an
output fed from the filter's state over several epochs trails it, so
the output's error at the latch is not what the rows are set against.
What is read is the difference of the two rows: what the filter took in
between the two starts, which the anchor keeps and the older coast
leaves out of the hold, its velocity part growing there by the hold's
length. The replay starts the gate on the first
record; where the run's own gate started later, or again on the way,
the printout says since which record each was armed, and the replay
takes a record to start on. With times to carry to, its sixth argument,
it takes the difference of the two coasts on through the hold by the
logged Phi, every state acting: what a hold on the one coast ends
further off than a hold on the other.

The switch is false in the repository, the published design.
