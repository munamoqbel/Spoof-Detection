# Spoof-Detection — Kujur et al. (2024) INS monitor with Section-5 recovery

MATLAB implementation of the CPI + solution-separation spoofing monitor from
Kujur, Khanafseh & Pervan, *Optimal INS Monitor for GNSS Spoofer Tracking
Error Detection*, NAVIGATION 71(1) 2024 (navi.629), with the post-detection
recovery FSM (NOMINAL -> COAST -> PROBATION -> handback), packaged for a
two-rate host: a 100 Hz navigation loop and a 2 Hz GNSS/monitor task.

## Runtime path (what the target simulation needs)

Host contract: `docs/HOST_2HZ_WIRING.m`. The gate works in update-increment
space (`x+ - x_bar`), so it is independent of the host's feedback/gain
bookkeeping of `KF.states`.

| file | role |
|---|---|
| `SPF_gate.m` | persistent-state 2 Hz gate; wraps `SPF_protectedNav` |
| `SPF_protectedNav.m` | FSM in increment form; host owns its filters, gate returns corrections |
| `SPF_monitorPool.m` | the two banks of overlapping windows: the CPI's (`WINDOW_LENGTH` slots) and the solution separation's (`SS_WINDOW_LENGTH` slots) |
| `SPF_cpiMonitor.m`, `SPF_ssMonitor.m` | per-window CPI (Eq. 33/35) and SS (Eq. 49-52) tests |
| `SPF_insCoast.m`, `SPF_revalidation.m` | INS-only propagation (E28/E31), chi-square re-validation |
| `matrixInv.m` | STAND-IN for the simulation's SVD inverse (`[inv, invalid] = matrixInv(A)`), used by the CPI and re-validation on the zero-padded covariances; replace with the simulation's own file |
| `STRUCT_SPF.m` | all struct constructors + window open/close |
| `CST_spfParam.m` | solved monitor constants (single source of truth at runtime); `CPI_NOMINAL_BIAS` is the nominal GNSS excursion the host tolerates per axis, a deadband of the CPI, and `SS_NOMINAL_BIAS` the same as the solution separation reads it, added to the SS gate and the PL; both 0 in the repository. `SS_WINDOW_LENGTH` is the separation's own window, equal to `WINDOW_LENGTH` in the repository |
| `CST_spfMode.m` | mode enumeration |
| `CST_gnssHybrid.m` | **stand-in** (`NO_STATES = 60`); the simulation has its own |

## Minimalist copies for the simulation

`deploy/` holds the same ten runtime files with the commentary stripped to
a few lines each (identical logic, signatures and struct layouts; bitwise
identical telemetry on the harness scenarios). Copy `deploy/` into the
simulation and keep the root files as the annotated reference. See
`deploy/README.md`. After editing either set, `tools/deployEquivalence.m`
re-runs the harness scenarios with both and reports whether the telemetry
is still bitwise identical.

## Harness / offline design (not deployed)

`run_recovery.m` (flat 2 Hz demo + offline design), `run_scheduler_test.m` +
`scheduler_sim.m` (100 Hz + 2 Hz split-rate architecture test),
`generate_test_data.m`, `build_Phi_Q.m`, `kalman_update_step.m`,
`kujur_params.m`, `solve_N_min.m`, `compute_PMD_eq38.m`,
`recovery_nav_sim.m` (a host following `docs/HOST_2HZ_WIRING.m`),
`ins_100hz_template.m` (what the host's 100 Hz function must add).

## Tests

Run `runAllTests` from the repo root before integrating (MATLAB; for Octave see
`tools/octave_shim/README.md`). Do not add `tools/octave_shim` to a MATLAB path. It runs the four scripts below in
order and prints one PASS/FAIL line each.

- `run_scheduler_test.m` — 100 Hz + 2 Hz architecture (T1-T6)
- `tests/test_monitors.m` — engine unit + Monte-Carlo checks (replaces the
  dual_monitor-era `test_all.m`, which cannot drive `SPF_cpiMonitor` since the
  window length / thresholds moved into `CST_spfParam`)
- `tests/test_variable_numMeas.m` — varying satellite count, padded vs exact
- `tests/test_feedback_split.m` — host setKF feedback split (GAIN), drain in COAST, a host that feeds nothing while the gate holds, and the drain for a fixed number of epochs
- `tests/test_error_handlers.m` — unusable covariances via matrixInv, numMeas clamp, NaN input, anchor stamp
- `tests/test_matrixInv.m` — contract of the host's SVD inverse: zero padding, accuracy on code+carrier S, non-finite flag, rank deficiency; run it with the simulation's own `matrixInv` on the path
- `tests/test_shadow_mode.m` — guide Step 5: shadow mode on clean data (zero alarms),
  then a scripted attack with authority (latch, vetoes, one commit)
- `run_recovery.m` — end-to-end demo with offline design and plots
- `tests/test_matlabSyntax.m`: the suite runs under Octave as well, which accepts what MATLAB refuses, so this
  test reads every .m file as text for a comment-only or blank line inside a statement continued with three dots
  and for the operators and keywords Octave alone has. Inside a continued statement a comment line is written as
  a continuation line of its own, three dots and then the comment

## Host decisions

`docs/HOST_DECISIONS.md` tabulates, per mode and event, what `setKF` sets
(`stateFB`, `KF.states`, `KF.covariance`), how the trial is handled, what
each mode compares against, and the gate outputs. `docs/HOST_2HZ_WIRING.m`
is the code-level contract.

## Logging and diagnostics

`tools/SPF_logInit.m`, `tools/SPF_logAppend.m` and `tools/SPF_plotLog.m`
(MATLAB desktop, not code generation) record the gate telemetry once per
2 Hz epoch and draw the standard figures: mode timeline with events,
SS/CPI margins per axis (alarm at 1), protection level, host NIS,
re-validation statistic against its threshold, dwell, coast time, faults.
The header of `SPF_plotLog.m` says how to read them for a jamming or
false-latch investigation. Call it with the host's time of each gate
call, `SPF_plotLog(spfLog, tKf)`, to draw the figures on the host's own
time; without it the axis counts the gate calls from zero and every
event reads early by the time of the first call. The mode figure shades the warm-up: after a
gate initialisation the monitors stay disarmed (`info.armed = false`, no
latch possible) until the filter has had `ARM_EPOCHS` consecutive epochs
with enough rows and a protection level below `ARM_PL_MAX`
(`CST_spfParam`), and they return to shadow whenever the protection
level passes that limit again, a gap in which the INS-only solution has
grown past what the monitors can certify (section 15).

`tools/reacqChecks.m` is the re-acquisition diagnostic: given four `.mat`
captures of the host's `kfUpdate` (last epoch before an outage, first call
back, first accepted update, a healthy epoch) it reproduces the host update,
compares h(x) with H, tests the innovation and the prior against the truth,
splits the update by row type, and traces the prior back through the
attitude residual. The header lists the variables each capture must hold.

`tools/runCompare.m` decomposes an INS-only outage drift from the logs of one
or two full runs, with nothing re-run: it estimates the truth time-tag lag,
gives the aided accuracy against the truth, the velocity, tilt and bias error
at the last aided epoch with their sigmas, fits the outage error trace as
a + b t + c t^2 + d t^3 to separate velocity, bias/tilt and gyro drift, and
predicts the drift from the state errors. With two runs it prints their
difference at the outage start in sigmas, and the aided position and
velocity error rms per aided window with the ratio between the runs (a
ratio that is the same in every window is a filter-wide change, one
concentrated in a window or two is an episode inside them). Its time-alignment section first
checks the truth arrays against the differenced truth position (a velocity
logged at another point of the host step, in another frame or missing, and a
yaw with another convention show there) and the nav velocity against the
differenced nav position, then finds the lag of the nav solution behind the
truth separately on the position, the velocity and the yaw. The attitude lag
is the reference, because a gyro-integrated attitude cannot trail the truth;
what the position and velocity trail beyond it is error of the nav solution,
the signature of GNSS measurements applied late, and the regression of the
errors on the truth velocity and acceleration quantifies it, and the position
error in the body frame regressed on the speed separates a reference-point
offset (a constant along or across the heading) from a latency (a speed
term). The slope of the
position error over the first 10 s of the outage is printed as the model-free
value of the velocity error at the outage start, and the budget includes the
yaw error acting on the manoeuvres of the outage. A clean run without an
outage is analysed with tOut and tReacq empty: the alignment and aided-accuracy
sections then run over the whole run and the outage sections are skipped. The
header lists the arrays each run struct must hold (nav, truth, bias estimates,
optional P diagonal).
`tools/timeOffset.m` is the filter-free companion: the time shift between
two position records of the same vehicle, for instance the receiver's own
position output against the reference, which says whether the GNSS tags run
late against the reference before anything in the host is changed.
`tools/latencyFromInnov.m` measures the same latency from inside the 2 Hz
function: per epoch it fits the pseudorange innovations to a clock term plus
dlt times the line-of-sight velocity, so observables one epoch older than the
state they are compared with show up as dlt of 0.5 s, and a split by epoch
type tells which of the two 2 Hz epochs is paired wrongly.
`tools/pairingCheck.m` needs no filter quantity at all: from the measured
pseudoranges, the satellite positions the host uses in h(x) and the
reference position, it finds the shift of the reference instant at which the
ranges fit, so observables one epoch older than the pulse they are paired
with show a minimum at −0.5 s. It takes the host's per-epoch log as logged
(prLog / satPosLog / sysIdLog, one block of slots per constellation) through
`tools/pairingLogUnpack.m`, and prints the receiver clock it removed per
system with a warning when the residual says the ranges or the positions are
not the ones of h(x). `tests/test_pairingCheck.m` covers the log format.
`tools/dopplerCheck.m` reads the spfMeas records saved per 2 Hz epoch (the
struct the host already builds for the gate, which carries y, S, H, R and the
state before and after the update) and says what the range-rate rows do in
the update: per row type the measurement sigma, what the filter expects from
its own state, the innovation rms, the gain fraction applied, the NIS, the
velocity correction per epoch, and whether the velocity partial of the
range-rate rows shares the sign and frame of the position partial of the range
rows. Verdict lines name an R far above the state uncertainty (rows switched
off in effect), a small share with R already at a receiver's Doppler noise
(the share is then the velocity P the filter carries, not R), a range rate
built from the nav solution itself, and an opposite-sign or wrong-frame
derivative. `tests/test_dopplerCheck.m` covers the six cases.
`tools/updateStepCheck.m` asks whether the state increment at each update is
the Kalman step the logged P and R imply. For any standard update K y equals
P+ H' R^-1 y, and the records carry P+, H, R and y, so the step the update
should have added to the state and the increment it did add are both known
per epoch, without the host's own S or K. Per state group it prints the two
rms values, the slope of the increment on the step (1 when the update is
whole) and its fit, then the increment regressed on the step of each row type
(range, range-rate, pressure), since the step is linear in R^-1: the same
coefficient across the groups is a gain built with R scaled by its inverse on
that row type, coefficients that agree within a group but differ between the
groups are a factor per state. Records written with
`STRUCT_SPF.kfMeasFromUpdateBoth` carry the host's S and R beside the gate's,
and then a second block checks the covariance step: from the host's S minus
its R (H P- H'), the logged H P+ H' and the two posteriors a standard update
would leave with the applied R and with the nominal R, it says which R the
covariance was updated with, the applied one (covariance and state
consistent) or the nominal one (the covariance books information the state
did not use). `tests/test_updateStepCheck.m` runs five synthetic hosts
through it: whole, R scaled, factor per state, the scaled-R host recorded the
Both way, and a state on the scaled R with a P on the nominal one.
`SPF_rowScreen.m` (root and `deploy/`) is the host-side answer to what those
reads found (`docs/HOST_DECISIONS.md` section 16): a measurement setup that
sets a row's R from its misclosure against the filter cannot tell a bad row
from a filter that is wrong, and slows the filter most where the INS is most
wrong. The screen judges each row against the rows' own fit instead, ranges
to a position shift and one clock per constellation, range rates to a
velocity and one drift per constellation, drops the worst row beyond
`SCREEN_K` times its residual's own sigma (Baarda's w-test) while a row of
redundancy remains, and returns the R diagonal with kept rows at the nominal
value and dropped rows at the nominal times `DROP_FACTOR`; the host's
override is left alone. One call after the rows are assembled, the loops as
they are. `tests/test_rowScreen.m` covers an outlier, two outliers with one
hidden by leverage, a consistent shift at five sigma against the filter, a
constellation clock jump, no redundancy and the override.
`tools/dopplerEpisodeCheck.m` answers the other finding of those reads: a
receiver whose Doppler goes wrong on every row at once under strong transient
dynamics (on the vehicle data 0.4 m/s for 20 s at a tunnel portal), which no
consensus screen can see and which the filter, following its rows, carries
into the tilt and the coast. It emulates a screen of the Doppler rows against
the INS on the spfMeas records and the run: the rows' own velocity (the
velocity the host measured them against, the nav velocity before the update
less the prior error state when the records carry the prior, minus the
least-squares velocity of the rate-row innovations, fitted only when the rows
outnumber the unknowns as the host does) is held against an INS
velocity coast that follows the INS increment: with the prior, the change of
nav less prior with the previous update's own step added back, in which the
feedback cancels and nothing is fitted; without it, the nav's change less
the feedback the nav took (the host's logged velocity correction when the
run carries it, else a share of the state or the delivery profile of the
update's own increment, whichever the logged velocity follows, fitted
against the truth); with the prior and the logged correction both there,
`fbModel 'handover'` keeps the total-state rows' velocity and takes the
nav's change plus the logged correction as the increment, and one line
gives each coast's error against the truth, the two differing by the error
growth the filter's model expects between updates; `opts.hostLog` scores a
host screen's own per-epoch log in place of the emulation; the coast is
re-anchored slowly on every accepted epoch's rows; the rows
are flagged while they sit further from the coast than a tolerance that grows
with the time the coast has run on the INS alone, and released when they
agree with it again; at the hold limit the coast is re-anchored on the
filter's own velocity, nav less prior, Doppler-free through the hold, and
after as many epochs without rows the coast is lost and the next rows anchor
it afresh. With the truth it scores itself: each true episode with
its detection delay and coverage, the release tails, the false flags grouped
into runs, and a per-epoch table around the largest episode. The emulation
runs on the records of the clean hour before any screen goes into the host.
The reads on the inputs come first, since the screen is only as good as
what it is fed: with the prior and the truth, the share of the state left in
the increment, zero when the hand-over cancels as it should, and the state's
loss between an update and the next prior classed per epoch with how much of
it the nav took, which finds a feedback branch in which the state loses more
than the mechanisation receives; the coast's own error against the truth and
its drift rate over every long flagged stretch, the IMU drift the tolerance
has to cover, against the tolerance's growth, and each false run tagged with
the epochs without rows before it and the coast's error at its start; the
feedback share fitted at lags 0 to 2 and over a wide lag
range, where a share showing up far from its place is the run's clock off
the records' (`opts.tShift`), and once more with north and east swapped,
where a share appearing only then is a state vector recorded in ENU
(`opts.frame`); the rows' error against the truth on the yaw
rate, the lever-arm error the rows carry, taken out of the rows with
`opts.armSlope` (the host's arm error, as a corrected arm input would) and
what is left of it, the truth point's own offset, taken out of the scoring
with `opts.truthSlope`, both vectors named by a call without them; on
the epochs faster than 1 m/s2 the rows' error
as a time offset, which jumping between consecutive epochs is rows paired
with the wrong pulse, a fault no screen can fix; and, since an arm and a
pairing latency read the same per rad/s at one speed and part with it, the
rows' error regressed jointly on the yaw rate and on speed times yaw rate,
an arm in metres and a latency in seconds, against the truth where the
filter cannot dilute it and in the host's own view, with the slope in a slow
and a fast band as the plain check. The printout comes in three blocks, the
inputs the screen is fed, the coast, and the screen's result; the feedback
reads of the fallback models appear under those models or with
`opts.verbose`.
`tests/test_dopplerEpisodeCheck.m` runs a synthetic hour with two receiver
episodes, a braking, two turns and two sharp corners under a heading error,
a wrong arm and a reference 0.5 m from the IMU, a gap without rows, a floor
set above the smaller episode, a run whose clock is 3 s ahead, every third
epoch's rows paired with the pulse before, and the same records in ENU; then
the same vehicle in the host's error-state form (`tests/dopplerSynthRun.m`,
the records carrying the prior), where the total-state model is the default,
nothing is fitted, a mechanisation that delivers three quarters of the
hand-over is read as such, and a feedback branch that keeps a quarter of the
state while handing a quarter over is read from the state's loss.
`SPF_dopplerScreen.m` (root and `deploy/`) is that screen as a host
function for the state update: the same logic on the mechanisation
velocity, the prior state and the update's own step, no fit and no
hand-over, one call per epoch with a state struct carried by the host
(`STRUCT_SPF.dopplerScreenState`, `dopplerScreenParam`; the host writes the
update's velocity step into it after each update), returning the flag that
puts the range-rate rows' R at the host's maximum for the epoch.
`tests/test_dopplerScreen.m` runs it in the loop of the error-state
synthetic, where a flagged epoch leaves the rows out of the filter as the
host's R at its maximum does and the ranges' aiding keeps working, and
holds it against the offline tool on the records it produced, which needs no
correction log for it: the two flag the same epochs, a 35 s episode is held
through its hold limit, and a 25 s gap loses the coast.
`tools/feedbackCheck.m` asks whether the KF update reaches the mechanisation,
when, and in full. Per nav sample the change of the logged position minus the
integral of the logged velocity is the part of the motion the velocity does
not explain; summed over the half epoch either side of tKf it is the
correction the update put into the position, whenever and however it was
applied, and its running sum regressed on the increment postState minus
priorState across the epochs is the step profile, from which the instant of
the update is read (10, 50 and 90 % of the step). The change is regressed
jointly on the increments of the records k-1, k and k+1 (-1 at k an increment
applied in full at its own epoch, 0 one that never reaches the logged
solution, a coefficient at k-1 or k+1 records offset by one epoch) and on the
state x+ of record k (-GAIN when the host applies GAIN x+). The velocity is
read the same way against lines fitted either side of the step, early in the
epoch and again late in it (a correction that is gone by the late read is
being taken back between the updates), and the profile is followed to 0.45 s
after the epoch. The plain average of the velocity within the epoch, the
vehicle's own dynamics averaged out, shows what every update does and what
the mechanisation does between updates: the jump at the step and the slope
after it, the acceleration the mechanisation carries on that axis, in mg;
with tTrue and trueVel in the run the same is read from the velocity error,
free of the vehicle's dynamics, and per block of the window the acceleration
error is set against the fed-back Z accelerometer bias (biasEst, and biasTrue
when given): the acceleration error regressed on the lag of the estimate
behind the true bias reads plus or minus one when the bias feedback acts on
the vertical acceleration in full, zero when it does not, and its intercept
is what remains with the bias right; the vD error regressed on the
acceleration error gives the time the filter and the split take to remove
what the mechanisation puts back.
From the
records alone, x- of record k+1 regressed on x+ of record k gives the share of
each state the bookkeeping keeps after the feedback (1 - GAIN for the host's
split), the velocity residual integrated into the position residual (0.5 s
times the kept share when the residual is propagated with Phi) and the
position residual leaking into the velocity residual (Phi transposed); the
accelerometer bias increments say whether the filter tracks a wandering bias
(sign near 50 %) or chases a constant error (well above), and the postCov of
the records gives the velocity-to-bias and velocity-to-attitude coupling the
filter carries per axis (a velocity axis with none cannot attribute its error
to the IMU). With biasEst the sum of the accelerometer bias increments over
the window is set against the change of biasEst. Verdict lines name an axis whose increment
does not reach the solution, one applied in part, over more than one epoch or
with the opposite sign, offset records, a slewed step, a logged solution that
receives less of the state than the bookkeeping removes (part of each
correction lost between setKF and the mechanisation), and a residual
propagated with Phi transposed or without its coupling.
`tests/test_feedbackCheck.m` covers the applied, half-applied, unapplied,
offset and slewed cases, the host's split with GAIN 0.4, a split that books
0.4 but applies 0.16 with Phi transposed, a velocity correction taken back
0.25 s after the step, a constant vertical acceleration error with a bias
estimate running away from a constant truth, and a true bias that moves with
an estimate following it at a lag.
`tools/gravityCheck.m` prints the WGS84 normal gravity at a run's site (the
mean latitude and height of truePos) and the Down acceleration error, in mg,
that a host carries when its mechanisation uses a constant (9.80665, 9.81,
9.8) or the ellipsoid value without the height terms, or any value given; the
candidate that matches the constant feedbackCheck measures in its vertical
budget names the host's gravity model. `tests/test_gravityCheck.m` checks the
formula against the tabulated values.
`tools/covPropCheck.m` reads the same spfMeas records and asks whether the
host's P keeps its cross terms from one 2 Hz epoch to the next: the previous
P+ is propagated over the interval with the INS error dynamics (no Q), the
epoch's own rows are applied, and the result is compared with the logged P+
block by block (pos-vel, vel-tilt, vel-accel bias, tilt-gyro bias). A block
that the propagation rebuilds and the stored P+ has lost is removed somewhere
in the host's 2 Hz path, which no Q can repair; a chain from tOut shows what
a P with every cross term would carry through the outage next to the logged
one, and the pDiag given to runCompare is checked to be diag(postCov). Given
the propTel the gate received per epoch as well, it reads the interval the
accumulator covers from accumPhi(1,4) (one epoch when the reset follows the
gate call, zero when it precedes it, more when a reset is missed), compares
the coupling blocks of accumPhi with the error dynamics, and repeats the
one-step prediction with the host's own accumPhi and accumQ.

`SPF_altCheck.m` (root and `deploy/`) is a second function for the host,
beside the gate: the receiver's altitude against the pressure altitude,
the one height reference a spoofer of the signals cannot touch
(`docs/HOST_DECISIONS.md` section 18). The difference itself moves by
hundreds of metres with the weather and the height, so it is only held
against a loose limit, for a spoof already on at start-up; the test that
reads metres holds the difference against a calibration learned while
the two agree, its offset, its slope with height and what goes with the
sink rate, and flags the median of the last innovations beyond the
article's separation gate. The host carries its state
(`STRUCT_SPF.altCheckState`, `altCheckParam`), gives the pressure
altitude in metres from its own conversion and marks with `reset` an
event that shifts the static source. The flags are telemetry.
`tests/test_altCheck.m` flies it through a synthetic flight with a dive:
clean flights, jumps, drags, gaps, noise bursts. `tools/altCheckReplay.m`
replays it over a logged clean flight and prints the scatter it reads per
band of sink rate, the allowance that flight needs and what the test
would then catch. `tools/spoofInjectSol.m` puts a scenario's offset into
the receiver's own position and velocity, which `tools/spoofInject.m`
leaves truthful, so that what reads the receiver's solution sees in the
simulation what it would in a real attack.

`tools/spoofProfile.m` reads the spfMeas records of a spoofed run and says
what the spoof did to the measurements when its profile is not known: per
epoch it splits the range rows where a gap in their innovations is wider
than the group spread, takes the group farther from zero as the offset
group, and prints onset, end, size and rows of the offset and its course in
time; with the system of each row it names the spoofed constellation. The
offset is read whole while the gate coasts and as a lower bound while the
filter follows a slow spoof. The split needs rows of both kinds in one
record, so the tool also prints the mean innovation per system epoch by
epoch over the stretch where some system is off, with the host's row set
next to it, and with the pairing log and the reference position it reads
the profile with no filter in the way: each range minus the geometric
range from the reference leaves the receiver clock, read where two systems
agree and interpolated elsewhere, the inter-system biases as run medians,
and the offset per system, with its onset, end, size and course. A spoof
that moves the position gives every satellite its own offset, so the tool
also fits, per epoch, the position and clock the off system's rows ask for
(in the innovations, relative to the host's prediction) and the position
and clock its ranges describe (against the reference), per system, with
the fix in the minute before and after the stretch (a sky that is clean
again reads near zero after), and prints a timeline of the record's row
set around the spoof with the log's used slots and the gate mode under it
when the gate log is given. Off epochs closer than 10 s form one stretch;
every stretch is listed, the tables and the timeline follow the strongest,
and the timeline says whether the log holds ranges the host did not use or
flagged with corrValid false. A seventh argument, a window `[tOn tOff]`
in seconds, makes the tables, the before/after medians and the timeline
follow that window whatever the stretch finders found, so an injection
below 10 m is read back where it was put, with the per-epoch fits of
every system and the step at the window edges (medians of ten epochs on
each side, so a slow error of the reference cancels); and because the
per-system offset cannot see what every system shares, the tool also
prints the clock line against its straight line over the minute before
and the minute after, where a clock spoof put on every system steps,
while the per-system fix separates position from clock.
`docs/SPOOFPROFILE_PRINTOUT.md` walks through the printout block by
block. The Doppler rows get the same reading: the
velocity and clock drift the range-rate rows ask for, and against a
stationary reference the log's range rates minus the line-of-sight
satellite velocity, so a spoof that moves the position without the
matching Doppler shows up as a velocity in the ranges and none in the
rates.

`tools/spoofInject.m` puts a spoof into one constellation's slot arrays of
the host for one epoch, the ranges and range rates a receiver standing at
the true position plus a position offset, moving with a velocity offset
and carrying a clock offset and drift would measure, exact in the
geometry; unused slots are left alone. `tools/spoofScenario.m` gives the
offsets at time t for a position step, a position ramp with its matching
velocity, a clock step or a clock ramp between tOn and tOff, and zero
outside. Together they run the matrix on the clean twin: the host calls
spoofScenario once per epoch and spoofInject once per constellation to
spoof, after the corrected ranges are formed and before the rows are
built, and spoofProfile reads the injection back from the ranges.

`tools/spoofInjectCheck.m` is the direct check that the injection reached
the host's ranges: the spoofed run's pairing log against its clean twin's
(the same inputs replayed without the injection), epoch by epoch. The
epochs are matched on the satellite positions in the slots, so a shift of
the time base between the two runs does not matter, and each used slot's
range minus the clean twin's is the injection and nothing else: no
receiver error, no reference error, no filter in the way. A least-squares
fix on those differences per system reads the injected position and clock
offset back exactly, the range rates give the velocity and drift, and with
the scenario struct the tool prints what was intended next to what the
ranges carry, the epochs where an offset was intended and nothing changed
(a constellation the injection missed), and the epochs that changed while
nothing was intended (the logs are not twins, or the host's ranges depend
on its own state). spoofProfile's reading against the reference is clouded
by whatever the reference has of its own (a time offset to the receiver
shows as an along-track error, a system with uncorrected atmosphere as a
D-clock pair), so this is the check to run first after wiring an injection.
`tools/pairingLogRates.m` reads the range rates and satellite velocities
out of the pairing log for both tools.

`tools/matrixRow.m` and `tools/matrixTable.m` turn one spoofed run into
one row of the matrix table. From the gate log: the latch delay from tOn,
the monitor and axis that fired and its ratio, the largest SS and CPI
ratio while the spoof was on and on the clean armed epochs, the hand-back
delay from tOff, the coast length, the vetoes, the false alarms (latches
outside the window and the hand-back) and the fault counts. From the nav
solution against the truth, with the mean error over the minute before
tOn taken out: the error at the latch, the largest horizontal excursion
until the hand-back, the error at tOff and its mean over the window (how
far the nav followed), and the error and the sigma carried at the
hand-back. The log carries the sigma of the protected solution every
epoch (`coastSig`, the gate's `nav.sigmaPosition`: the host's P in
NOMINAL, the coast's own covariance through COAST and PROBATION), so the
row reads the coast's own protection level at its last epoch,
`K_MISSED_DETECTION` times that sigma, and sets the nav error at the
hand-back against it per axis. The protection level read there before
was the monitors', on the trial's windows at the hand-back epoch, which
is not the coast's; a log without `coastSig` still gives it, named as
such. After a latch it prints the re-validation through the coast,
per epoch the rows the host handed over, the chi-square against its
threshold, pass and dwell, and says whether the probation opened while
the spoof was still on, with fewer rows than before the latch (the host
dropped the rows that saw the step most, its spike filter) or with q far below its threshold
on a full row set (S carrying an R the host scaled up). The printout is
sections of short lines and tables, one head a section: the run, the
latch, the creep read, the hold, the modes, the returns, the margins,
the CPI against the coast, the re-validation, the course of the hold,
the nav error, the re-latches each with the hold it started, the false
alarms and faults; `help matrixRow` says what
each line means. The log holds the mode after an epoch, and the ratios an
epoch carries are those of the mode it was run in, the mode logged on the
epoch before. So the CPI against the coast is read on the epochs run in
COAST, while the spoof was on and up to the hold limit: a latch epoch and
a veto epoch are logged COAST and carry the ratio of the monitors that
sent the gate there, the epoch a probation opens on is logged PROBATION
and carries the coast's, and past the hold limit the ratio no longer
holds the dwell. The course of the hold names each line by the mode it
was run in. matrixTable prints the rows as one table, a dash where a run
has no such number. Its first column is the row's number: 1, 2 and so on
in the order the rows are handed over, or the numbers given as a second
input where the list is not the rows from the first on in order.

The re-admission tests of the gate, the re-validation in COAST and the
first probation window, use the coast covariance bounded by
`CST_spfParam.COAST_SIGMA_MAX` (`STRUCT_SPF.boundCoastCov`), so a spoof
the coast cannot vouch against stays refused for as long as it lasts,
up to the hold limit `CST_spfParam.COAST_BUDGET_EPOCHS`, instead of
being admitted once the coast's own uncertainty has grown over it; past
that limit the article's recovery re-admits through the probation and
flags the hand-back (`handbackUncertified`). The dwell also needs the CPI of the innovations against the coast
below T_N, so what the monitors would latch on is not re-admitted;
`docs/HOST_DECISIONS.md` section 9 has the measurement behind it. Through
the warm-up the monitors run in shadow and a shadow alarm restarts the
arming count, so a start transient delays the arming instead of latching
right after it (section 10). The return path (section 12) keeps long
INS-only coasts beside the anchor and reads a latch, or a COAST epoch, as
the end of a followed spoof when the nav had wandered from the long coast
by more than that coast's own protection level and the GNSS lands back on
it within that level: the nav is corrected back to the inertial
truth and the clean GNSS is re-admitted in seconds instead of being
refused as a spoof. The gate's coasts are propagated with its own Q from
the IMU datasheet along the host's Phi (section 13, `SPF_coastQ`, under
`COAST_Q_DATASHEET`), and the host's P is read with sigma floors on the
states its own consistency read shows it underestimates
(`COAST_SIGMA_FLOOR_*`); both are off in the repository, so the test
references stand, and on in the host's constants. The floors stay in the
gate: the covariance the host takes over at a latch and at a return is
the coast's with the floors taken back out by `SPF_unfloorCov`, so a
latch does not write them into the host's filter. The S the monitors
read carries the same covariance (section 14, `SPF_floorInnovCov`): the
floors' increase and a clock floor on the receiver clock bias states
(`CPI_CLOCK_STATES`, `CPI_CLOCK_SIGMA`) added as H dP H', so that a
shift common to every range reads as the clock it is and not as
position, which a clock held at the host's P after minutes of aiding
made it do; off in the repository likewise.

`tools/measNoiseCheck.m` shows the measurement noise the gate was handed,
epoch by epoch over a window: the range rows in the record, the largest
sqrt(R) against the run's nominal, the rows whose R is scaled and the
innovation there, and with records from `STRUCT_SPF.setKfMeasBoth` or
`kfMeasFromUpdateBoth` the host's own R beside the gate's and the rows the
host left out. Its verdict says whether the gate's R is scaled in the
window (the host hands the gate the R it applies, the old interface) or
stays at the nominal while the host's is scaled (the interface change is
in). On the vehicle data the host scales R on a spoofed epoch from 5 m to
up to 15 m per row, which is what kept a 20 m step below the CPI threshold
and re-validated a 30 m coast into the spoof.

`tools/imuModelCheck.m` reads an IMU model's injected error against the
datasheet: the model's output with its error terms on minus the output
with them off on the same input, or the model's own error terms one at a
time, as delta angles and delta velocities per sample. Per axis it prints
the constant part (the run's turn-on bias), the per-sample sigma, the
overlapping Allan deviation, the random walk read at 1 s and the floor
beyond 10 s with the bias instability it implies, each as a ratio to the
datasheet, and says whether the floor was reached within the record. The
gate's coast covariance is honest only if the IMU the host simulates emits
the datasheet it is designed against; this is the measurement that says
so without any trajectory (the static run). `tools/imuModelTerms.m` reads
the host's record of the model's terms directly, one element per sample
or a struct of arrays, with the sample times: the noise terms for their
densities, the bias-stability terms for their sigma and floor, the walks
for their slope, the constants of the run, the sums against the sum of
the terms, and, with the model's input and output beside them, how the
output is composed and whether the recorded terms are all the model adds.

`tools/coastDriftCheck.m` reads an INS-only coast, the GNSS switched off
at tOut, against two predictions along the host's own accumPhi: the
host's P with its accumQ, and the same P at tOut with the datasheet Q on
the inertial states (velocity from the VRW, tilt from the ARW, the bias
states from the in-run stability and the walk). It tabulates the measured
nav error, the logged sigma, the two predictions and the sensor-only
growth at 5 to 120 s into the coast and at its end, with the errors-off
run's error beside them, and says whether the datasheet explains the
coast and by how much the host's P overstates it. Given the gate's floor
lists it adds the column the gate itself carries, the host's P at tOut
floored with the datasheet Q, and it solves for the heading sigma at tOut
that would explain the coast along the host's Phi: the heading floor one
coast asks for. This is the measurement the gate's own Q is validated
against, on the twin and later on the vehicle.

`tools/navConsistency.m` asks whether the host's P describes its own
errors: per state group (position, velocity, tilt, heading, the two bias
sets) the rms error against the rms sigma the filter carried over the
aided windows, their ratio, the same ratio with the mean error removed
(a constant offset between the nav and the truth, a reference-point or
datum offset, is no business of P) and the share of epochs beyond 3
sigma. A consistent P reads near 1 with 0.3 % beyond; a P three times
the error reads 3; an overconfident P reads below 1 with many epochs
beyond. This
is the criterion for the host's Q, since nav accuracy on a good GNSS
rewards an obedient filter rather than an honest one.

`tools/leverArmCheck.m` reads the host's lever-arm compensation from the
records: the rate-row innovations projected along and across the heading,
regressed on the yaw rate over the turning epochs. The slope is the
effective arm error in metres, an along-body error showing across track;
the turning rms against the straight-leg rms says whether the turns carry
anything the legs do not. A heading that steps at every turn and holds
between them is what an uncompensated arm looks like through the filter.

`tools/cpiReplay.m` replays the CPI monitor on the saved spfMeas records
over a window and prints, per epoch and axis, the offset the CPI
projection reads in metres, the sigma of that reading (and what R alone
would give), the deadband-floored normalised value, the ten-epoch sum
from SPF_cpiMonitor itself and the gate log's value at the same epoch, and
the position sigma the host carries. It says whether the gate was fed
these records (the replay matches the log), how large the offset read is
and for how many epochs it stays above B, and whether the host's P
inflates S and so desensitises the monitor. With the mode 'host' and
records that carry the host's pair it replays what the gate would have
read on the old interface. With the mode 'nominal' it
puts the nominal R back (the run median per row type, S rebuilt as
S minus the logged R plus the nominal R) and replays the monitor as the
gate would read it had the host handed it S with its nominal R, so the
effect of a host that scales R on large innovations is measured on the
spoofed runs and on the clean run without any change to the host. A
minimum range-row count makes epochs below it not count, the rule that
keeps a partial outage's few reflected rows from reading as tens of
metres in the one-axis projection, measured the same way. Per axis it
lists every run of the ten-epoch sum above a quarter of the threshold
with its time and value, so the near misses of a clean run are read
along with the largest. Beside the replay it runs a row screen, a
diagnostic that is not in the gate: per epoch the range rows are fitted
by one position shift and one clock per system with the replay's R, a
row beyond three sigma of the fit is dropped, the worst first, while the
fit keeps a degree of redundancy, and the projection and the ten-epoch
sums are read again on the rows left. A spoof that shifts the position
moves every row together and drops nothing; a reflected or re-acquired
satellite disagrees with the others and is dropped, so the two sums side
by side say whether a window's reading is a position shift or a few bad
rows. Every window whose sum crosses the threshold (the largest when none
does) is printed epoch by epoch with its rows per system, the shift the
rows imply with their clocks left free and the clock shift per system,
the fit's worst row, the rows dropped and the reading on the rows left,
and ends with what carries the reading: the rows dropped, a common mode of
the set (a receiver clock jump or the biases of a changed satellite set,
which the CPI's projection reads as position because it holds the clocks
at the host's P) or a position shift the rows agree on; given the run's
truth arrays it adds the logged nav's error from the truth on the axis
and says whether the ranges or the nav carry the reading, or both. The
clock shifts of the fit, epoch to epoch, give the receiver's common-mode
steps over the window, rms and the largest with its time. Given a floors
struct (states and sigmas, a clock sigma for the clock columns the range
rows use, or both) it also replays the sums with those floors carried
into S, as S plus H dP H' where they exceed the record's P: what the CPI
would read were its S to carry the gate's covariance, with the offset one
window then latches on, so the cost and the effect of that change are
read on the log before the gate is touched.

`tools/ssReplay.m` is the same for the SS test, at several window lengths
at once. From the saved records and the propTel the gate received it
keeps the windows the gate keeps in NOMINAL, their separations and coast
covariances, and reads every length from one bank: a gate with a window
of N epochs tests the windows of 1 to N - 1 increments, with the k_FA
its length gives from the SS false-alert budget. The log holds the mode
the gate left each epoch in, so the test is replayed on the epochs the
gate entered in NOMINAL: the latch epoch is one of them, logged as COAST
while its test was the NOMINAL one on the host's own update. The bank is
emptied where the gate's pool was: after a latch, on a shadow alarm of the
warm-up, on an input fault and on a re-initialisation, which the log
shows as a protection level of zero. On the armed epochs of a clean
stretch it prints, per length and axis, the bias allowance the stretch
needs for the test to stay silent (the host's rule for B, read per
length; the largest value of that stretch, without margin; at the gate's
own length the log's ssSep and ssSig give a lower bound of it), the
median sigma_SS at the full length, and the slowest drag the length
catches, the least (k_FA sigma_SS + B) over the window age, with the B
given, on the 95th percentile of sigma_SS, and with the B the stretch
needs. That figure is a lower bound, for a drag along one axis that the
filter follows without lag: a nav that trails the drag and a drag between
two axes need a faster one. A length whose B given is below what the
clean stretch needs is marked, since its floor and its alarms are then
not a spoof's. On a spoofed run, given tOn and tOff, it prints per length
the first epoch the test would have alarmed and the largest ratio while
the spoof is on, and apart the same two from tOff on, where a spoof the
nav followed steps back, all up to the logged run's first latch, that
epoch included: the span over which the records are the host's own
updates. At that first alarm it reads the anchor a latch would fall back
on: the separation the oldest window over its threshold holds, position
and velocity, its age and its coast sigma, against the separation of the
coast `WINDOW_LENGTH` increments back, the CPI's clean close the gate
falls back on, and the difference, which stays in the hold; the first is
the one `SS_ANCHOR_OWN` takes. With a log it also says whether the replay at the gate's own
length gives the log's ssRatio back, the epochs after each hand-back left
out, where the gate still tests the windows of its probation; a
difference is printed as a warning that says what differs, from the log's
own ssSep, ssSig and ssRatio: the k_FA and the B the log was made with,
whether the windows it names are in the bank, which they are when the log
and the records are on the same epochs whatever the constants, and
whether their sigma_SS agrees, which the coast Q and the sigma floors on
the path decide. When the constants agree and only some epochs differ it
lists the stretches they come in, on which side the replay reads, and on
the readings that differ whether the gate's window is in the bank and
with which sigma_SS: a window the replay does not hold, a coast
covariance that differs on some epochs only, or a window the gate had
dropped. The tables are the reading of the constants on the path. It is the measurement behind a window length and an allowance
of the SS detector's own, made on the records before the gate is touched.

The two monitors are two detectors over one hold: the pool keeps a bank
of windows for each, opened on the same epochs, the CPI's `WINDOW_LENGTH`
long and the solution separation's `SS_WINDOW_LENGTH` long, tested with
`K_FALSE_ALERT` at that length and the allowance `SS_NOMINAL_BIAS`. The
repository keeps both lengths at 10 and both allowances at zero, where
the pool is the single bank of the published design, byte for byte.
With `SS_ANCHOR_OWN`, false in the repository, a latch by the separation
alone on a window that opened in armed NOMINAL before the anchor's falls
back on that window's own coast, every state with it: it makes a latch
on a followed drag hold, and a false separation alarm on an older window
a hold to the limit.
`docs/HOST_DECISIONS.md` section 19 has the measurement behind a longer
separation window and what it does not change. `tests/test_ssOwnWindow.m`
runs the gate with a separation window of 40 and of 3 epochs beside a
CPI window of 10, on a copy of the constants written to a temporary
folder, and sets its log against `ssReplay`.
With `CPI_ANCHOR_BEFORE`, false in the repository, a latch with the CPI
alarming falls back on the coast that started before its alarming
window, `2 * WINDOW_LENGTH - 1` increments back where the anchor is
`WINDOW_LENGTH` back, where the alarm crept up: a drag that takes longer
than one window to alarm has already moved the anchor. The alarm crept
up when the reading of the alarming axis, through the anchor's own
window, was beyond the allowance on one side on all its epochs but one
at most and larger late than early; a jump keeps the anchor. It
needs a separation window of at least `2 * WINDOW_LENGTH`.
`docs/HOST_DECISIONS.md` section 20 has the measurement behind it and
what it does not do, and `tests/test_cpiAnchorBefore.m` runs it through
the gate.
`tools/latchReplay.m` replays the gate over the saved records of a run
up to its first latch and prints which coast it falls back on, the
reading that choice is made on, on how many of the armed epochs before
the latch the anchor carried the mark, and what each of the two coasts
takes out of the nav: the records of a run made with one setting of the
switch replay the latch of the other. Given times, it carries the
difference of the two coasts on through the hold by the logged Phi.

`runCompare` ends the outage at the first logged P that falls by more than
30% inside the given interval (the first update back, or a reset): the
drift, the trace fit and the budget stop there, so a tReacq given too late
does not pull post-hand-back samples into the INS-only fit.

`tools/designConstants.m` is the offline design step (quickstart step 2) on
recorded data: from the same spfMeas records it takes Eq. 20 per monitored
axis on every usable epoch, keeps as the design sky the 5th percentile over
the epochs the gate would be armed on (enough rows and a protection level
inside `ARM_PL_MAX`, from the P diagonal; the whole-run minimum sits on the
first epoch after an outage and is printed for information only), solves the
window length per axis where the missed-detection requirement is reachable,
and prints the CPI threshold, SS gate and PL multiplier at the window used
next to the values in `CST_spfParam`. When the requirement is out of reach,
as it is for a code-based filter against a 0.1 m spoofer, the current window
is kept, the constants come out equal to the published ones, and the tool
prints what the data does set: the constant offset per axis the CPI sees
within one window on the median sky, at the threshold and at the
missed-detection probability, `CPI_NOMINAL_BIAS` included (given as an argument
or read from the `CST_spfParam` on the path). With the P diagonal it also
reports the epoch from which the protection level allows arming. S carries
the host's P and R, so it is rerun after every change of Q or R.

## Printable copies

`docs/pdf/` holds PDF renderings of this README, `docs/HOST_DECISIONS.md`,
`docs/REVIEW_FINDINGS.md` and `docs/CONCEPTS.md` (separation, coast, P_C /
P_KF, anchor and warm-up explained in question-and-answer form), plus
`ALL_DOCS.pdf` with all of them in one file.
Regenerate after editing the Markdown with `docsToPdf` (a MATLAB
function in `tools/`): it writes the HTML files itself and calls Edge or
Chrome headless for the PDF step; without a browser the HTML files can be
printed from any browser.

## Code generation

The runtime path (`SPF_gate` and everything it calls) is written for
MATLAB Coder: fixed-size padded buffers, one struct layout per type from
`STRUCT_SPF`, `uint8` enumeration modes, no cells, varargin, dynamic
fields, function handles or try/catch. `tools/codegenSpoofMonitor.m`
(MATLAB only) runs `coder.screener` on the call tree and builds a C library
with the entry-point types taken from the `STRUCT_SPF` zero constructors.
The gate must only run in navigation mode (see the alignment section of
`docs/HOST_2HZ_WIRING.m`).

## Regression

`reference/` holds the console output of both scripts from the author's
MATLAB run; the current engine reproduces it exactly on MATLAB. `tools/octave_shim/`
lets everything run under GNU Octave (event epochs differ by the RNG stream).
