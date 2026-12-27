# deploy/ — drop-in runtime set

The ten files here are the gate as it goes into the simulation: the same
code as the copies in the repository root, with a header of five sections
(description, inputs, outputs, assumptions and limitations, requirement
traceability) kept to 76 columns, and inline comments that say what a
line does and point to the paper's equation where there is one. Logic,
signatures, struct layouts and `%#codegen` are unchanged; a scripted
attack and a shadow sweep produce bitwise identical telemetry with either
set on the path. The root copies keep the long design notes.

| file | role |
|---|---|
| `SPF_gate.m` | persistent-state 2 Hz gate |
| `SPF_protectedNav.m` | NOMINAL / COAST / PROBATION FSM |
| `SPF_monitorPool.m` | the two banks of overlapping windows, the CPI's and the solution separation's |
| `SPF_ssMonitor.m`, `SPF_cpiMonitor.m` | per-window SS and CPI tests |
| `SPF_revalidation.m` | chi-square re-validation in COAST / PROBATION |
| `SPF_insCoast.m` | INS-only propagation helper |
| `STRUCT_SPF.m` | struct constructors, window open / close |
| `CST_spfParam.m` | constants (`ARM_EPOCHS` is the repository value 10; the host runs 120. `CPI_NOMINAL_BIAS` is 0 here; the host sets the nominal GNSS excursion it tolerates per axis, in metres. `SS_WINDOW_LENGTH` and `SS_NOMINAL_BIAS` are the solution separation's own window and allowance, equal to `WINDOW_LENGTH` and `CPI_NOMINAL_BIAS` here, and `SS_ANCHOR_OWN` and `CPI_ANCHOR_BEFORE` are false). The copy here holds the published values: a host keeps its own file with its own values and does not replace it with this one. It adds to it the constants that are new, these three since the two detectors were given their own, `SS_NOMINAL_BIAS` at its own `CPI_NOMINAL_BIAS` to start with, and `CPI_ANCHOR_BEFORE` since a latch by the CPI whose alarm crept up was given the coast from before its alarming window, and sets `K_FALSE_ALERT` for the separation's length once that is longer. The CPI's allowance carries its detector's name as the separation's does: a host file that still has it as `NOMINAL_BIAS` renames it to `CPI_NOMINAL_BIAS`, the values unchanged |
| `CST_spfMode.m` | mode enumeration |

Not included, the simulation provides its own: `CST_gnssHybrid`
(`NO_STATES`, `MAX_MEASURES`) and `matrixInv` (`[inv, invalid] = matrixInv(A)`).

The S and R the gate reads (`innovationCov`, `measNoiseCov`) carry the
nominal measurement noise on all the rows the host built. A host that
scales R up on large innovations or drops a satellite for some epochs
after a jump in its range (its spike filter) and so leaves rows out of its own update
hands the gate the nominal pair and its own pair beside it through
`STRUCT_SPF.setKfMeasBoth` or `kfMeasFromUpdateBoth` (`innovationCovHost`,
`measNoiseCovHost`, kept for the record, never read by a monitor); with
`setKfMeas` / `kfMeasFromUpdate` the two pairs are the same matrices.

The re-validation and the first probation window use the coast covariance
bounded by `COAST_SIGMA_MAX` (3 m) on the `COAST_BOUND_STATES`, the NED
position and the receiver clock bias (`STRUCT_SPF.boundCoastCov`; the
host sets the clock index as it sets `MONITORED_AXES`): a spoof larger than what the bound and the
range noise allow, about 24 m here, stays refused for as long as it lasts,
and clean GNSS is re-admitted after a real coast whose drift stays below
that, and the dwell also needs the CPI of the innovations against the
coast below T_N, so what the monitors would latch on is not re-admitted
(from about 14 m here); beyond that the gate stays in COAST until the
hold limit `COAST_BUDGET_EPOCHS`; past it the re-validation, the CPI
hold and the probation's windows run on the coast's own covariance, the
paper's recovery, so the GNSS is re-admitted through the normal dwell
and probation and the hand-back carries `handbackUncertified`. The PL
budget (`coastBudgetExceeded`) only reports. The budget and the nav's
own sigma use the unbounded covariance.

The gate's own coast covariance: with `COAST_Q_DATASHEET` the gate
propagates every coast it keeps (windows, anchor, long coasts, the coast
in COAST) with a Q built from the IMU datasheet along the host's accumPhi
(`SPF_coastQ`: velocity from the VRW, attitude from the ARW, the bias
blocks from their in-run stability and walk, the position without noise,
the host's accumQ on the states the IMU does not drive), instead of the
host's tuning Q, which overstates an INS-only coast several times. The
host's P is read through `COAST_SIGMA_FLOOR_STATES / _VALUES`, raised on
the states its own consistency read shows it underestimates (the heading
of a wheeled vehicle without heading aiding), once per epoch, before a
coast starts from it and before the separation test subtracts it; at a
commit the host takes its own P back, and at a latch and at a return the
coast's covariance it takes over has the floors taken back out by
`SPF_unfloorCov`, so the floors never stand in the host's filter.
`SPF_coastPropTel`, `SPF_coastQ`, `SPF_coastStartCov`, `SPF_floorCov`,
`SPF_floorInnovCov` and `SPF_unfloorCov` are the six
files; the flag, the `IMU_*` values and the `COAST_*_STATES` in the host's
layout are the host's constants. `SPF_rowScreen` is a seventh, optional file
for the host's own measurement setup, not for the gate: the rows of each
type judged against their own fit (ranges to a shift and one clock per
constellation, range rates to a velocity and one drift), the worst row beyond
`SCREEN_K` times its residual's sigma dropped while redundancy remains, kept
rows at the nominal R whatever their misclosure against the filter
(`docs/HOST_DECISIONS.md` section 16). `SPF_dopplerScreen` is an eighth,
for the state update: the range-rate rows held against a velocity coast
that follows the IMU's increment, read as the change of the mechanisation
velocity less the prior error state with the update's own step added back,
and is re-anchored on the rows it accepts, so a receiver whose Doppler goes
wrong on every row at once is held out until it agrees with the IMU again;
its state and constants come from `STRUCT_SPF.dopplerScreenState` and
`dopplerScreenParam`, the host writes the update's velocity step into the
state after each update, and the flag it returns puts the range-rate rows'
R at the host's maximum for the epoch, nothing else (section 17).
`SPF_altCheck` is a ninth, beside the gate and for the host's own use:
the receiver's altitude against the pressure altitude, a loose limit on
the difference itself and a test of its change against a calibration
learned while the two agree; its state and constants come from
`STRUCT_SPF.altCheckState` and `altCheckParam`, the host gives the
pressure altitude in metres from its own conversion and marks with
`reset` an event that shifts the static source, and the two flags it
returns are telemetry (section 18). The S the monitors read is the host's S
plus H dP H' (`SPF_floorInnovCov`): the floors' increase and, on the
receiver clock bias states, a clock floor (`CPI_CLOCK_STATES`,
`CPI_CLOCK_SIGMA`, 30 m): a shift common to every range is a clock, and
the CPI projection reads it as such instead of as position; the
re-validation keeps the bounded clock.

The return path: `RETURN_BANK` long INS-only coasts are kept beside the
anchor, the oldest spanning 80 to 120 s. At a latch and on every COAST
epoch the position the rows ask for is read against it: when the nav had
wandered from that coast by more than the yardstick and the GNSS lands
within the yardstick of it (the coast's own horizontal protection level
at its age, `K_MISSED_DETECTION * sigma_long + B`, never below
`RETURN_WANDER` / `RETURN_RADIUS`; `returnYardstick` in the telemetry),
the event is the end of a followed spoof,
not an onset (`eventReturn`): the nav is corrected back to the long coast,
velocity included, through `nav.applyCorrection` (in COAST too), and the
bound's floor becomes that coast's own sigma, so the clean GNSS
re-validates; the first probation window keeps the short bound.

Through the warm-up the monitors run in shadow: windows open and close as
in NOMINAL, the margins are logged, nothing latches and the alarm flags
stay down, and a shadow alarm restarts the arming count, so the gate arms
only after `ARM_EPOCHS` epochs on which it would not have alarmed.

Use: copy the folder contents next to the host code. Keep the root copies
off the simulation path; they are the annotated reference (design notes,
paper equation mapping, exception-handler rationale). Any change goes into
both sets; the tests in `runAllTests.m` run against the root copies, and
`tools/deployEquivalence.m` confirms the two sets still agree.
