# NOTES.md: session hand-off

Read this first in a new session, then `README.md` (what the gate is and
what each file does), `docs/HOST_DECISIONS.md` (every host decision and the
measurement behind it) and `deploy/README.md` (what the host receives).
The standing rules of the work are in `CLAUDE.md`. Last update: the session
that planned the two-detector split, built the SS replay and the altitude
cross-check and studied the hold limit. Sections 8 to 11 are that session.

## 1. Where the work stands

The gate is built and runs on the host in its final form: the SS and CPI
monitors, COAST and PROBATION, the re-validation on the bounded coast
covariance, the return path with its protection-level yardstick, the hold
limit `COAST_BUDGET_EPOCHS` with the article's recovery past it (hand-back
flagged `handbackUncertified`), the long-coast telemetry in `info` and the
log, the coast's own sigma in the log. The Doppler episode screen exists in
the repository and in deploy but the host runs with it off, by the user's
decision.

The remaining work is the injection matrix on the clean long run as twin,
its table, and the items deferred until the table exists.

In progress since: the split of the gate into two detectors, SS and CPI,
each with its own parameters, under one hold (section 8); the altitude
cross-check on the pressure altitude (section 11).

What the next session starts from, in this order:

| waiting on | then |
|---|---|
| the user's three printouts of step 2, `ssReplay` on run 14 and on rows 7 and 10 (section 8) | choose the SS window and B from them, then steps 3 to 5 of the split, one change per run |
| the user's answer on the order of work of section 10: the host's reset rule, the range-row rule, the 700 s static step run | the range-row rule is the one gate change among them: replay rows 3, 4, 9 and 10 with it first |
| a clean flight log through `altCheckReplay` (section 11) | `NOMINAL_BIAS` and `Q_HEIGHT` for the host, and whether a slower reference for level drags is wanted |
| the corrections of documents listed in section 9 | the header of `CST_spfParam.m` and section 9 of `docs/HOST_DECISIONS.md` on the recovery past the limit: a runtime file, so with the suite and the deploy check |

## 2. The injection matrix

All rows on the same stretch of the clean long run unless noted, the
scenario on from 1300 s to 1400 s. The user's workspace holds each run as
`runInjN` (nav at 100 Hz, `tKf`, `navPos` in rad rad m, `tTrue`, `truePos`),
`spfLogInjN` (the gate log), `recSPFmeasInjN` (the gate's records per
epoch: priorState, postState, innovation, obsMatrix, innovationCov,
numMeas), `loggedDataInjN` (per-epoch host log with `propTel`) and
`hostLog` (columns t, three per-constellation counters, the host reject
flag). The clean twin is run 14 (`runSPF14`, `spfLogRunSPF14`,
`recSPFmeasSPF14`). Each row is produced with
`matrixRow(spfLogInjN, runInjN.tKf, runInjN, scn, name, 2300)` and the
table with `matrixTable(rows)`.

| run | scenario | outcome |
|---|---|---|
| 1 | step 10 m N | no latch, followed; under the floor |
| 2 | step 15 m N | row saved in the workspace |
| 3 | step 20 m N | the authority run: latched, held 114 s through the spoof, largest error 12.1 m, hand-back after tOff; its false return led to the yardstick; identical after the hold-limit change |
| 4 | step 30 m N | latched, held 117 s, largest error 17.5 m; its clean stretch gave the long-coast statistics below |
| 5 | step 25 m D | no latch at either vertical allowance tried; the vertical floor is about 33 m, set by the clock-height geometry |
| 6 | ramp 0.3 m/s E | followed; latch only at the step back, 10.9 s after tOff when the host's spike filter released the rows; held to the hold limit, 818 m at its end |
| 7 | ramp 1.0 m/s E | same; 918 m at the end of the hold. Rows 6 and 7 end 100 m apart, so the main term is the INS's own drift over the 616 s, not the drag's velocity |
| 8 | clock step 60 m | no latch by design; the host's own clock states let the step leak into position, a host matter |
| 9 | step 20 m N on the busy stretch 450 to 550 s | hold broke at 55 s when the coast had drifted 15 m, hand-back into the spoof at 516.8 s, re-latch at the step back, recovery at 577.7 s |
| 10 | ramp 3.0 m/s E | latched 11.4 s after tOn, CPI on E, the nav 4.9 m east at the latch; held through the spoof, the coast N -16.5 E +15.7 m off at tOff; one probation at 1409.4 s on the rows the spike filter had left, vetoed at 1410.9 s on N when the ranges came back; the clean GNSS refused to the hold limit, hand-back flagged at 1925.9 s, 307 m |
| optional | step 40 m D | the vertical floor from above |

Run 10 against what was expected. The latch came 11.4 s after the onset
and the anchor is the window opened 5 s before the latch, so the coast
started 6.4 s inside the drag; the nav had then followed 4.9 m of the 34 m
the spoof had moved. The check, on run 5, which stayed NOMINAL through
1400 s: its oldest long coast, 86.5 s old at 1400 s, reads N -9.1,
E -8.2 m, 12.2 m, the INS's own drift on that stretch. The log's
separations carry the sign of the KF state, and on this host the nav moves
by the negative of a state increment, as the scripts of section 3 show, so
the reading is the coast minus the nav; rows 3 and 4 confirm it if their
errors at tOff read south and west. Run 10's coast stood at N -16.5,
E +15.7 m at about the same age: the drag left about +24 m east in it by
1400 s, a quarter of a metre per second carried by the anchor, and the
7 m north are not attributable, the two coasts starting 7 s apart. The
INS's own 12 m lies inside the re-admission radius, about 15 to 20 m per
axis, the 16.4 and 15.2 m one window latches on in
`docs/HOST_DECISIONS.md` section 14 and the first probation window's gate
near 20 m; rows 3 and 4 are that case on the same stretch, 12.1 and
17.5 m, handed back. Row 10 stranded on what the drag left in the anchor,
not on the INS. The passes from 1400.3 s came on the rows the spike
filter had left after the step back, which do not see position; the
probation they opened was vetoed, as designed, when the ranges returned
and the trial jumped. From then on the gap grew and nothing could end the
hold before the limit.

Two readings of this row were wrong. The arithmetic written before the
run had the mechanism, an anchor inside the drag, and five times the
size, 1.1 to 1.5 m/s. The reading written right after the run, the INS's
own drift and a hold that ends inside the radius half the time by chance,
ignored that rows 3, 4 and 10 share the stretch and the IMU errors.
Across the run the wander has a median of 19 m in 100 s, at the edge of
the radius, so section 9 of `docs/HOST_DECISIONS.md`, some 100 s and two
to three minutes for the bound's reach, is still optimistic; correct it
with the table. Open on this row: why the latch came at 11.4 s when a nav
that does not follow gives 7 s by section 14's sigma. The row was printed
with the matrixRow before `coastSig`; its PL of 12 km at the hand-back is
the monitors' on windows opened on the coast's own covariance.

Long-coast statistics from run 4's clean stretch, 100 s INS-only coasts:
wander median 19 m, 95th percentile 66 m, maximum 111 m, decreasing along
the run; model sigma median 42.6 m; wander over sigma median 0.45. They
closed two ideas: a long-window drag monitor and a learned drift.

## 3. What the run 7 analysis settled

- The nav followed the 1 m/s drag by 100 m through the host's normal
  feedback and nothing else: velocity hand-overs built 41 m, attitude 49 m,
  position 7 m, biases under 2 m. Sums of hand-overs hide this because a
  velocity or tilt correction counts by its time integral.
- The range-rate rows carried the full 1 m/s step at the first epoch after
  the onset, about 20 times their scatter, and decayed to zero in 26 s as
  the INS caught up. The host's filter weights those rows lightly, so the
  INS lagged the spoof by up to 8 m in position and then caught up.
- The gate's two tests are position-domain, as in the article; an 8 m lag
  sits under the bias allowance, so a 1 m/s drag passes by construction.
  The SS cannot fire first on this host: the CPI reads the lag at once,
  and the SS needs the aided solution to leave the coast by more than
  K times the floored coast sigma plus B, 230 to 300 m at 100 s.
- A clean navstarStatus with injected ranges matches a real attack: a
  signal spoofer cannot move the satellites the victim computes. The
  simulation differs from a real attack in that the receiver's own
  solution, its receiver KF and RAIM stay on clean ranges.
- Rows 6 and 7 stand as gate measurements.

Scripts used, in the workspace names above. The per-epoch hand-over must
be rebuilt from the records; the host's own feedback log is not usable
for a propagation as it stands. The last one replays the gate over a
run's records, which gives a log with every column added since that run,
`coastSig` among them, without a host run; it is the run when the modes
and the arming agree, and it is not when the host reset the gate or left
navigation mode in between.

```matlab
% the INS error the feedback built, propagated with the host's accumPhi, up to the latch
rec = recSPFmeasInj7;  P = [loggedDataInj7.propTel];  t = runInj7.tKf(:);
n = min([numel(rec), numel(P), numel(t)]);  fb = zeros(n, 22);
for k = 1:n-1, fb(k, :) = (rec(k).postState - P(k+1).accumPhi \ rec(k+1).priorState)'; end
k0 = find(t >= 1290, 1);  kLatch = find(t >= 1410.5, 1);  e = zeros(n, 22);
for k = k0:kLatch-1, e(k+1, :) = (P(k+1).accumPhi * (e(k, :)' + fb(k, :)'))'; end
% compare -e(:, 2) and -e(:, 1) with the nav east and north error change since t(k0)

% the east velocity the range-rate rows ask the INS to add; a rate row: velocity partial larger than position partial
cols = [4 5 6 17 19 22];
m = double(rec(k).numMeas);  H = rec(k).obsMatrix(1:m, :);  S = rec(k).innovationCov(1:m, 1:m);  y = rec(k).innovation(1:m);
r = find(sqrt(sum(H(:, 4:6).^2, 2)) > 0.5 & sqrt(sum(H(:, 4:6).^2, 2)) > sqrt(sum(H(:, 1:3).^2, 2)));
Hr = H(r, cols);  use = any(abs(Hr) > 1e-9, 1);  Hr = Hr(:, use);  Sr = S(r, r);
x = (Hr' * (Sr \ Hr)) \ (Hr' * (Sr \ y(r)));  xe = zeros(1, numel(cols));  xe(use) = x;  dV = -xe(2);

% the gate replayed over the records and the propTel it received, with the host's constants on the path
rec = recSPFmeasInj7;  P = [loggedDataInj7.propTel];  n = min(numel(rec), numel(P));
clear SPF_gate;  Lr = SPF_logInit(n);
for k = 1:n, tel = SPF_gate(rec(k), P(k), true, k == 1);  Lr = SPF_logAppend(Lr, tel, rec(k)); end
isequal(Lr.mode(1:n), spfLogInj7.mode(1:n)) && isequal(Lr.armed(1:n), spfLogInj7.armed(1:n))
```

## 4. Decisions in force

| item | decision |
|---|---|
| Doppler screen | off on the host; files kept |
| lever arm | the measured one |
| Q, R, P0 of the host | unchanged |
| coast sigma floors | stay, host values |
| vertical bias allowance | lowered once on the host after the 25 m D row, measured safe against the clean vertical maximum |
| hold limit | `COAST_BUDGET_EPOCHS` 1200, 600 s, one limit for the gate, by the user's decision; priced so far by rows 6, 7 and 10 at 818, 918 and 307 m; the study of section 10 says what to settle before it is lengthened |
| two detectors | SS and CPI with their own parameters under one hold, one recovery and one hold limit, agreed; section 8 |
| PL budget | reports only; a PL-driven recovery was built and withdrawn |
| design rule | as close to the article as it benefits the gate; no mechanism without a measured need; constants never fitted to a trajectory; one change per run |

## 5. Open items

After the table:

- The anchor inside a drag: run 10 is the measured need, about +24 m
  east left in the coast by a 3 m/s drag latched after 11.4 s. Two
  candidates, one change per run. The drag test on the range-rate rows,
  below, latches at the first epochs and puts the anchor before the
  onset. Or, at a latch by the CPI, the anchor that closed before the
  alarming window opened: a CPI alarm speaks of the last N epochs, so the
  certified coast is 9.5 s back instead of 5 s, 1.9 s into run 10's drag
  instead of 6.4 s.
- The hold limit: priced by rows 6, 7 and 10 at 818, 918 and 307 m; the
  user's decision. A stranded hold costs the INS's drift at the limit.
  Section 10 holds the study and the order of work it proposes; nothing
  of it is built.
- Vertical monitor on the pressure-altitude bias state, a separate monitor
  inside the gate: article-style SS with a 30 s window; the clean maximum
  of that state's increment is 2.08 m per 5 s and 4.52 m per 30 s, the
  25 m D step gave 3.96 m and 16.39 m; measure the 60 s figures and the
  whole-record clean maximum first. Expected vertical floor about 14 m.
  Section 11 has the plan this became.
- A drag test on the range-rate rows, if wanted: the measured need is
  run 7's onset; the Doppler screen already computes the rows' velocity
  against the coast's; the receiver's own Doppler behaviour sets the
  allowance and decides whether 0.3 m/s is reachable or only 1 m/s.
- The price of the hold: rows 6 and 7 ended 818 and 918 m off, only 100 m
  apart for drags of 0.3 and 1.0 m/s, where a 0.7 m/s difference carried
  through 616 s would give about 500 m. So the INS's own drift is the main
  term and the inherited velocity the smaller one; the earlier reading here
  said the opposite and was wrong. What a 600 s hold costs on a clean
  anchor is not measured: one static 30 m step kept for 700 s would give
  it. matrixRow sets the nav error at the hand-back against the coast's own
  PL per axis; rows 6 and 7 need the replay of section 3 or a new run to
  carry it.

Done this session: the log carries `coastSig`, the sigma of the protected
solution every epoch, the coast's own through COAST and PROBATION, and
matrixRow reads the coast's PL at the coast's last epoch from it. Tools
only: the host takes `tools/SPF_logInit.m`, `tools/SPF_logAppend.m` and
`tools/matrixRow.m`; no runtime file changed, root or deploy. The row's
fields are the same, so old and new rows still go into one table.

Host-side, for the user:

- The clock states are stiff: the 60 m clock step leaked into position.
- The reset branch has a misspelt struct name in its condition.
- Arming: the host re-armed 5 s after the tunnel while its constant says
  60 s; not reconciled.
- The host's 5 km reset compares the nav with the receiver's solution. In
  a real attack that solution sits at the spoofed position, so during a
  hold the gap opens between a truthful INS and a spoofed receiver and the
  reset would hand the INS to the spoofer. The simulation cannot show this
  because the receiver's solution stays truthful.
- The receiver KF and RAIM run before the injection and never see a spoof.
- What the per-constellation counters in `hostLog` count is not known to
  the notes; they rose at the onset of run 7 and sat at zero for the 10 s
  the step-back rows were held out.

## 6. Mistakes worth not repeating

- Reading sums of hand-overs as the INS motion. Propagate per-epoch
  increments through accumPhi instead.
- A hidden path moving the nav outside the filter was hypothesised twice
  and was wrong both times; the data always came back to the feedback.
- The Galileo slots of the record layout are not tracked satellites; the
  data set has none.
- The PL-driven recovery: admits a 100 s step spoof at 70 s on these floors.
- A sed copy over `deploy/CST_spfParam.m`: that file is distinct.
- The PL matrixRow printed at the hand-back was the monitors', on the
  trial's windows at the hand-back epoch, and was read as the coast's. On
  the synthetic host it is 45 m where the coast's is 82 m. Rows logged
  before `coastSig` keep that number, now named as the monitors'.
- `tests/test_matrixRow.m` called a helper it did not define and passed
  only because the Octave shim supplies one. In MATLAB the call resolves
  to nothing and the test would stop at its last check; read from the
  code, not run there. Defined in the file now.
- An Octave installed without OpenBLAS runs on the reference LAPACK, and
  the suite then read 32 of 33 on the untouched tree: one check of
  `test_coastDriftCheck` rode on a single random realisation, whose shape
  follows the eigenvectors `eig` returns. The check now reads the
  realisation scaled inside and outside the datasheet sigma and passes on
  both. Install as in section 7 before judging a red suite.
- Scaling run 7's lag linearly to a faster drag: the host weights down
  the rows far from the filter, so a fast drag is followed less.
- Explaining a row before reading its twins. Rows on the same stretch
  share the IMU errors, so a difference between them is the gate's state,
  not chance: rows 3 and 4 against row 10.
- The sign of the log's separations. `longSep` and `ssSep` are in the KF
  state's convention; on this host that is the coast minus the nav.
- The deploy equivalence command of `CLAUDE.md` added the tools folder
  after `octaveHeadless` had changed directory and found nothing.
  Corrected there.
- The first `tools/ssReplay.m` read the logged mode as the mode an epoch
  was tested in. The log holds the mode the gate left the epoch in, so
  the latch epoch, the one that alarmed, was skipped: a run the SS itself
  latched printed no alarm. Its test had fixed that behaviour with a log
  edited by hand. Four independent reviewers found it. A replay tool is
  tested on a log from the gate with authority, latch and hand-back
  included.
- A commit made as the last author on the branch took the user's GitHub
  identity, because the tip was a merge made on GitHub. The author is the
  last commit that is not a merge.
- Scratch scripts under the Octave shim: every path is added, absolute,
  before `octaveHeadless`, and nothing is started with `run` or after a
  `cd`, or the stand-in for the mode enumeration is lost.
- A first calibration of the altitude difference took the height change
  and the sink rate from the same sample as the difference. That sample's
  pressure noise sits in both with opposite signs and was read as a
  height term of minus one. Regressors come from earlier samples, and
  that was still not enough: in level flight the smoothed sink is noise,
  and after an hour the height term stood at 375 m per km and the next
  descent was flagged. The regressors are now zero while the sink is
  inside its own noise.
- The cross-check as first built also froze for good after a bad start in
  a dive. Twelve test flights with one level leg of two minutes showed
  neither fault; a reviewer's Monte Carlo over thousands of flights did.
  A statistical function is tested at scale, and its test flight holds
  the long quiet stretch as well as the event.

## 7. The session's environment

The cloud container has no Octave unless the environment's setup script
installs it. Before the suite:
`apt-get update -qq` and
`apt-get install -y -qq --no-install-recommends octave octave-statistics libopenblas0`,
about two minutes. This gives Octave 8.4 with statistics 1.6.3 on
OpenBLAS, on which the suite reads 37 of 37 in about 25 minutes, up to
45 when other jobs share the four cores.

Studies with several agents: this machine runs two agents of a workflow at
a time and each takes half an hour or more when it runs Octave, so a
study of several designs goes as one small workflow per design, not as
one large one.

## 8. The two-detector split

Agreed with the user: the SS and the CPI become two detectors inside one
gate, each with its own window length, its own B, its thresholds from the
article's formulas at its own N, and its own anchor rule, the anchor from
before its own alarming window. One hold, one recovery and one hold limit
stay shared.

| step | what | state |
|---|---|---|
| 1 | the B the SS needs at today's length on clean run 14, from the log | done: N 5.06 m at 2992.3 s, E 2.44 m at 2262.8 s, D 2.63 m at 489.2 s, with sigma_SS 0.60, 0.49 and 0.11 m there; under the host's B on every axis |
| 2 | `tools/ssReplay` on run 14 for the B per window length, then on rows 6, 7 and 10 with tWin [1300 1400] for when each length would have alarmed | the tool is built and reviewed; not run by the user yet |
| 3 | split the constants and the window pool with every value unchanged | suite and replays must come out identical |
| 4 | the SS's own B and window length | one host run of row 7 |
| 5 | the anchor rule per detector | one host run of row 10 |

```matlab
% step 2, with the host's constants on the path
P14 = [loggedDataSPF14.propTel];                 % the host log of run 14, whatever it is called
r14 = ssReplay(recSPFmeasSPF14, P14, runSPF14.tKf, spfLogRunSPF14, [10 20 40 80 120 160 240]);
P7  = [loggedDataInj7.propTel];
r7  = ssReplay(recSPFmeasInj7, P7, runInj7.tKf, spfLogInj7, r14.windows, 1.5 * r14.needB, [1300 1400]);
```

What to expect from step 2, an estimate only: with sigma_SS growing as
the long-coast model does, 42.6 m at 100 s, the slowest drag the SS
catches is near 1.2 to 1.4 m/s at a window of 12 to 17 s for an allowance
of some metres, and a nav that trails the drag needs 1.3 to 1.4 times
that. So the SS's own window may close part of the gap between row 7,
1 m/s followed, and row 10, 3 m/s caught by the CPI, not all of it.
Numbers that follow the split: PROBATION_LENGTH 18 covers a CPI window of
10, not an SS window of 40 to 80; an SS latch on an older anchor raises
the sigma at the latch, which is the floor of the bound in the dwell.

`tools/ssReplay.m` keeps one bank of windows and reads every length from
it. `README.md` says what it prints. Its first version dropped the latch
epoch and was corrected after an independent review, see section 6.

## 9. A hold as the code runs it

Read by four independent readers at commit ceada9d, each point against
its line. Where the documents say otherwise the code is right and the
documents are still to be corrected: the header of `CST_spfParam.m` and
section 9 of `docs/HOST_DECISIONS.md` on the recovery past the limit.

- The bound per state is the larger of COAST_SIGMA_MAX and the coast's
  sigma at the latch, not their sum. After a return the sigma at the
  latch is the long coast's, tens of metres.
- Past the hold limit the CPI against the coast is no longer a condition:
  the chi-square on the coast's own covariance alone opens the probation,
  whose windows open on that covariance. It is not automatic: an offset
  outside the coast's own covariance stays refused past the limit.
- `handbackUncertified` is set only when the probation OPENED past the
  limit, and lasts one epoch. A probation opened before the limit commits
  unflagged up to 18 calls after it.
- The limit counts gate calls and acts from call 1201. The earliest
  flagged hand-back is 1228 calls, 614 s at 2 Hz, after the latch.
- An epoch with fewer than REVAL_MIN_MEAS rows neither counts nor resets
  the dwell, and a call with no rows counts as quiet in a probation. Rows
  that do not see position can therefore carry a dwell and a probation.
- The re-admission radius is 15 to 20 m on N and E with range rows
  present, 21.7 m on D.
- The long coasts restart in NOMINAL only, only the oldest is read, and
  the return is read at a latch and on COAST epochs only. The yardstick is
  K_MD sqrt(sigN^2 + sigE^2) + sqrt(B_N^2 + B_E^2), about 214 m at the
  median sigma of 42.6 m.
- The wiring note lets the host reset once `resetInhibit` is false or
  `coastBudgetExceeded` is true, and the protection-level part of that
  flag rises about 50 s into a hold on the host's floors. The host's 5 km
  reset is therefore held off for about 50 s, not for the hold.
- No pressure update reaches the coast in COAST or PROBATION.

Not settled: whether the host calls the gate through a receiver outage,
where the wiring note says no and the tunnel run shows 684 flagged epochs
in 342 s; how the host wires the reset; the spike filter's length, 15 s
by its rule and 10.9 s measured; row 9's direction of drift and the test
that passed; the sign of `longSep`.

Six test scripts define local functions in the middle of script code, as
Octave needs them before their first call: `test_coastBound`,
`test_designConstants`, `test_dopplerCheck`, `test_runCompare`,
`test_shadowArm` and `test_updateStepCheck`. MATLAB before R2024a wants
them at the end of a script and would refuse these files. Read from the
code, not run there; a function file, as the newer tests are, suits both.

## 10. The hold-limit study

The user's question: what a hold limit per detector, or a hold in one
detector only, would do, with the aim of holding as long as a very long
attack lasts. Six designs were each drafted, attacked by two critics, one
as the spoofer and one on the evidence rules, and rewritten. Four withdrew
their own mechanism. They agree on the following.

| question | answer |
|---|---|
| a limit per detector | no. One coast, whose drift does not depend on which test latched. The spoofer chooses the test by the shape of his onset, so two limits serve him both ways. Every latch the documents name is a CPI latch, so a second limit cannot be priced. What differs between the two holds, the anchor's age, belongs in the count: start it at the anchor's age and one limit is exact for both |
| a hold in one detector only | no. CPI alone: drags the longer SS window sees are flagged and still followed. SS alone: a step is held only after the nav has moved 8 to 11 m, and in COAST the SS is silent by construction. A limit on one and none on the other: the run without a limit was 1465 m off after 15 min |
| what the limit is | a prior on the length of an attack and a price, not a statistic. An attack longer than the limit gets the nav at the limit, flagged. Every hold that outlives the INS's reach, about 100 to 150 s, runs to the limit, attack or not |
| evidence that could end a hold sooner | none that is safe. A jump back, a standing offset and the range-rate rows are the spoofer's to produce: each rule built on them was steered in scratch runs and withdrawn. Evidence read from the refused signal may keep a hold, never end one |
| aiding the hold | the range-rate rows cannot: given authority they were walked 20 m in 74 s. The pressure row can hold the height, 2 to 13 m against 38 to 73 m at 600 s by the model, with the gate's coast covariance left as it is. Nothing horizontal on this host is beyond the spoofer's reach |

Exits of a hold that need no evidence on position, to be closed before
any longer limit:

- The host's reset. By the wiring note it is released by
  `coastBudgetExceeded`, whose protection-level part rises about 50 s
  into a hold, and it lands on the receiver's solution, which a real
  attack has spoofed. A spoof 5 km away is then handed the nav 50 s
  after the latch. Proposed for the host: no reset while `resetInhibit`,
  released by the hold limit only. Rests on the wiring note, not on a
  run, and the simulation cannot show it.
- Rows that do not see position. A dwell passes and a probation counts
  on range-rate and pressure rows, and on a call with no rows. Run 10
  opened a probation that way at 1409.4 s and was vetoed 1.5 s later
  only because the ranges came back. Proposed for the gate, one run: a
  dwell pass and a probation count need REVAL_MIN_MEAS range rows. In
  scratch runs it held where today's gate handed back unflagged 17 to
  19 s after a latch with the ranges out, and it delayed a clean
  hand-back from 17.5 to 24.5 s when every range was withheld for 11 s.
  A milder form asks it of the probation only. Replay rows 3, 4, 9 and
  10 with the rule before building it: row 4 ended at 17.5 m, at the
  edge of the radius.
- The coast drifting onto the spoof, run 9 at 55 s. No cure found that
  the spoofer cannot operate.

The price of the limit, horizontal: 0.3 to 0.9 km at 614 s measured on
rows 6, 7 and 10; 1.1 km at 475 s in the tunnel; by the model about
0.9 km at 10 min, 3 km at 20 min and 5 to 6 km at 30 min. Near 18 min
the INS itself reaches the 5 km of the host's reset. Against a small
static step a long hold buys nothing: after two to three minutes the INS
is further off than a 30 m step.

Order proposed, one change per run: the host's reset rule; the range-row
rule; the split with its anchors and the count on the anchor's age; one
host run of a 30 m static step kept for 700 s, which prices a hold on a
clean anchor and shows the hand-over at the limit and the second hold;
the pressure update in COAST if the limit goes beyond about 10 min; then
the limit, the user's number, between 10 and about 18 min.

To replay before the anchor rule of step 5 in section 8 is built: an
anchor one window further back helps a latch on an onset, run 10 gains
about 20 m and 0.2 m/s by arithmetic, and hurts a latch at the end of a
followed drag, run 7 may lose up to 110 m at the limit.

Not built, and why: an undo key, a step back equal to the step that
latched unlocking the flagged recovery at once, has no measured need,
since no step row stranded on the host, and a forged undo was admitted
52 m off in scratch. A veto on a standing alarm bridged by the range-rate
rows is unproven on its one case, run 9, where those rows were 0.15 to
0.25 m/s off inside the hold.

## 11. Pressure altitude

The user asked for the pressure altitude as a separate reference: to
know that an attack has started or ended, alone or to tailor the two
detectors, and for the absolute cross-check of the host to become a test
of the difference in time, with a simple filter against the noise of a
fast descent.

What a study of it as a reference inside the gate found. It can show
that a height attack has started. It cannot show that any attack has
ended: the two heights agree at the end of every attack, and all through
an attack that keeps the height true. The filter's own pressure bias
state is calibrated by the GNSS it would judge, so a slow height walk
carries it along. No veto rests on it, and it moves none of the
horizontal rows. What is left, each behind a replay on the saved records
and none built:

| step | what | decided by |
|---|---|---|
| 1 | the CPI's vertical reading on the GNSS rows alone. With the pressure row inside the projection a height step read at about half its size in scratch, which may be what sets the 33 m floor | `cpiReplay` on the clean twin and on row 5 with that row out |
| 2 | a fourth SS axis on the separation of the pressure bias state, only if a height drag row asks for it | `ssReplay` with that state added |
| 3 | the host's pressure-only update in COAST, the gate's coast covariance left as it is, only if the hold limit is lengthened | the height error through the holds of rows 6, 7 and 10 |

Built this session, beside the gate: `SPF_altCheck.m`, the cross-check
as a host function, with `tools/altCheckReplay.m` for a logged flight and
`tools/spoofInjectSol.m` for the simulation; `docs/HOST_DECISIONS.md`
section 18 has the design and what it reaches. It is my own design from
the physics: nothing of the user's draft, its name, its constants or its
conversion is in the repository. The difference in time alone does not
work in a descent, since the difference itself moves with the height by
the atmosphere's temperature error, 4.8 m/s at a sink of 120 m/s and
4 %: the test holds the difference against a calibration of offset,
slope with height and sink term. On a level leg it reads metres, in a
fast descent tens of metres, and at an event the host marks with `reset`
nothing below the absolute limit. Three independent reviews corrected it
before and after its first commit, and a plain fast-minus-slow filter
was measured against it: as good on the level, blind in a descent. Open
options, none built: a slower reference beside the calibration for level
drags under 0.3 m/s, which it learns whole today; the slope kept through
a `reset`, since an event shifts the port and not the atmosphere; judging
at once after a long gap instead of 10 s later.

Waiting on the user: a clean flight log through `altCheckReplay`, which
gives the allowance and the reach on the real sensors, and the two
scripts sent earlier, the change of the pressure bias state over 10, 60,
120 and 240 epochs on run 14 and the characterisation of the altitude
difference on the flight log.

The injection matrix cannot test the cross-check as it stands: the
receiver's own solution in the recordings is truthful. `spoofInjectSol`
called beside `spoofInject` closes that, and the same holds for the
host's 5 km reset, which reads the receiver's solution.
