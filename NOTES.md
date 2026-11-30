# NOTES.md: session hand-off

Read this first in a new session, then `README.md` (what the gate is and
what each file does), `docs/HOST_DECISIONS.md` (every host decision and the
measurement behind it) and `deploy/README.md` (what the host receives).
The standing rules of the work are in `CLAUDE.md`. Last update: the session
that turned the six test scripts with helpers in mid-script into function
files, repository at commit 446d016 plus this file.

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
| 7 | ramp 1.0 m/s E | same; 918 m at the end of the hold, which is the followed drag's velocity carried through the coast |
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
| hold limit | `COAST_BUDGET_EPOCHS` 1200, 600 s, until the table prices it; priced so far by rows 6, 7 and 10 at 818, 918 and 307 m; the user leans to a long hold with the host's 5 km reset behind it, but see the open item on that reset |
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
- Vertical monitor on the pressure-altitude bias state, a separate monitor
  inside the gate: article-style SS with a 30 s window; the clean maximum
  of that state's increment is 2.08 m per 5 s and 4.52 m per 30 s, the
  25 m D step gave 3.96 m and 16.39 m; measure the 60 s figures and the
  whole-record clean maximum first. Expected vertical floor about 14 m.
- A drag test on the range-rate rows, if wanted: the measured need is
  run 7's onset; the Doppler screen already computes the rows' velocity
  against the coast's; the receiver's own Doppler behaviour sets the
  allowance and decides whether 0.3 m/s is reachable or only 1 m/s.
- The price of the hold: run 7's 918 m is the followed drag's velocity
  carried through 616 s of coast, not IMU drift. matrixRow now sets the
  nav error at the hand-back against the coast's own PL per axis; rows 6
  and 7 need the replay of section 3 or a new run to carry it.

Done in the session of the coast's sigma: the log carries `coastSig`, the
sigma of the protected solution every epoch, the coast's own through COAST
and PROBATION, and matrixRow reads the coast's PL at the coast's last epoch
from it. Tools only: the host takes `tools/SPF_logInit.m`,
`tools/SPF_logAppend.m` and `tools/matrixRow.m`; no runtime file changed,
root or deploy. The row's fields are the same, so old and new rows still go
into one table.

Commit d4c2607 after it added `tools/ssReplay.m` and
`tests/test_ssReplay.m`, the SS test replayed at several window lengths,
described in `README.md`. These notes did not record it.

Done this session: the six tests that defined their helpers in the middle
of script code are function files, as the newer tests already were. Tests
only: no runtime file changed, root or deploy. Section 8 has what was
checked and what is left to check in MATLAB.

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

## 7. The session's environment

The cloud container has no Octave unless the environment's setup script
installs it. Before the suite:
`apt-get update -qq` and
`apt-get install -y -qq --no-install-recommends octave octave-statistics libopenblas0`,
about two minutes. This gives Octave 8.4 with statistics 1.6.3 on
OpenBLAS, on which the suite reads 34 of 34 in about 21 minutes. The
MathWorks documentation is outside the container's network.

## 8. The tests under MATLAB

Nothing in `tests/` has been run in MATLAB. This section is read from the
code, from a MATLAB-grammar linter and from memory of MATLAB's rules, none
of it observed in MATLAB.

- A test with helpers of its own is a function file: `function test_x()`,
  the body, `end`, then the helpers, each closed by `end`. Octave wants a
  script's functions defined before their first call, MATLAB before R2024a
  wants them at the end of the script, so a script that calls a helper
  above its definition serves only one of the two. The six that did are
  function files now: `test_coastBound`, `test_designConstants`,
  `test_dopplerCheck`, `test_runCompare`, `test_shadowArm`,
  `test_updateStepCheck`. Their console output is byte for byte the one
  before, under Octave.
- The scripts that remain, `test_monitors`, `test_variable_numMeas`,
  `test_shadow_mode`, `test_feedback_split`, `test_error_handlers`,
  `test_matrixInv`, `test_kfMeasBoth` and `run_scheduler_test`, have at
  most the helper `pf`, at their end, where MATLAB accepts it. Octave gets
  `pf` as a file from the shim.
- The linter is MISS_HIT 0.9.44: `pip install miss_hit`, then
  `mh_lint --matlab 2022a tests`. It refused the six old scripts at the
  line of their first helper and passes every file of `tests/` now.
- A function file keeps its variables: after `test_coastBound` at the
  prompt the workspace no longer holds `rA` to `rJ`. No file read them,
  and `runAllTests` gives each test a workspace of its own. Under Octave
  the old scripts also left their helpers behind as command-line functions
  for the rest of the session. No file called them.
- The tests that capture a tool's printout with
  `evalc('resA = tool(...)')` create `resA` at run time. As remembered, a
  MATLAB function takes that as long as it has no nested function and no
  function of that name is on the path.
- `tests/test_runCompare.m` is not in `runAllTests.m`. It takes six to
  seven minutes under Octave and prints sixteen PASS lines, no single
  marker. Whether it joins the suite is open.
- To check in MATLAB before anything is changed: the tests up to
  `run_scheduler_test` seed with `rng(n)`, directly or through
  `generate_test_data`; `test_designConstants` is the first of those that
  seed with `rand('seed', n)`. As remembered, `rng(n)` raises an error
  once a call of the second kind has put the session's generator in its
  legacy mode. If so, `runAllTests` in one MATLAB session fails every test
  that calls `rng(n)` from there on: `test_imuModelCheck`,
  `test_imuModelTerms`, `test_coastDriftCheck`, `test_navConsistency`,
  `test_leverArmCheck`, `test_kfMeasBoth`, `test_coastBound`,
  `test_shadowArm` and `test_ssReplay`, while each of them alone in a
  fresh session runs. The check is `rand('seed', 5); rng(3)` at the
  prompt. Octave does not mind the mix.
