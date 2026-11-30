# NOTES.md: session hand-off

Read this first in a new session, then `README.md` (what the gate is and
what each file does), `docs/HOST_DECISIONS.md` (every host decision and the
measurement behind it) and `deploy/README.md` (what the host receives).
The standing rules of the work are in `CLAUDE.md`. Last update: the session
that closed on the run 7 analysis, repository at commit 67ce99e plus this file.

## 1. Where the work stands

The gate is built and runs on the host in its final form: the SS and CPI
monitors, COAST and PROBATION, the re-validation on the bounded coast
covariance, the return path with its protection-level yardstick, the hold
limit `COAST_BUDGET_EPOCHS` with the article's recovery past it (hand-back
flagged `handbackUncertified`), the long-coast telemetry in `info` and the
log. The Doppler episode screen exists in the repository and in deploy but
the host runs with it off, by the user's decision.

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
| next | ramp 3.0 m/s E | the drag floor measured; expect a CPI latch within seconds of 1300, a nearly clean coast, hand-back soon after 1400 |
| optional | step 40 m D | the vertical floor from above |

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
for a propagation as it stands.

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
```

## 4. Decisions in force

| item | decision |
|---|---|
| Doppler screen | off on the host; files kept |
| lever arm | the measured one |
| Q, R, P0 of the host | unchanged |
| coast sigma floors | stay, host values |
| vertical bias allowance | lowered once on the host after the 25 m D row, measured safe against the clean vertical maximum |
| hold limit | `COAST_BUDGET_EPOCHS` 1200, 600 s, until the table prices it; the user leans to a long hold with the host's 5 km reset behind it, but see the open item on that reset |
| PL budget | reports only; a PL-driven recovery was built and withdrawn |
| design rule | as close to the article as it benefits the gate; no mechanism without a measured need; constants never fitted to a trajectory; one change per run |

## 5. Open items

After the table:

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
  carried through 616 s of coast, not IMU drift.
- Add the coast's own sigma to the log so matrixRow reads the coast's PL
  at the hand-back; today the logged PL is the monitors'.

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
