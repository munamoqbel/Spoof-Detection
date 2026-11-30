function test_altCheck()
%% test_altCheck.m
% SPF_altCheck on a synthetic flight at 2 Hz: 120 s level at 8000 m, a dive that accelerates at 1 g to a sink of
% 120 m/s, a steady descent to 2000 m, a pull-out and a level leg at 1400 m. The pressure altitude is the
% height through an atmosphere 4 % off the standard one with an offset of 180 m, sampled 0.12 s late with a jitter of
% 0.04 s, its noise growing with the sink rate (0.8 m level, 7 m at 120 m/s) with a burst and a smooth 12 m transient
% at the start of the dive; the receiver's altitude carries 1.2 m of noise correlated over 20 s.
% The start of the dive shifts the static source, and the host marks it with reset for 7 s, to the end of the burst,
% as it marks any such event for as long as the shift lasts.
% 1. The allowance by the host's rule: the smallest B of a coarse grid that keeps six clean flights silent; six other
%    clean flights must then be silent too, and the calibration must have learned the height term by the end of the
%    descent. Two flights that an earlier form of the function ended frozen, hundreds of metres off, must be silent
%    and end within 10 m. Half an hour of level flight and then a descent of 500 m must be silent: a regressor made
%    of noise would have taught the calibration a height term there. With the event not marked, a flag may rise with
%    the transient and must be gone within 30 s. Reported, not asserted: the largest excess the clean flights held,
%    which is the margin of B, and the flight's own unkind cases, an event not marked that leaves a shift of 20 m and
%    samples 0.3 s apart with 0.1 s of jitter.
% 2. Jumps of the receiver's altitude: 30 m on the level leg, flagged within seconds and released after it ends; 100 m
%    in the steady descent, flagged within seconds; reported, at the edge of what the test shows: 4 m on the level leg,
%    40 and 60 m in the descent, and 100 m one second after the reset ends, before the test has armed again.
% 3. Drags: 1 m/s on the level leg is flagged; reported: 0.2 m/s there, which the calibration follows, and 2 m/s in
%    the steady descent, which the height term can learn.
% 4. The absolute test: 1500 m off from the first epoch is flagged at once, 150 m off is not, and the change test,
%    calibrated on a spoof already on, stays silent.
% 5. A gap of 15 s, a reset, and a tenfold noise burst on the level leg: no flag, the window re-arms, the state clears.
%    A flag that stands is not dropped by a gap longer than GAP_MAX. A jump the gate has outgrown is learned, and a
%    later jump is flagged again: the calibration does not stand frozen.
% Run from the repo root: octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; test_altCheck"
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'));
prm = STRUCT_SPF.altCheckParam;
none = struct('kind', 'none', 'tOn', 0, 'tOff', 0, 'size', 0);
truth = altTruth();

%% 1. the allowance by the host's rule, and six other clean flights
GRID = [0 1 2 3 4 6 8 10 15 20];  B = NaN;
for g = 1:numel(GRID)
    prm.NOMINAL_BIAS = GRID(g);  silent = true;
    for seed = 1:6
        r = flyOnce(seed, none, prm, struct(), truth);
        silent = silent && ~any(r.change);
    end
    if silent, B = GRID(g);  break; end
end
okOther = true;  worst = 0;
for seed = 11:16
    r = flyOnce(seed, none, prm, struct(), truth);
    okOther = okOther && ~any(r.change) && ~any(r.absolute);
    worst = max(worst, max(r.ratio));
end
r = flyOnce(3, none, prm, struct(), truth);
kDesc = find(r.t >= 175, 1);
okCal = abs(r.calib(kDesc, 2) - 40.0) < 10.0 && all(r.armed(r.t >= 12 & r.t < truth.tDive)) ...
    && ~any(r.armed(r.t >= truth.tDive & r.t < truth.tDive + 16)) && all(r.armed(r.t >= truth.tDive + 18));
% the event not marked: the transient is a shift like any other; a flag it raises must start with it and be gone soon
nUn = 0;  okUn = true;
for seed = 21:32
    rU = flyOnce(seed, none, prm, struct('unmarked', true), truth);
    if any(rU.change)
        nUn = nUn + 1;  tU = rU.t(rU.change);
        okUn = okUn && min(tU) >= truth.tDive && min(tU) < truth.tDive + 10 && max(tU) < truth.tDive + 30;
    end
end
% two flights an earlier form of the function ended frozen and far off, and the largest excess the clean flights held
okFrozen = true;  held = -Inf;
for seed = [389 1685 1:6 11:16]
    rF = flyOnce(seed, none, prm, struct(), truth);
    if seed > 100
        okFrozen = okFrozen && ~any(rF.change) && median(abs(rF.innovation(rF.t >= truth.tEnd - 60))) < 10.0;
    end
    held = max(held, heldExcess(rF, prm.CONFIRM));
end
% half an hour level, then 500 m down at 20 m/s: a height term learned from noise would flag the descent
truthLong = altTruthLong();
rL = flyOnce(41, none, prm, struct('unmarked', true), truthLong);
okLong = ~any(rL.change) && abs(rL.calib(find(rL.t >= 1795, 1), 2)) < 150.0 && all(rL.armed(rL.t >= 12));
nShift = 0;  nTags = 0;                                      % reported: the flight's own unkind cases
for seed = 21:26
    rU = flyOnce(seed, none, prm, struct('unmarked', true, 'shift', 20), truth);
    nShift = nShift + double(any(rU.change));
    rU = flyOnce(seed + 80, none, prm, struct('lag', 0.3, 'jitter', 0.1), truth);
    nTags = nTags + double(any(rU.change));
end
ok1 = isfinite(B) && okOther && okCal && okUn && B <= 6.0 && okFrozen && okLong;
fprintf('1. allowance by the rule B = %.1f m | six other clean flights silent %d (largest ratio %.2f) | height term at the end of the descent %.1f m per km (40)\n', ...
    B, okOther, worst, r.calib(kDesc, 2));
fprintf('   two flights once left frozen: silent and within 10 m at the end %d | 30 min level then 500 m down: silent %d, height term before the descent %.0f m per km\n', ...
    okFrozen, okLong, rL.calib(find(rL.t >= 1795, 1), 2));
fprintf('   reported: the largest excess held for %d epochs on 14 clean flights %.1f m (negative: that much under the gate)\n', prm.CONFIRM, held);
fprintf('   the start of the dive not marked by the host: %d of 12 clean flights flagged, each within 10 s of it and for under 30 s %d -> %s\n', nUn, okUn, pf(ok1));
fprintf('   reported: not marked and leaving a 20 m shift, %d of 6 flagged | samples 0.3 s apart with 0.1 s of jitter, %d of 6 flagged\n', nShift, nTags);

%% 2. jumps
[dLevel, relLevel] = delays(flyOnce(21, struct('kind', 'step', 'tOn', 60, 'tOff', 100, 'size', 30), prm, struct(), truth), 60, 100);
rJ = flyOnce(22, struct('kind', 'step', 'tOn', 150, 'tOff', 170, 'size', 100), prm, struct(), truth);
dSink = delays(rJ, 150, 170);  onSink = 0.5 * sum(rJ.change(rJ.t >= 150 & rJ.t < 170));
dLevel4 = delays(flyOnce(21, struct('kind', 'step', 'tOn', 60, 'tOff', 100, 'size', 4), prm, struct(), truth), 60, 100);
dSink40 = delays(flyOnce(22, struct('kind', 'step', 'tOn', 150, 'tOff', 170, 'size', 40), prm, struct(), truth), 150, 170);
dSink60 = delays(flyOnce(22, struct('kind', 'step', 'tOn', 150, 'tOff', 170, 'size', 60), prm, struct(), truth), 150, 170);
dFall = delays(flyOnce(23, struct('kind', 'step', 'tOn', 128, 'tOff', 320, 'size', 100), prm, struct(), truth), 128, 320);
ok2 = dLevel <= 5.0 && relLevel <= 12.0 && dSink <= 6.0;
fprintf('2. jump 30 m level: flagged after %.1f s, released %.1f s after its end | 100 m in the descent: flagged after %.1f s, for %.1f s of its 20 s, then learned -> %s\n', ...
    dLevel, relLevel, dSink, onSink, pf(ok2));
fprintf('   reported (NaN: not flagged): 4 m level %.1f s | 40 m in the descent %.1f s | 60 m in the descent %.1f s | 100 m one second after the reset ends, before the test has armed again %.1f s\n', ...
    dLevel4, dSink40, dSink60, dFall);

%% 3. drags
dDrag  = delays(flyOnce(24, struct('kind', 'ramp', 'tOn', 30, 'tOff', 90, 'size', 1.0), prm, struct(), truth), 30, 90);
dDragSlow = delays(flyOnce(24, struct('kind', 'ramp', 'tOn', 30, 'tOff', 90, 'size', 0.2), prm, struct(), truth), 30, 90);
dDrag2 = delays(flyOnce(25, struct('kind', 'ramp', 'tOn', 140, 'tOff', 170, 'size', 2.0), prm, struct(), truth), 140, 170);
ok3 = dDrag <= 25.0;
fprintf('3. drag 1 m/s level: flagged after %.1f s -> %s\n', dDrag, pf(ok3));
fprintf('   reported, first flag after the onset (NaN: none): 0.2 m/s level, on for 60 s, %.1f s | 2 m/s in the descent, on for 30 s, %.1f s. Both are learned while they last; a flag after their end is the jump back\n', dDragSlow, dDrag2);

%% 4. the absolute test
rA = flyOnce(26, struct('kind', 'step', 'tOn', -1, 'tOff', 1000, 'size', 1500), prm, struct(), truth);
rB = flyOnce(26, struct('kind', 'step', 'tOn', -1, 'tOff', 1000, 'size', 150), prm, struct(), truth);
ok4 = all(rA.absolute) && all(rA.suspected) && ~any(rB.absolute) && ~any(rB.change);
fprintf('4. 1500 m off from the start: absolute flag on every epoch %d | 150 m off: no flag of either test %d -> %s\n', ...
    all(rA.absolute), ~any(rB.absolute) && ~any(rB.change), pf(ok4));

%% 5. a gap, a reset, a noise burst, a flag across a long gap, a jump the gate has outgrown
rG = flyOnce(27, none, prm, struct('gap', [40 55]), truth);
rR = flyOnce(28, struct('kind', 'step', 'tOn', 60, 'tOff', 320, 'size', 30), prm, struct('reset', 80), truth);
rN = flyOnce(29, none, prm, struct('burst', [50 60 10]), truth);
kG = find(rG.t >= 55, 1);  kR = find(rR.t >= 80, 1);
okGap = ~any(rG.change) && ~rG.armed(kG) && all(rG.armed(rG.t >= 70 & rG.t < 118)) && ~any(rG.valid(rG.t >= 40 & rG.t < 55));
okReset = any(rR.change(1:kR - 1)) && ~rR.change(kR) && ~rR.armed(kR) && ~any(rR.change(kR:end));
okBurst = ~any(rN.change) && max(rN.noise(rN.t >= 53 & rN.t < 60)) > 4 * median(rN.noise(rN.t >= 20 & rN.t < 45));
% a 50 m jump kept from 60 s, a gap of 10 s from 80 s: the flag must stand through the gap and the re-arming after it
rF = flyOnce(30, struct('kind', 'step', 'tOn', 60, 'tOff', 320, 'size', 50), prm, struct('gap', [80 90]), truth);
okStand = all(rF.change(rF.t >= 65 & rF.t < 118));
% a 100 m jump kept from 165 s: flagged, then outgrown by the gate in the descent and learned; a 60 m jump on the level
% leg at 230 s must be flagged again, which a calibration left frozen under its own gate would not do
rS = flyOnce(72, struct('kind', 'step', 'tOn', 165, 'tOff', 1000, 'size', 100), prm, struct(), truth);
rT = flyOnce(72, struct('kind', 'step', 'tOn', 165, 'tOff', 1000, 'size', 100), prm, struct('second', [230 60]), truth);
okLearn = any(rS.change(rS.t >= 165 & rS.t < 185)) && ~any(rS.change(rS.t >= 215)) && max(abs(rS.innovation(rS.t >= 215))) < 20 ...
    && any(rT.change(rT.t >= 230 & rT.t < 240));
ok5 = okGap && okReset && okBurst && okStand && okLearn;
fprintf('5. a 15 s gap: no flag, the window re-arms %d | a reset clears the flag and calibrates on what it finds %d | a tenfold noise burst: no flag, the scatter follows %d\n', ...
    okGap, okReset, okBurst);
fprintf('   a standing flag holds across a 10 s gap %d | a jump the gate has outgrown is learned and a later one is flagged %d -> %s\n', okStand, okLearn, pf(ok5));

if ok1 && ok2 && ok3 && ok4 && ok5, fprintf('=== test_altCheck PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d ok4 %d ok5 %d\n=== test_altCheck FAIL ===\n', ok1, ok2, ok3, ok4, ok5); end
end

function [r] = flyOnce(seed, spoof, prm, opt, truth)
% one synthetic flight through the cross-check
[t, pressAlt, rxAlt] = altFlight(seed, opt, truth);
n = numel(t);
state = STRUCT_SPF.altCheckState;
r = struct('t', t, 'change', false(n, 1), 'absolute', false(n, 1), 'suspected', false(n, 1), 'armed', false(n, 1), ...
    'valid', false(n, 1), 'ratio', zeros(n, 1), 'excess', zeros(n, 1), 'noise', zeros(n, 1), 'innovation', zeros(n, 1), 'calib', zeros(n, 3));
for k = 1:n
    off = 0.0;
    if t(k) >= spoof.tOn && t(k) < spoof.tOff
        if strcmp(spoof.kind, 'step'), off = spoof.size;
        elseif strcmp(spoof.kind, 'ramp'), off = spoof.size * (t(k) - spoof.tOn); end
    end
    valid = true;
    if isfield(opt, 'gap'), valid = ~(t(k) >= opt.gap(1) && t(k) < opt.gap(2)); end
    if isfield(opt, 'second') && t(k) >= opt.second(1), off = off + opt.second(2); end   % a second jump, kept
    reset = isfield(opt, 'reset') && abs(t(k) - opt.reset) < 1e-9;
    if ~isfield(opt, 'unmarked'), reset = reset || (t(k) >= truth.tDive && t(k) < truth.tDive + 7.0); end   % the host marks the start of the dive
    [state, x] = SPF_altCheck(state, pressAlt(k), valid, rxAlt(k) + off, valid, reset, prm);
    r.change(k) = x.changeSuspected;  r.absolute(k) = x.absSuspected;  r.suspected(k) = x.suspect;  r.armed(k) = x.armed;
    r.valid(k) = x.valid;  r.ratio(k) = x.ratio;  r.excess(k) = x.excess;  r.noise(k) = x.noiseSigma;  r.innovation(k) = x.innovation;
    r.calib(k, :) = x.calib';
end
end

function [truth] = altTruth()
% the truth of the synthetic flight on a 0.01 s grid: height and vertical speed
T_END = 320.0;  H0 = 8000.0;  T_DIVE = 120.0;  SINK = 120.0;  G = 9.81;  H_PULL = 2000.0;  T_PULL = 10.0;
tf = (0:0.01:T_END + 1)';  vz = zeros(size(tf));  h = zeros(size(tf));  h(1) = H0;  phase = 0;  tPull = 0;
for i = 2:numel(tf)
    if phase == 0 && tf(i) >= T_DIVE, phase = 1; end
    if phase == 1
        vz(i) = max(vz(i - 1) - G * 0.01, -SINK);
        if h(i - 1) <= H_PULL, phase = 2;  tPull = tf(i); end
    elseif phase == 2
        vz(i) = -SINK * max(0, 1 - (tf(i) - tPull) / T_PULL);
    end
    h(i) = h(i - 1) + vz(i) * 0.01;
end
truth = struct('t', tf, 'h', h, 'vz', vz, 'tEnd', T_END, 'tDive', T_DIVE);
end

function [t, pressAlt, rxAlt] = altFlight(seed, opt, truth)
% one flight: the pressure altitude through a non-standard atmosphere sampled late, and the receiver's altitude
DT = 0.5;  OFFSET = 180.0;  SCALE = 0.04;  LAG = 0.12;  JITTER = 0.04;
if isfield(opt, 'lag'), LAG = opt.lag;  JITTER = opt.jitter; end
randn('seed', seed);  rand('seed', seed);
t = (0:DT:truth.tEnd)';  n = numel(t);
lag = LAG + JITTER * (2 * rand(n, 1) - 1);
hLate = interp1(truth.t, truth.h, max(t - lag, 0));
vNow  = interp1(truth.t, truth.vz, t);
sigP = 0.8 * (1 + abs(vNow) / 15);
inBurst = t >= truth.tDive + 1 & t < truth.tDive + 7;
sigP(inBurst) = 3 * sigP(inBurst);                                             % the burst at the start of the dive
since = max(t - truth.tDive, 0);
trans = 12 * (since / 2) .* exp(1 - since / 2);                                % a smooth 12 m transient, at its peak 2 s into the dive
pressAlt = (hLate - OFFSET) / (1 + SCALE) + sigP .* randn(n, 1) + trans;
if isfield(opt, 'shift'), pressAlt = pressAlt + opt.shift * min(max((t - truth.tDive) / 1.5, 0), 1); end   % the flow around the port changed for good: a shift that lasts
rho = exp(-DT / 20);  e = zeros(n, 1);  w = randn(n, 1);  e(1) = 1.2 * w(1);
for k = 2:n, e(k) = rho * e(k - 1) + 1.2 * sqrt(1 - rho^2) * w(k); end
if isfield(opt, 'burst')
    inB = t >= opt.burst(1) & t < opt.burst(2);
    e(inB) = e(inB) + 1.2 * opt.burst(3) * randn(sum(inB), 1);
end
rxAlt = interp1(truth.t, truth.h, t) + e;
end

function [truth] = altTruthLong()
% half an hour level at 3000 m, 500 m down at 20 m/s, two minutes level; no event to mark
T_LEVEL = 1800.0;  T_DOWN = 25.0;  T_END = 1945.0;  SINK = 20.0;
tf = (0:0.01:T_END + 1)';
vz = -SINK * double(tf >= T_LEVEL & tf < T_LEVEL + T_DOWN);
h = 3000.0 + cumsum(vz) * 0.01;
truth = struct('t', tf, 'h', h, 'vz', vz, 'tEnd', T_END, 'tDive', 1.0e9);
end

function [held] = heldExcess(r, confirm)
% the largest excess over the gate held for confirm consecutive armed epochs (m; negative: under the gate throughout)
held = -Inf;
for k = confirm:numel(r.t)
    if all(r.armed(k - confirm + 1:k)) && all(r.valid(k - confirm + 1:k))
        held = max(held, min(r.excess(k - confirm + 1:k)));
    end
end
end

function [dOn, dOff] = delays(r, tOn, tOff)
% s from the onset to the change flag, and from the end to its release (NaN where it does not happen)
kOn = find(r.change & r.t >= tOn, 1);
dOn = NaN;  dOff = NaN;
if ~isempty(kOn)
    dOn = r.t(kOn) - tOn;
    kOff = find(~r.change & r.t >= tOff, 1);
    if ~isempty(kOff), dOff = r.t(kOff) - tOff; end
end
end

function [s] = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
