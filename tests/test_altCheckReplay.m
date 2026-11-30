function test_altCheckReplay()
%% test_altCheckReplay.m
% tools/altCheckReplay on a synthetic clean flight logged at 10 Hz: 90 s level at 5000 m, 40 s descending at 60 m/s,
% 80 s level; the pressure altitude through an atmosphere 3 % off with an offset of 120 m, sampled 0.1 s late, its
% noise growing with the sink rate; the receiver's altitude with 1 m of noise correlated over 20 s.
% 1. The tool must call the function every 0.5 s on the nearest samples, fill the three sink bands, read more scatter
%    in the descent than on the level legs, learn the height term of 30 m per km while descending, raise no flag and need
%    little or no allowance.
% 2. The reach: a 50 m jump must be flagged on the level legs within seconds every time it is tried, a 2 m jump never,
%    a 2 m/s drag on the level legs every time.
% 3. No probing when asked; a reset interval disarms the test there; a 10 s outage of the receiver raises nothing.
% Run from the repo root: octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; test_altCheckReplay"
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'tools'));  addpath(fullfile(here, '..'));
randn('seed', 4);  rand('seed', 4);
DT = 0.1;  t = (0:DT:210)';  K = numel(t);
vz = zeros(K, 1);  vz(t >= 90 & t < 130) = -60;
h = 5000 + cumsum(vz) * DT;
hLate = interp1(t, h, max(t - 0.1, 0));
sigP = 0.8 * (1 + abs(vz) / 15);
pressAlt = (hLate - 120) / 1.03 + sigP .* randn(K, 1);
rho = exp(-DT / 20);  e = zeros(K, 1);  w = randn(K, 1);  e(1) = w(1);
for k = 2:K, e(k) = rho * e(k - 1) + sqrt(1 - rho^2) * w(k); end
rxAlt = h + e;

%% 1. the flight as the function reads it
fprintf('--- a clean flight, probes of 2 m, 50 m and 2 m/s ---\n');
r1 = altCheckReplay(t, rxAlt, pressAlt, [], [], [], struct('jump', [2 50], 'drag', 2, 'every', 20));
ok1 = r1.n == 421 && abs(r1.t(2) - r1.t(1) - 0.5) < 1e-12 && all([r1.bands.epochs] > 0) && r1.bands(3).noiseMedian > 2 * r1.bands(1).noiseMedian ...
    && r1.flaggedAtGiven == 0 && r1.allowance <= 3 && ~any(r1.absolute) && abs(r1.sink(250)) > 50 && abs(r1.heightTerm - 30) < 12;
fprintf('  calls every 0.5 s, three bands, more scatter in the descent, no flag, allowance %.1f m -> %s\n', r1.allowance, pf(ok1));

%% 2. the reach
p = r1.probe;
j2 = p(strcmp({p.kind}, 'jump') & [p.size] == 2 & [p.band] == 1);
j50 = p(strcmp({p.kind}, 'jump') & [p.size] == 50 & [p.band] == 1);
d2 = p(strcmp({p.kind}, 'drag') & [p.size] == 2 & [p.band] == 1);
ok2 = numel(p) == 9 && j50.tried >= 3 && j50.caught == j50.tried && j50.delayMedian <= 6 && j2.tried == j50.tried && j2.caught == 0 ...
    && isnan(j2.delayMedian) && d2.tried >= 3 && d2.caught == d2.tried;
fprintf('  level legs: 50 m jump %d of %d after %.1f s | 2 m jump %d of %d | 2 m/s drag %d of %d after %.1f s -> %s\n', ...
    j50.caught, j50.tried, j50.delayMedian, j2.caught, j2.tried, d2.caught, d2.tried, d2.delayMedian, pf(ok2));

%% 3. no probing, a reset interval, an outage
valid = true(K, 2);  valid(t >= 40 & t < 50, 1) = false;
fprintf('--- no probing, reset held from 60 to 63 s, the receiver out from 40 to 50 s ---\n');
r3 = altCheckReplay(t, rxAlt, pressAlt, valid, [], [60 63], false);
ok3 = isempty(r3.probe) && r3.flaggedAtGiven == 0 && ~any(r3.armed(r3.t >= 60 & r3.t < 70)) && all(r3.armed(r3.t >= 76 & r3.t < 90)) ...
    && ~any(r3.armed(r3.t >= 46 & r3.t < 50)) && isfinite(r3.allowance);
fprintf('  no probe table, disarmed over the reset and the outage, no flag -> %s\n', pf(ok3));

if ok1 && ok2 && ok3, fprintf('=== test_altCheckReplay PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d\n=== test_altCheckReplay FAIL ===\n', ok1, ok2, ok3); end
end

function [s] = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
