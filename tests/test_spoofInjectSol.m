function test_spoofInjectSol()
%% test_spoofInjectSol.m
% tools/spoofInjectSol: the scenario's offsets in the receiver's own solution. Outside the scenario's interval the
% solution must come back untouched; a 30 m north and a 300 m oblique step must move the solution, read through ECEF,
% by exactly that NED offset at the true position; 25 m down must lower the height by 25 m and leave latitude and
% longitude; a ramp must carry its velocity; rows and columns must keep their shape; and the solution must be the
% position that spoofInject's ranges describe: a least-squares fix on ranges injected with the same scenario must land
% on it. Run from anywhere: octave --no-gui --quiet --eval test_spoofInjectSol
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'tools'));
randn('seed', 9);  rand('seed', 9);
geo0 = [0.90, 0.10, 2500.0];  vel0 = [40.0, -12.0, 3.0];

%% outside the interval, and shapes
scn = struct('kind', 'step', 'tOn', 100, 'tOff', 200, 'size', 30, 'dirNed', [1 0 0]);
[g, v] = spoofInjectSol(geo0, vel0, spoofScenario(50, scn));
[gc, vc] = spoofInjectSol(geo0', vel0', spoofScenario(150, scn));
ok1 = isequal(g, geo0) && isequal(v, vel0) && isequal(size(gc), [3 1]) && isequal(size(vc), [3 1]) && isequal(vc, vel0');
fprintf('outside the interval untouched, shapes kept -> %s\n', pf(ok1));

%% steps read back through ECEF as the NED offset at the true position
okStep = true;
dirs = [1 0 0; 0 1 0; 0 0 1; 1 1 1 / 3];  sizes = [30 300 25 300];
for i = 1:4
    scn = struct('kind', 'step', 'tOn', 100, 'tOff', 200, 'size', sizes(i), 'dirNed', dirs(i, :));
    g = spoofInjectSol(geo0, vel0, spoofScenario(150, scn));
    dNed = nedRows(geo0) * (ecefOf(g) - ecefOf(geo0));
    okStep = okStep && max(abs(dNed' - sizes(i) * dirs(i, :))) < 1e-6;
end
scn = struct('kind', 'step', 'tOn', 100, 'tOff', 200, 'size', 25, 'dirNed', [0 0 1]);
g = spoofInjectSol(geo0, vel0, spoofScenario(150, scn));
okDown = abs(g(3) - (geo0(3) - 25)) < 1e-6 && abs(g(1) - geo0(1)) < 1e-12 && abs(g(2) - geo0(2)) < 1e-12;
ok2 = okStep && okDown;
fprintf('steps are the NED offset at the true position %d | 25 m down lowers the height alone %d -> %s\n', okStep, okDown, pf(ok2));

%% a ramp carries its velocity and its position
scn = struct('kind', 'ramp', 'tOn', 100, 'tOff', 200, 'size', 1.5, 'dirNed', [0 1 0]);
[g, v] = spoofInjectSol(geo0, vel0, spoofScenario(140, scn));
dNed = nedRows(geo0) * (ecefOf(g) - ecefOf(geo0));
ok3 = max(abs(v - (vel0 + [0 1.5 0]))) < 1e-12 && max(abs(dNed' - [0 60 0])) < 1e-6;
fprintf('a 1.5 m/s east ramp, 40 s in: 60 m east and 1.5 m/s -> %s\n', pf(ok3));

%% the solution is the position spoofInject's ranges describe
S = 9;  RHO = 2.0e7;  up = ecefOf(geo0)' / norm(ecefOf(geo0));
d0 = randn(S, 3);  d0 = d0 - (d0 * up') * up;  d0 = d0 ./ repmat(sqrt(sum(d0.^2, 2)), 1, 3);
elv = 0.25 + 0.9 * rand(S, 1);
los = repmat(cos(elv), 1, 3) .* d0 + repmat(sin(elv), 1, 3) .* repmat(up, S, 1);
satPos = repmat(ecefOf(geo0)', S, 1) + RHO * los;  satVel = zeros(S, 3);
range0 = sqrt(sum((satPos - repmat(ecefOf(geo0)', S, 1)).^2, 2));  rate0 = zeros(S, 1);
scn = struct('kind', 'step', 'tOn', 100, 'tOff', 200, 'size', 250, 'dirNed', [0.6 -0.8 0.2]);
inj = spoofScenario(150, scn);
r = spoofInject(range0, rate0, satPos, satVel, ecefOf(geo0)', [0 0 0], geo0(1:2), inj);
x = ecefOf(geo0);                                            % the fix on the injected ranges, from the true position
for it = 1:6
    dx = satPos - repmat(x', S, 1);  rho = sqrt(sum(dx.^2, 2));
    x = x + (-dx ./ repmat(rho, 1, 3)) \ (r - rho);
end
g = spoofInjectSol(geo0, vel0, inj);
ok4 = norm(x - ecefOf(g)) < 1e-4;
fprintf('a fix on the ranges of spoofInject lands on the injected solution, %.1e m apart -> %s\n', norm(x - ecefOf(g)), pf(ok4));

if ok1 && ok2 && ok3 && ok4, fprintf('=== test_spoofInjectSol PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d ok4 %d\n=== test_spoofInjectSol FAIL ===\n', ok1, ok2, ok3, ok4); end
end

function [p] = ecefOf(geo)
a = 6378137;  e2 = 6.69437999014e-3;
rn = a / sqrt(1 - e2 * sin(geo(1))^2);
p = [(rn + geo(3)) * cos(geo(1)) * cos(geo(2)); (rn + geo(3)) * cos(geo(1)) * sin(geo(2)); (rn * (1 - e2) + geo(3)) * sin(geo(1))];
end

function [c] = nedRows(geo)
sLat = sin(geo(1));  cLat = cos(geo(1));  sLon = sin(geo(2));  cLon = cos(geo(2));
c = [-sLat * cLon, -sLat * sLon, cLat; -sLon, cLon, 0; -cLat * cLon, -cLat * sLon, -sLat];
end

function [s] = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
