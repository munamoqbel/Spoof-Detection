function test_ssReplay()
%% test_ssReplay.m
% tools/ssReplay on the harness scenario (generate_test_data: a genuine closed-loop KF, 480 epochs).
% 1. Clean data through the gate itself: the replay at the gate's own WINDOW_LENGTH must give the log's ssRatio back on
%    every armed epoch, its k_FA at that length must be K_FALSE_ALERT and grow with the length, the stretch must need
%    no allowance, and the allowance read per epoch must be the one SPF_ssMonitor itself gives on the windows a gate of
%    that length holds, at 10 and at 40 epochs.
% 2. A drag between the floors the tool prints for 10 and for 40 epochs with an allowance of half a metre, injected
%    as the ramp of the generator: the 40-epoch test must alarm while the ramp is on, the 10-epoch test must not, and
%    the printed floors must bracket the drag.
% 3. Window lengths given out of order with one allowance row per length: the lengths are sorted and the rows follow.
% 4. A log with a latch: the epochs the gate was not in NOMINAL do not count and empty the bank, the windows start
%    again one per epoch after it, and the spoofed part ends on the last epoch before the latch.
% Run from the repo root: octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; test_ssReplay"
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'tools'));  addpath(fullfile(here, '..'));
prm = kujur_params();  n = prm.n_states;
kCst = CST_spfParam.K_FALSE_ALERT;  nCst = double(CST_spfParam.WINDOW_LENGTH);

%% 1. clean data, the gate's own log
[~, ~, H_all, ~, ~, Phi, Q, scn, z_all, V, P0] = generate_test_data(prm, 7, 0.0, 0.0, [1 0 0]);
propTel = STRUCT_SPF.setPropTel(Phi, Q);
N = scn.N_total;  m = size(z_all, 1);  t = 0.5 * (0:N-1)';
[rec, pt, L] = runHost(z_all, H_all, V, propTel, P0, n, m, N, true);
fprintf('--- clean data, the log from the gate itself ---\n');
r1 = ssReplay(rec, pt, t, L, [10 20 40]);
okMatch = r1.matchOf == sum(L.armed(1:N)) && r1.matchCount == r1.matchOf && r1.matchOf > 400 && r1.matchMaxDiff < 1e-9;
okK = abs(r1.kFa(1) - kCst) < 1e-9 && all(diff(r1.kFa) > 0) && isequal(r1.windows, [10 20 40]) && abs(r1.dt - 0.5) < 1e-12;
okNeed = all(r1.needB(:) == 0) && all(isfinite(r1.needAt(:)));
% the allowance of an epoch from SPF_ssMonitor itself, window by window
okBrute = true;
for w = [1 3]
    for k = [150 333 471]
        for ia = 1:3
            best = -Inf;
            for j = (k - r1.windows(w) + 1):(k - 1)
                sepJ = zeros(n, 1);  covJ = SPF_coastStartCov(rec{j}.postCov);
                for i = (j + 1):k
                    [sepJ, covJ, rs] = SPF_ssMonitor(sepJ, covJ, rec{i}.postState - rec{i}.priorState, ...
                        SPF_coastStartCov(rec{i}.postCov), SPF_coastPropTel(pt{i}), [0 0 0]);
                end
                if rs.sigmaSeparation(ia) > 0
                    best = max(best, abs(rs.separation(ia)) - r1.kFa(w) * rs.sigmaSeparation(ia));
                end
            end
            okBrute = okBrute && abs(best - r1.need(k, w, ia)) < 1e-9;
        end
    end
end
% sigma_SS by age is the gate's: the window of nine increments at an armed epoch against the log's separation sigma
okSig = all(all(isfinite(r1.sigMed))) && all(all(diff(r1.sigMed) > 0)) && all(r1.sig95(:) >= r1.sigMed(:) - 1e-12);
ok1 = okMatch && okK && okNeed && okBrute && okSig;
fprintf('  log reproduced %d | k_FA %d | no allowance needed %d | SPF_ssMonitor gives the same allowance %d | sigma by age %d -> %s\n', ...
    okMatch, okK, okNeed, okBrute, okSig, pf(ok1));

%% 2. a drag between the floors of 10 and 40 epochs
B = [0.5 0.5 0.5];
fprintf('--- the same clean data with an allowance of 0.5 m: the floors ---\n');
rB = ssReplay(rec, pt, t, [], [10 40], B);
vShort = rB.vFloorGiven(1, 1);  vLong = rB.vFloorGiven(2, 1);
v = sqrt(vShort * vLong);                                     % m/s, between the two floors
[~, ~, H2, ~, ~, ~, ~, ~, z2] = generate_test_data(prm, 7, 0.0, v * 0.5, [1 0 0]);
[rec2, pt2] = runHost(z2, H2, V, propTel, P0, n, m, N, false);
fprintf('--- a ramp of %.3f m/s north on epochs 120 to 180, between the floors %.3f and %.3f m/s ---\n', v, vLong, vShort);
r2 = ssReplay(rec2, pt2, t, [], [10 40], B, [t(120) t(180)]);
on = (120:180)';
okFloors = vShort > 1.5 * vLong && all(rB.needB(:) == 0) && abs(rB.vFloorNeed(1, 1) - min(rB.kFa(1) * rB.sigMed(1:9, 1) ./ ((1:9)' * 0.5))) < 1e-12;
okDrag = max(r2.ratio(on, 2, 1)) > 1 && max(r2.ratio(on, 1, 1)) < 1 && max(max(r2.ratio(on, 2, 2:3))) < 1 ...
    && r2.firstAlarm(2, 1) >= t(120) && r2.firstAlarm(2, 1) <= t(180) && ~(r2.firstAlarm(1, 1) <= t(180)) ...
    && sum(r2.clean) == 119 && r2.exactUntil == t(N) && isequal(r2.window, [t(120) t(180)]);
ok2 = okFloors && okDrag;
fprintf('  floors apart and from sigma by age %d | the long window alarms in the ramp, the short one does not %d -> %s\n', okFloors, okDrag, pf(ok2));

%% 3. lengths out of order, one allowance row per length
fprintf('--- lengths given as 40 then 10, an allowance row for each ---\n');
r3 = ssReplay(rec, pt, t, [], [40 10], [1 1 1; 0 0 0]);
ok3 = isequal(r3.windows, [10 40]) && isequal(r3.bias, [0 0 0; 1 1 1]) && r3.vFloorGiven(2, 1) > rB.vFloorGiven(2, 1) ...
    && isnan(r3.matchCount) && all(r3.armed) && abs(r3.vFloorGiven(1, 1) - rB.vFloorNeed(1, 1)) < 1e-12;
fprintf('  lengths sorted, rows follow them -> %s\n', pf(ok3));

%% 4. a log with a latch
L4 = L;  L4.mode(200:260) = 2;
fprintf('--- the gate log with epochs 200 to 260 out of NOMINAL, tOn at epoch 190 ---\n');
r4 = ssReplay(rec, pt, t, L4, [10 40], [], [t(190) t(300)]);
ok4 = all(all(isnan(r4.ratio(200:261, :, 1)))) && all(isfinite(r4.ratio(262, :, 1))) && sum(isfinite(r4.sigAge(270, :, 1))) == 9 ...
    && sum(isfinite(r4.sigAge(199, :, 1))) == 39 && r4.exactUntil == t(199) && all(isnan(r4.firstAlarm(:))) ...
    && sum(r4.clean) == sum(L.armed(1:189)) && ~any(r4.armed(200:260)) && all(r4.maxRatio(:) < 1);
fprintf('  the bank empties over the hold and starts again, the spoofed part ends before the latch -> %s\n', pf(ok4));

if ok1 && ok2 && ok3 && ok4, fprintf('=== test_ssReplay PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d ok4 %d\n=== test_ssReplay FAIL ===\n', ok1, ok2, ok3, ok4); end
end

function [rec, pt, L] = runHost(z_all, H_all, V, propTel, P0, n, m, N, withGate)
% the harness KF over the scenario, its records and, with the gate, the gate's log (the gate has no authority)
kf_x = zeros(n, 1);  kf_P = P0;  rec = cell(N, 1);  pt = cell(N, 1);  L = SPF_logInit(N);
for k = 1:N
    [kf_x, kf_P, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z_all(:, k), H_all(:, :, k), propTel, V);
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, k), V, m, xp, xpP, kf_x, kf_P);
    if withGate
        tel = SPF_gate(kfMeas, propTel, true, k == 1);
        L = SPF_logAppend(L, tel, kfMeas);
    end
    rec{k} = kfMeas;  pt{k} = propTel;
end
end

function [s] = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
