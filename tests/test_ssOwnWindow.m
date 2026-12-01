function test_ssOwnWindow()
%% test_ssOwnWindow.m
% The solution separation with a window of its own, through the gate itself (SPF_gate over the harness host of
% generate_test_data, 480 epochs), on constants that differ from the repository's: a copy of CST_spfParam.m with the
% values asked is written to a temporary folder and put first on the path.
% 1. Equal lengths, an allowance of half a metre on both detectors, clean data: the two banks hold the same windows,
%    and tools/ssReplay gives the gate's ssRatio back on every armed epoch.
% 2. The same gate on a drag between the floors of 10 and 40 epochs: no latch while the drag is on.
% 3. SS_WINDOW_LENGTH 40 with its K_FALSE_ALERT, WINDOW_LENGTH still 10, the same drag: the gate latches while the
%    drag is on, on the separation and not on the CPI, at the epoch the replay of the records without a gate names
%    for 40 epochs; and the replay at the gate's own length gives its log back on every armed epoch compared.
% 4. The same constants on clean data: no alarm, the protection level of the oldest window, the separation bank
%    filled to 39 windows while the CPI's holds 9, and the log given back by the replay.
% 5. A length of 3 for the separation against 10 for the CPI: the shorter bank closes its windows first, the replay
%    gives the log back, and the drag is latched at its step back, on the same epoch and with the same modes after it
%    as with equal lengths.
% Run from the repo root: octave --no-gui --quiet --eval "addpath tools/octave_shim; octaveHeadless; test_ssOwnWindow"
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..', 'tools'));  addpath(fullfile(here, '..'));
prm = kujur_params();  n = prm.n_states;  nAxes = numel(CST_spfParam.MONITORED_AXES);
k40 = sqrt(2) * erfcinv(prm.P_FA_minus / nAxes / 40);          % norminv(1 - P_FA- / nAxes / 40 / 2)
k3  = sqrt(2) * erfcinv(prm.P_FA_minus / nAxes / 3);
src = fileread(which('CST_spfParam'));                         % the copy on the path, the repository's own in the suite
B = '[0.5 0.5 0.5]';
dirA = variantDir(src, 10, CST_spfParam.K_FALSE_ALERT, B, B);
dirB = variantDir(src, 40, k40, B, B);
dirC = variantDir(src, 3, k3, B, B);

[~, ~, H_all, ~, ~, Phi, Q, scn, z_all, V, P0] = generate_test_data(prm, 7, 0.0, 0.0, [1 0 0]);
propTel = STRUCT_SPF.setPropTel(Phi, Q);
N = scn.N_total;  m = size(z_all, 1);  t = 0.5 * (0:N-1)';

%% 1 and 2. equal lengths with an allowance
addpath(dirA);  clear functions
okCstA = double(CST_spfParam.SS_WINDOW_LENGTH) == 10 && all(CST_spfParam.SS_NOMINAL_BIAS == 0.5) && all(CST_spfParam.NOMINAL_BIAS == 0.5);
[recA, ptA, LA] = runHost(z_all, H_all, V, propTel, P0, n, m, N, 1);
fprintf('--- equal lengths, an allowance of 0.5 m, clean data ---\n');
rA = ssReplay(recA, ptA, t, LA, [10 40]);
vShort = rA.vFloorGiven(1, 1);  vLong = rA.vFloorGiven(2, 1);  v = sqrt(vShort * vLong);
[~, ~, H2, ~, ~, ~, ~, ~, z2] = generate_test_data(prm, 7, 0.0, v * 0.5, [1 0 0]);
[recA2, ptA2, LA2] = runHost(z2, H2, V, propTel, P0, n, m, N, 2);
fprintf('--- the records of a ramp of %.3f m/s north on epochs 120 to 180, without a gate: when each length alarms ---\n', v);
[recF, ptF] = runHost(z2, H2, V, propTel, P0, n, m, N, 0);
rF = ssReplay(recF, ptF, t, [], [10 40], [0.5 0.5 0.5], [t(120) t(181)]);
rmpath(dirA);  clear functions
ok1 = okCstA && rA.matchCount == rA.matchOf && rA.matchOf > 400 && rA.matchMaxDiff < 1e-9 ...
    && abs(rA.logKfa - CST_spfParam.K_FALSE_ALERT) < 1e-6 && max(abs(rA.logBias - 0.5)) < 1e-6 && isempty(LA.evLatch);
latchA = LA2.evLatch;
ok2 = vShort > 1.5 * vLong && (isempty(latchA) || latchA(1) > 180) && isnan(rF.firstAlarm(1, 1)) && rF.firstAlarm(2, 1) >= t(120) && rF.firstAlarm(2, 1) <= t(180);
fprintf('  equal lengths: the replay gives the log back %d | a drag between the floors is not latched while it is on %d\n', ok1, ok2);

%% 3 and 4. the separation on 40 epochs, the CPI on 10
addpath(dirB);  clear functions
okCstB = double(CST_spfParam.SS_WINDOW_LENGTH) == 40 && double(CST_spfParam.WINDOW_LENGTH) == 10 && abs(CST_spfParam.K_FALSE_ALERT - k40) < 1e-12;
pool = STRUCT_SPF.zeroMonitorPool;
okSize = numel(pool.ssActive) == 40 && numel(pool.active) == 10 && size(pool.ssCoastCovariance, 3) == 40 && size(pool.innovationBuffer, 3) == 10;
[recB2, ptB2, LB2] = runHost(z2, H2, V, propTel, P0, n, m, N, 2);
fprintf('--- the separation on 40 epochs, the CPI on 10, the same ramp through the gate with authority ---\n');
rB2 = ssReplay(recB2, ptB2, t, LB2, [10 40], [], [t(120) t(181)]);
[recB, ptB, LB, poolEnd] = runHost(z_all, H_all, V, propTel, P0, n, m, N, 1);
fprintf('--- the same constants on clean data ---\n');
rB = ssReplay(recB, ptB, t, LB, [10 40]);
rmpath(dirB);  clear functions
kL = 0;
if ~isempty(LB2.evLatch), kL = LB2.evLatch(1); end
ok3 = okCstB && okSize && kL >= 120 && kL <= 180 && t(kL) == rF.firstAlarm(2, 1) && LB2.ssAlarm(kL) && ~LB2.cpiAlarm(kL) ...
    && rB2.matchCount == rB2.matchOf && rB2.matchOf > 100 && rB2.matchMaxDiff < 1e-9 && rB2.exactUntil == t(kL);
armB = logical(LB.armed(1:N)) & (LB.mode(1:N) == 1);
ok4 = isempty(LB.evLatch) && ~any(LB.ssAlarm(1:N)) && ~any(LB.cpiAlarm(1:N)) && rB.matchCount == rB.matchOf && rB.matchOf == sum(armB) ...
    && rB.matchMaxDiff < 1e-9 && sum(poolEnd.ssActive) == 39 && sum(poolEnd.active) == 9 && max(poolEnd.ssWindowAge) == 39 ...
    && max(LB.pl(armB)) > 1.2 * max(LA.pl(armB)) && abs(rB.logKfa - k40) < 1e-6;
fprintf('  the longer separation latches the drag, at the epoch the replay names (%d) %d | clean data: silent, 39 and 9 windows, the log given back %d\n', ...
    kL, ok3, ok4);

%% 5. a separation shorter than the CPI
addpath(dirC);  clear functions
okCstC = double(CST_spfParam.SS_WINDOW_LENGTH) == 3;
[recC, ptC, LC, poolC] = runHost(z_all, H_all, V, propTel, P0, n, m, N, 1);
[~, ~, LC2] = runHost(z2, H2, V, propTel, P0, n, m, N, 2);
fprintf('--- the separation on 3 epochs, the CPI on 10, clean data ---\n');
rC = ssReplay(recC, ptC, t, LC, [3 10]);
rmpath(dirC);  clear functions
ok5 = okCstC && sum(poolC.ssActive) == 2 && sum(poolC.active) == 9 && isempty(LC.evLatch) && rC.matchCount == rC.matchOf && rC.matchMaxDiff < 1e-9 ...
    && isequal(LC.mode(1:N), LA.mode(1:N)) && isequal(LC2.evLatch, LA2.evLatch) && isequal(LC2.mode(1:N), LA2.mode(1:N)) && ~isempty(LC2.evLatch);
fprintf('  a separation shorter than the CPI: 2 and 9 windows, the log given back, the drag latched at its step back as with equal lengths %d\n', ok5);

rmdir(dirA, 's');  rmdir(dirB, 's');  rmdir(dirC, 's');
okBack = double(CST_spfParam.SS_WINDOW_LENGTH) == double(CST_spfParam.WINDOW_LENGTH) && all(CST_spfParam.SS_NOMINAL_BIAS == 0);
if ok1 && ok2 && ok3 && ok4 && ok5 && okBack, fprintf('=== test_ssOwnWindow PASS ===\n');
else, fprintf('ok1 %d ok2 %d ok3 %d ok4 %d ok5 %d back %d\n=== test_ssOwnWindow FAIL ===\n', ok1, ok2, ok3, ok4, ok5, okBack); end
end

function [d] = variantDir(src, ssLength, kFa, ssBias, bias)
% a folder holding a copy of CST_spfParam.m with the separation's window, its threshold and the two allowances asked
txt = regexprep(src, 'SS_WINDOW_LENGTH = uint8\(\d+\);', sprintf('SS_WINDOW_LENGTH = uint8(%d);', ssLength), 'once');
txt = regexprep(txt, 'K_FALSE_ALERT = [0-9.]+;', sprintf('K_FALSE_ALERT = %.15f;', kFa), 'once');
txt = regexprep(txt, 'SS_NOMINAL_BIAS = \[[0-9. ]+\];', ['SS_NOMINAL_BIAS = ' ssBias ';'], 'once');
txt = regexprep(txt, '(\s)NOMINAL_BIAS = \[[0-9. ]+\];', ['$1NOMINAL_BIAS = ' bias ';'], 'once');
d = tempname();  mkdir(d);
fid = fopen(fullfile(d, 'CST_spfParam.m'), 'w');  fwrite(fid, txt);  fclose(fid);
end

function [rec, pt, L, pool] = runHost(z_all, H_all, V, propTel, P0, n, m, N, gateUse)
% the harness KF over the scenario, its records and the gate's log. gateUse 0: no gate; 1: the gate watches without
% authority; 2: the gate has authority, the host following it as recovery_nav_sim does. The gate is SPF_protectedNav
% with its state kept here, so that the pool can be read at the end
kf_x = zeros(n, 1);  kf_P = P0;  tr_x = kf_x;  tr_P = kf_P;  mode = CST_spfMode.NOMINAL;
rec = cell(N, 1);  pt = cell(N, 1);  L = SPF_logInit(N);
sys = STRUCT_SPF.zeroSys;  sys.coastCov = P0;
for k = 1:N
    inProbation = (gateUse == 2) && (mode == CST_spfMode.PROBATION);
    updated = (gateUse < 2) || (mode == CST_spfMode.NOMINAL);
    if inProbation
        [tr_x, tr_P, y, ~, ~, xp, xpP] = kalman_update_step(tr_x, tr_P, z_all(:, k), H_all(:, :, k), propTel, V);
        post = tr_x;  postP = tr_P;
    else
        [post, postP, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z_all(:, k), H_all(:, :, k), propTel, V);
    end
    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H_all(:, :, k), V, m, xp, xpP, post, postP);
    if updated
        kf_x = post;  kf_P = postP;
    else
        [kf_x, kf_P] = SPF_insCoast(kf_x, kf_P, propTel);
    end
    if gateUse > 0
        [sys, tel] = SPF_protectedNav(sys, kfMeas, propTel, k);
        L = SPF_logAppend(L, tel, kfMeas);
        if gateUse == 2
            mode = tel.info.mode;
            if tel.nav.applyCorrection, kf_x = tel.nav.state;  kf_P = tel.nav.covar; end
            if tel.kfCommand.startTrial, tr_x = kf_x;  tr_P = kf_P; end
        end
    end
    rec{k} = kfMeas;  pt{k} = propTel;
end
pool = sys.pool;
end
