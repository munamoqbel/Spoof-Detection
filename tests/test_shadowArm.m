%% test_shadowArm.m
% The monitors in shadow through the warm-up: on a synthetic 60-state host (static truth, 14 range rows at 5 m) with
% the repository ARM_EPOCHS of 10,
%   A  a clean start arms at epoch ARM_EPOCHS and a 30 m step at 60 latches within two epochs;
%   B  a 40 m transient on epochs 4 to 7 raises no alarm flag and no latch while unarmed, shows in the logged margins,
%      restarts the count so the gate arms ARM_EPOCHS epochs after the last shadow alarm, and the 30 m step at 60 still
%      latches within two epochs;
%   C  the same transient and a 30 m step from epoch 30: the pool carried over the arming, the step latches within two
%      epochs of its onset;
%   D  a gap without rows from epoch 60 to 300, long enough for the protection level to pass ARM_PL_MAX: the monitors
%      return to shadow once it does, a 150 m jump at the reacquisition alarms in shadow and raises no latch, the gate re-arms ARM_EPOCHS
%      epochs after the last shadow alarm, and a 30 m step at 380 latches within two epochs. Through all of it
%      info.resetInhibit is false in the warm-up and in shadow and true while the gate is armed and through the hold:
%      the host's reset is free exactly where the gate cannot judge.
% Run from the repo root (MATLAB, or Octave with tools/octave_shim).

n = CST_gnssHybrid.NO_STATES;  nArm = double(CST_spfParam.ARM_EPOCHS);
rng(5);
N = 160;  m = 14;  R = 25 * eye(m);
Phi = eye(n);  Q = zeros(n);  Q(1:3, 1:3) = 2.0 * eye(3);
propTel = STRUCT_SPF.setPropTel(Phi, Q);
el = 0.3 + 0.6 * rand(m, 1);  az = 2 * pi * rand(m, 1);
u = [cos(el) .* cos(az), cos(el) .* sin(az), -sin(el)];
H = zeros(m, n);  H(:, 1:3) = -u;
P0 = 0.01 * eye(n);  P0(1:3, 1:3) = eye(3);
function [res] = runSched(offN, n, m, N, H, R, P0, propTel, gap)
    % offN(k): the north offset the ranges describe at epoch k; gap(k): no rows at epoch k (the KF propagates only)
    if nargin < 9, gap = false(1, N); end
    sys = STRUCT_SPF.zeroSys;  sys.coastCov = P0;
    sys.anchor = STRUCT_SPF.setAnchor(true, zeros(n, 1), P0, uint32(0));
    kf_x = zeros(n, 1);  kf_P = P0;  tr_x = kf_x;  tr_P = P0;  mode = CST_spfMode.NOMINAL;
    armed = false(1, N);  alarm = false(1, N);  marg = zeros(1, N);  det = [];  hb = [];  st = zeros(1, N);  inh = false(1, N);
    for k = 1:N
        z = 5 * randn(m, 1) + H(:, 1:3) * [offN(k) 0 0]';
        inProb = (mode == CST_spfMode.PROBATION);  kfUpd = (mode == CST_spfMode.NOMINAL);
        if gap(k)
            xp = propTel.accumPhi * kf_x;  xpP = propTel.accumPhi * kf_P * propTel.accumPhi' + propTel.accumQ;  xpP = (xpP + xpP') / 2;
            post = xp;  postP = xpP;  ax = xp;  aP = xpP;
            kfMeas = STRUCT_SPF.kfMeasFromUpdate(zeros(0, 1), zeros(0, n), zeros(0, 0), 0, xp, xpP, post, postP);
        else
            if inProb
                [tr_x, tr_P, y, ~, ~, xp, xpP] = kalman_update_step(tr_x, tr_P, z, H, propTel, R);  post = tr_x;  postP = tr_P;
            else
                [ax, aP, y, ~, ~, xp, xpP] = kalman_update_step(kf_x, kf_P, z, H, propTel, R);  post = ax;  postP = aP;
            end
            kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H, R, m, xp, xpP, post, postP);
        end
        [sys, tel] = SPF_protectedNav(sys, kfMeas, propTel, k);
        mode = tel.info.mode;
        if kfUpd, kf_x = post;  kf_P = postP; else, [kf_x, kf_P] = SPF_insCoast(kf_x, kf_P, propTel); end
        if tel.nav.applyCorrection, kf_x = tel.nav.state;  kf_P = tel.nav.covar; end
        if tel.kfCommand.startTrial, tr_x = kf_x;  tr_P = kf_P; end
        armed(k) = tel.info.armed;  alarm(k) = tel.info.ssAlarm || tel.info.cpiAlarm;  st(k) = double(mode);  inh(k) = tel.info.resetInhibit;
        marg(k) = max([tel.info.ssRatio, tel.info.cpiRatio]);
        if tel.info.eventLatched, det(end+1) = k; end %#ok<AGROW>
        if tel.info.eventHandback, hb(end+1) = k; end %#ok<AGROW>
    end
    res = struct('armed', armed, 'alarm', alarm, 'marg', marg, 'det', det, 'hb', hb, 'st', st, 'inh', inh);
end
offA = zeros(1, N);  offA(60:120) = 30;
offB = offA;  offB(4:7) = 40;
offC = zeros(1, N);  offC(4:7) = 40;  offC(30:90) = 30;
rA = runSched(offA, n, m, N, H, R, P0, propTel);
rB = runSched(offB, n, m, N, H, R, P0, propTel);
ND = 420;  offD = zeros(1, ND);  offD(301:ND) = 150;  offD(380:ND) = 180;  gapD = false(1, ND);  gapD(60:300) = true;   % 150 m at the reacquisition: a shadow alarm
rD = runSched(offD, n, m, ND, H, R, P0, propTel, gapD);
rC = runSched(offC, n, m, N, H, R, P0, propTel);
kArmA = find(rA.armed, 1);  kArmB = find(rB.armed, 1);  kArmC = find(rC.armed, 1);
lastShadowB = find(rB.marg > 1 & ~rB.armed, 1, 'last');
fprintf('A clean: armed from epoch %d (ARM_EPOCHS %d), latch %s, hand-backs %s\n', kArmA, nArm, mat2str(rA.det), mat2str(rA.hb));
fprintf('B transient 4..7: shadow margins above 1 on epochs %s, alarm flags while unarmed %d, armed from epoch %d, latch %s\n', ...
    mat2str(find(rB.marg > 1 & ~rB.armed)), nnz(rB.alarm & ~rB.armed), kArmB, mat2str(rB.det));
fprintf('C transient 4..7, step from 30: armed from epoch %d, latch %s\n', kArmC, mat2str(rC.det));
kDis = find(~rD.armed(60:300), 1) + 59;  kRe = find(rD.armed(301:ND), 1) + 300;
if isempty(kDis), kDis = 0; end
if isempty(kRe), kRe = 0; end
fprintf('D gap 60..300, 150 m jump at 301, step at 380: armed from epoch %d, shadow again from %d (PL above the limit), armed again from %d, latch %s, alarm flags while unarmed %d, resetInhibit equal to armed on the NOMINAL epochs %d and up through the hold %d\n', ...
    find(rD.armed, 1), kDis, kRe, mat2str(rD.det), nnz(rD.alarm & ~rD.armed), isequal(rD.inh(1:379), rD.armed(1:379)), all(rD.inh(rD.det(1):ND)));
okA = kArmA == nArm && ~isempty(rA.det) && rA.det(1) >= 60 && rA.det(1) <= 61 && all(rA.st(1:59) == 1) && ~any(rA.hb <= 120);
okB = ~isempty(lastShadowB) && lastShadowB >= 4 && kArmB >= lastShadowB + nArm && kArmB <= lastShadowB + nArm + 2 ...
    && ~any(rB.alarm & ~rB.armed) && ~any(rB.det < 60) && all(rB.st(1:59) == 1) && ~isempty(rB.det) && rB.det(1) >= 60 && rB.det(1) <= 61;
okC = kArmC < 30 && ~isempty(rC.det) && rC.det(1) >= 30 && rC.det(1) <= 31 && ~any(rC.hb <= 90);
okD = find(rD.armed, 1) == nArm && kDis >= 270 && kDis <= 295 && all(rD.armed(nArm:kDis-1)) && ~any(rD.armed(kDis:300)) ...
    && ~any(rD.det < 380) && max(rD.marg(301:305)) > 1 && kRe >= 301 + nArm - 1 && kRe <= 301 + nArm + 12 && ~isempty(rD.det) && rD.det(1) >= 380 && rD.det(1) <= 381 ...
    && ~any(rD.alarm & ~rD.armed) && all(rD.st(1:379) == 1) ...
    && isequal(rD.inh(1:379), rD.armed(1:379)) && all(rD.inh(rD.det(1):ND));        % the reset is the host's in the warm-up and in shadow, the gate's while armed
fprintf('A %s | B %s | C %s | D %s\n', pf(okA), pf(okB), pf(okC), pf(okD));
if okA && okB && okC && okD, fprintf('=== test_shadowArm PASS ===\n'); else, fprintf('=== test_shadowArm FAIL ===\n'); end

function s = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
