%% test_feedback_split.m
% Host feedback split (setKF: stateFB = GAIN*x+, states = x+ - GAIN*x+) on
% the harness scenario, via tests/hostSplitSim.m:
%   1. INVARIANCE: the split host's ESTIMATE (mechanization + residual)
%      equals the bare-state host of recovery_nav_sim at every epoch, with
%      identical events, for GAIN = 0.4, 0.1 and 1.0 (full feedback).
%   2. DRAIN IN COAST: with the split applied to the extrapolated state on
%      COAST epochs, the residual left by the latch decays as (1-GAIN)^k and
%      the navigation OUTPUT converges onto the estimate (the clean coast).
%   3. NO DRAIN: the residual persists (and grows through Phi) for the whole
%      coast, so the output never receives that part of the correction.
%   4. COMMIT: the hand-back through the normal setKF drains in NOMINAL.
%   5. A HOST WHOSE MECHANIZATION TAKES NO FEEDBACK WHILE THE GATE HOLDS (its
%      fast side in its inertial mode through COAST and PROBATION):
%      the whole of nav.state fed on the latch epoch, or nav.state held in
%      the states to the commit, both keep the estimate of the bare host
%      and its events; the first has the output on the estimate through the
%      hold, the second leaves it on the solution of the latch epoch. The
%      split written at 2 Hz with nothing taken loses the correction from
%      the estimate itself (what a host did: the gate then re-admitted a
%      spoof it had refused).
%   6. THE DRAIN FOR A FIXED NUMBER OF COAST EPOCHS after a correction, the
%      fast side aided for them and inertial for the rest of the hold: a
%      countdown paused in PROBATION and resumed after a veto (the scenario
%      has three vetoed probations inside the countdown). The estimate and
%      the events are the bare host's, no PROBATION epoch feeds the
%      mechanization, and the output has taken the correction by the end
%      of the countdown.
% Run from the repo root (MATLAB, or Octave with tools/octave_shim).

prm_boot = kujur_params();
prm = kujur_params(double(CST_spfParam.WINDOW_LENGTH), CST_spfParam.CPI_THRESHOLD, ...
    CST_spfParam.K_FALSE_ALERT, CST_spfParam.K_MISSED_DETECTION);
[~, ~, H_all, ~, ~, Phi, Q, scn, z_all, V, P0] = generate_test_data(prm_boot, 42, 0.10, 0.5, [1 1 1]);
propTel = STRUCT_SPF.setPropTel(Phi, Q);
ref = recovery_nav_sim(z_all, H_all, V, propTel, P0, prm);
GAIN = 0.4;

%% 1. invariance of the estimate to the feedback gain
fprintf('Split host vs bare host (estimate = mechanization + residual) ...\n');
ok1 = true;
for g = [GAIN 0.1 1.0]
    h = hostSplitSim(z_all, H_all, V, propTel, P0, prm, g, true, false, 'aided', 0);
    dmax = max(max(abs(h.estimate - ref.x_nav)));
    evOK = isequal(h.ev.t_detect, ref.ev.t_detect) && isequal(h.ev.t_prob_start, ref.ev.t_prob_start) ...
        && isequal(h.ev.t_prob_fail, ref.ev.t_prob_fail) && isequal(h.ev.t_handback, ref.ev.t_handback);
    okg = (dmax < 1e-9) && evOK;
    ok1 = ok1 && okg;
    fprintf('  GAIN = %.1f: max |estimate - x_nav| = %.2e, same events = %d -> %s\n', g, dmax, evOK, pf(okg));
end
fprintf('\n');

%% 2./3. drain vs no drain during COAST
drain   = hostSplitSim(z_all, H_all, V, propTel, P0, prm, GAIN, true,  false, 'aided', 0);
nodrain = hostSplitSim(z_all, H_all, V, propTel, P0, prm, GAIN, false, false, 'aided', 0);
td = drain.ev.t_detect(1);  th = drain.ev.t_handback(1);
rPos = @(h, k) norm(h.residual(1:3, k));
gap  = @(h, k) norm(h.output(1:3, k) - h.estimate(1:3, k));   % output - estimate = -residual

fprintf('Latch at epoch %d: |nav.state| pos = %.4f m, residual left by the normal setKF = %.4f m\n', ...
    td, norm(drain.latchState(1:3)), rPos(drain, td));
fprintf('  epoch   drain: |residual| output-estimate   no drain: |residual| output-estimate\n');
for kk = [0 1 3 5 10 20 40]
    fprintf('  +%3d    %.5f     %.5f            %.5f     %.5f\n', kk, ...
        rPos(drain, td+kk), gap(drain, td+kk), rPos(nodrain, td+kk), gap(nodrain, td+kk));
end
ok2 = (rPos(drain, td+10) < 0.02 * rPos(drain, td)) && (gap(drain, td+20) < 1e-3 * max(rPos(drain, td), 1e-6) + 1e-6);
ok3 = rPos(nodrain, td+10) > 0.5 * rPos(nodrain, td);
fprintf('  drain: residual at +10 < 2%% of latch value and output on the estimate by +20 -> %s\n', pf(ok2));
fprintf('  no drain: residual at +10 still > 50%% of latch value (never reaches the output) -> %s\n\n', pf(ok3));

%% 4. commit through the normal setKF drains in NOMINAL
fprintf('Commit at epoch %d: residual %.5f m -> +10: %.5f m\n', th, rPos(drain, th), rPos(drain, th+10));
ok4 = rPos(drain, th+10) < 0.05 * max(rPos(drain, th), 1e-9) + 1e-6;
fprintf('  hand-back leftover drained by the normal updates -> %s\n\n', pf(ok4));

%% 5. a host whose mechanization takes no feedback while the gate holds
fprintf('A host that feeds nothing from the latch to the commit, at the small gain:\n');
ok5 = true;
names = {'whole', 'kept'};
for g = 0.1
    for c = 1:2
        h = hostSplitSim(z_all, H_all, V, propTel, P0, prm, g, true, false, names{c}, 0);
        dmax = max(max(abs(h.estimate - ref.x_nav)));
        evOK = isequal(h.ev.t_detect, ref.ev.t_detect) && isequal(h.ev.t_prob_start, ref.ev.t_prob_start) ...
            && isequal(h.ev.t_prob_fail, ref.ev.t_prob_fail) && isequal(h.ev.t_handback, ref.ev.t_handback);
        hold = (h.mode ~= double(CST_spfMode.NOMINAL));              % from each latch epoch to the epoch before its commit
        resHold = max(max(abs(h.residual(:, hold))));                % what the output lacks of the estimate through the holds
        okc = (dmax < 1e-9) && evOK;
        if c == 1
            okc = okc && (resHold < 1e-12);                          % the whole correction went in: the output IS the estimate
        else
            okc = okc && (rPos(h, td + 10) > 0.9 * norm(h.latchState(1:3)));   % held: still there ten epochs on
        end
        ok5 = ok5 && okc;
        fprintf('  GAIN = %.1f, %-5s: max |estimate - x_nav| = %.2e, same events = %d, largest |output - estimate| in the holds %.5f m -> %s\n', ...
            g, names{c}, dmax, evOK, resHold, pf(okc));
    end
end
% the split written at 2 Hz and taken by nothing: the correction leaves the estimate
lost = hostSplitSim(z_all, H_all, V, propTel, P0, prm, GAIN, true, false, 'lost', 0);
devPos = @(k) norm(lost.estimate(1:3, k) - ref.x_nav(1:3, k));
fprintf('  the split written, nothing taken: |estimate - x_nav| pos, epochs after the latch:');
for kk = [0 1 3 5 10], fprintf('  +%d %.5f', kk, devPos(td + kk)); end
fprintf(' m (the latch correction %.5f m)\n', norm(lost.latchState(1:3)));
okLost = (devPos(td + 10) > 0.5 * norm(lost.latchState(1:3))) && (rPos(lost, td + 10) < 0.02 * norm(lost.latchState(1:3)));
ok5 = ok5 && okLost;
fprintf('  the estimate has lost more than half of the latch correction ten epochs on, and the states hold none of it -> %s\n\n', pf(okLost));

%% 6. the drain for a fixed number of COAST epochs, then inertial
DRAIN_EPOCHS = 44;
w = hostSplitSim(z_all, H_all, V, propTel, P0, prm, 0.1, true, false, 'window', DRAIN_EPOCHS);
dmax = max(max(abs(w.estimate - ref.x_nav)));
evOK = isequal(w.ev.t_detect, ref.ev.t_detect) && isequal(w.ev.t_prob_start, ref.ev.t_prob_start) ...
    && isequal(w.ev.t_prob_fail, ref.ev.t_prob_fail) && isequal(w.ev.t_handback, ref.ev.t_handback);
inHold = (w.mode ~= double(CST_spfMode.NOMINAL));
inProb = (w.mode == double(CST_spfMode.PROBATION));
nAided = sum(w.aided & inHold);                                  % the latch epoch and the epochs of the countdown
fedInProb = 0.0;                                                 % what the mechanization received on PROBATION epochs
for k = find(inProb)
    fedInProb = max(fedInProb, max(abs(w.output(:, k) - Phi * w.output(:, k - 1))));
end
kEnd = find(w.aided & inHold, 1, 'last');                        % the last epoch of the countdown
left = rPos(w, kEnd) / rPos(w, td);
nVetoIn = sum(w.ev.t_prob_fail > td & w.ev.t_prob_fail < kEnd);
ok6 = (dmax < 1e-9) && evOK && (nAided == 1 + DRAIN_EPOCHS) && ~any(w.aided & inProb) && (fedInProb < 1e-12) ...
    && (left < 0.2) && (nVetoIn >= 1) && ~any(w.aided(kEnd + 1:w.ev.t_handback(1) - 1));
fprintf('The drain for %d COAST epochs after the latch, then inertial, GAIN = 0.1:\n', DRAIN_EPOCHS);
fprintf('  max |estimate - x_nav| = %.2e, same events = %d; aided epochs in the hold %d, none in PROBATION (fed there %.1e);\n', ...
    dmax, evOK, nAided, fedInProb);
fprintf('  %d vetoed probation(s) inside the countdown, which ends at the latch %+d epochs with %.1f %% of the position residual left;\n', ...
    nVetoIn, kEnd - td, 100 * left);
fprintf('  inertial from there to the hand-back -> %s\n\n', pf(ok6));

if ok1 && ok2 && ok3 && ok4 && ok5 && ok6
    fprintf('=== test_feedback_split PASS ===\n');
else
    fprintf('=== test_feedback_split FAIL ===\n');
end

function s = pf(ok)
if ok, s = 'PASS'; else, s = 'FAIL'; end
end
