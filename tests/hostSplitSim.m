function out = hostSplitSim(z_all, H_all, V, propTel, P0, prm, gain, drainCoast, drainProbation, holdCase, drainEpochs)
%HOSTSPLITSIM  Test harness: a host with the REAL feedback split of setKF
%              (stateFB = GAIN*x+, states = x+ - GAIN*x+), following the
%              gate contract in docs/HOST_2HZ_WIRING.m.
%
% The mechanization is emulated by 'fed', the corrections it has absorbed
% (propagated with Phi); 'r' is KF.states (the residual error still in the
% mechanization). The navigation OUTPUT is fed; the filter ESTIMATE is
% fed + r, which must equal the bare-state host of recovery_nav_sim.
%
% INPUTS  as recovery_nav_sim, plus
%   gain            setKF feedback gain (one constant)
%   drainCoast      true: on COAST epochs apply the split to the extrapolated
%                   state (stateFB = GAIN*r, r = r - GAIN*r)
%   drainProbation  true: same on PROBATION epochs (WRONG: the trial shares
%                   the mechanization; included to demonstrate)
%   holdCase        what the mechanization takes while the gate holds, from
%                   the epoch of a latch to the commit:
%                   'aided'  every feedback, as in NOMINAL: the latch epoch's
%                            share and the drain (the wiring note's host)
%                   'whole'  nothing in the hold (the host's fast side is in
%                            its inertial mode there), and on an epoch with
%                            nav.applyCorrection that stays out of NOMINAL, a
%                            latch or a return in COAST, the whole of
%                            nav.state at once, taken before the fast side
%                            leaves its aided mode: KF.states zero after it
%                   'kept'   nothing in the hold, and nav.state held whole in
%                            KF.states from the latch to the commit, neither
%                            split nor fed (the drain flags are not read)
%                   'window' the drain for a fixed number of COAST epochs
%                            after a correction, the fast side kept in its
%                            aided mode for them and fed by the drain alone,
%                            then inertial with what is left held in
%                            KF.states: a countdown of drainEpochs set on an
%                            epoch with nav.applyCorrection that stays out of
%                            NOMINAL, run down on COAST epochs, paused in
%                            PROBATION (nothing moves under the trial) and
%                            cleared in NOMINAL (the drain flags are not read)
%                   'lost'   nothing in the hold, while the 2 Hz side goes on
%                            writing the split: the share leaves KF.states on
%                            the latch epoch and on every drained epoch and
%                            reaches nothing (WRONG: the correction fades out
%                            of the estimate; measured on a host, included to
%                            demonstrate)
%   drainEpochs     the countdown of 'window', in COAST epochs; not read by
%                   the other cases
%
% OUTPUT out also holds aided [1 x N], true on the epochs whose feedback the
%   mechanization takes ('window': NOMINAL and the epochs of the countdown).
%
% OUTPUT out: estimate [n x N] (fed + r), output [n x N] (fed), residual
%   [n x N] (r), mode [1 x N], ev.* as recovery_nav_sim, latchState [n x 1]
%   (nav.state at the first latch).

n = prm.n_states; N = size(z_all, 2); m = size(z_all, 1);
Phi = propTel.accumPhi; Q = propTel.accumQ; I = eye(n);

sys = STRUCT_SPF.zeroSys;
sys.coastCov = P0;
sys.anchor   = STRUCT_SPF.setAnchor(true, zeros(n, 1), P0, uint32(0));

fed = zeros(n, 1);                 % mechanization corrections (output)
drainLeft = 0;                     % 'window': COAST epochs of drain still to run
out.aided = true(1, N);
r   = zeros(n, 1);  P  = P0;       % operational KF.states / covariance
t   = zeros(n, 1);  tP = P0;       % trial
mode = CST_spfMode.NOMINAL;

out.estimate = zeros(n, N); out.output = zeros(n, N); out.residual = zeros(n, N);
out.mode = zeros(1, N); out.latchState = zeros(n, 1);
ev_detect = []; ev_prob_start = []; ev_prob_fail = []; ev_handback = [];

for k = 1:N
    inProbation = (mode == CST_spfMode.PROBATION);

    % ---- 100 Hz side: everything extrapolates ----
    fed  = Phi * fed;
    rBar = Phi * r;  PBar = Phi * P * Phi' + Q;
    if inProbation
        tBar = Phi * t;  tPBar = Phi * tP * Phi' + Q;
        xBar = tBar;     PB = tPBar;
    else
        xBar = rBar;     PB = PBar;
    end

    % ---- kfUpdate on the active filter (host innovation: z - h(mech - residual)) ----
    H = H_all(:, :, k);
    y = z_all(:, k) - H * (fed + xBar);
    S = H * PB * H' + V;  S = (S + S') / 2;
    K = PB * H' / S;
    xPlus = xBar + K * y;
    PPlus = (I - K * H) * PB;  PPlus = (PPlus + PPlus') / 2;

    kfMeas = STRUCT_SPF.kfMeasFromUpdate(y, H, V, m, xBar, PB, xPlus, PPlus);
    [sys, tel] = SPF_protectedNav(sys, kfMeas, propTel, k);
    mode = tel.info.mode;

    % ---- host: ONE setKF per epoch on the operational KF ----
    holding = (mode ~= CST_spfMode.NOMINAL);         % the mode AFTER the gate call: the hold starts on the latch epoch
    newCorrection = tel.nav.applyCorrection && holding;       % a latch, or a return in COAST
    if strcmp(holdCase, 'window')
        if newCorrection
            drainLeft = drainEpochs;                 % a correction to hand over: the countdown starts again
        elseif ~holding
            drainLeft = 0;                           % NOMINAL: no hold, no countdown
        end
        draining = (mode == CST_spfMode.COAST) && (drainLeft > 0);
        out.aided(k) = ~holding || draining;         % the fast side inertial for the rest of the hold
    else
        draining = false;
    end
    if tel.nav.applyCorrection                       % LATCH, RETURN or COMMIT
        xs  = tel.nav.state;
        if holding && strcmp(holdCase, 'whole')
            fed = fed + xs;  r = zeros(n, 1);        % the whole correction at once, nothing left to drain
        elseif holding && strcmp(holdCase, 'kept')
            r = xs;                                  % held in the states, nothing fed
        elseif holding && strcmp(holdCase, 'lost')
            r = xs - gain * xs;                      % the split written, its share taken by nothing
        else                                         % 'aided', or a commit: the normal case
            fed = fed + gain * xs;  r = xs - gain * xs;
        end
        P = tel.nav.covar;
        if tel.info.eventLatched && ~any(out.latchState), out.latchState = xs; end
    elseif ~inProbation && (mode == CST_spfMode.NOMINAL)   % normal update
        fed = fed + gain * xPlus;  r = xPlus - gain * xPlus;  P = PPlus;
    elseif strcmp(holdCase, 'window')                % operational KF coasts: the drain while the countdown runs
        r = rBar;  P = PBar;
        if draining
            fed = fed + gain * r;  r = r - gain * r;
            drainLeft = drainLeft - 1;
        end % ELSE the countdown is over, or a probation: what is left stays in the states, nothing fed
    else                                             % operational KF coasts
        r = rBar;  P = PBar;
        if ((mode == CST_spfMode.COAST && drainCoast) || ...
            (mode == CST_spfMode.PROBATION && drainProbation)) && ~strcmp(holdCase, 'kept')
            if strcmp(holdCase, 'aided')
                fed = fed + gain * r;                % drain: the share reaches the mechanization
            end % ELSE 'whole' (r is zero) or 'lost': the split written, nothing taken
            r = r - gain * r;                        % (covariance untouched)
        end
    end
    if inProbation, t = xPlus; tP = PPlus; end       % trial keeps its update, no split
    if tel.kfCommand.startTrial, t = r; tP = P; end

    out.estimate(:, k) = fed + r;  out.output(:, k) = fed;  out.residual(:, k) = r;
    out.mode(k) = double(mode);
    if tel.info.eventLatched,          ev_detect(end+1)     = k; end %#ok<AGROW>
    if tel.info.eventProbationStarted, ev_prob_start(end+1) = k; end %#ok<AGROW>
    if tel.info.eventProbationVetoed,  ev_prob_fail(end+1)  = k; end %#ok<AGROW>
    if tel.info.eventHandback,         ev_handback(end+1)   = k; end %#ok<AGROW>
end
out.ev.t_detect = ev_detect; out.ev.t_prob_start = ev_prob_start;
out.ev.t_prob_fail = ev_prob_fail; out.ev.t_handback = ev_handback;
end
