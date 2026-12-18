%******************************************************************************************
% DESCRIPTION:
% One epoch of the two detectors' windows.
%
% The pool holds two banks of windows, opened on the same epochs
% (STRUCT_SPF.openWindow).
%
% The CPI bank, CST_spfParam.WINDOW_LENGTH long. For every OPEN window:
%   1. buffer this epoch's (y, S, H, numMeas) and propagate the window's
%      coast, the anchor it becomes if it closes clean (E28, E31)
%   2. at full length: CPI via SPF_cpiMonitor once per monitored axis
%      (Eq. 33/35), then free the slot. A window whose CPI raised no alarm
%      is reported as the anchor candidate, with its mark per axis: crept,
%      where the reading stayed beyond the allowance on one side on all
%      its epochs but one at most and was larger over the later half of
%      those epochs than over the earlier half.
%
% The solution-separation bank, CST_spfParam.SS_WINDOW_LENGTH long. For
% every OPEN window:
%   3. SS test via SPF_ssMonitor (accumulates this window's separation and
%      propagates its coast covariance once, tests every monitored axis,
%      Eq. 49-52) with K_FALSE_ALERT and SS_NOMINAL_BIAS, on every epoch of
%      the window's life; at full length the slot is freed. The oldest
%      window that alarms, among those no older than ssAnchorMaxAge, is
%      reported with its separation and its coast covariance: the anchor
%      a latch by the separation may fall back on. The window of the age
%      cpiAnchorAge, alarming or not, is reported the same way: the coast
%      a latch with the CPI alarming may fall back on.
%
% With the two lengths equal the two banks hold the same windows and the
% pool is the single bank of the published design.
%
% INPUTS:
%   - poolIn   (STRUCT_SPF.setMonitorPool)
%   - kfMeas   (STRUCT_SPF.setKfMeas) this epoch's host update quantities
%   - propTel  (STRUCT_SPF.setPropTel) .accumPhi / .accumQ
%   - ssAnchorMaxAge  the oldest separation window, in epochs with its open
%              counted, that may be reported as the anchor of a latch; 0 for
%              none (the warm-up, COAST, PROBATION, or SS_ANCHOR_OWN false)
%   - cpiAnchorAge    the age, in epochs with its open counted, of the
%              separation window to report as the coast from before the
%              CPI's alarming window; 0 for none (the warm-up, COAST,
%              PROBATION, CPI_ANCHOR_BEFORE false, or no window of that age
%              opened in armed NOMINAL yet)
%
% OUTPUTS:
%   - poolOut (updated)
%   - report  (STRUCT_SPF.setMonitorReport)
%
% ASSUMPTIONS AND LIMITATIONS:
% The caller closes every window on the epoch a separation alarm is raised
% (latch, shadow restart, veto), so a CPI window that reaches its end has
% seen none: its clean close needs the CPI's own verdict only.
%
% REQUIREMENT TRACEABILITY:
%
%******************************************************************************************
%#codegen
function [poolOut, report] = SPF_monitorPool(poolIn, kfMeas, propTel, ssAnchorMaxAge, cpiAnchorAge)

% Define variables
windowLength   = CST_spfParam.WINDOW_LENGTH;
ssWindowLength = CST_spfParam.SS_WINDOW_LENGTH;
monitoredAxes  = CST_spfParam.MONITORED_AXES;
numAxes = cast(numel(monitoredAxes), 'uint8');
poolOut = poolIn;
kfIncrement = kfMeas.postState - kfMeas.priorState;     % K*y of the watched filter
Phi = propTel.accumPhi;
Q   = propTel.accumQ;

report = STRUCT_SPF.zeroMonitorReport;

% ======================================================================
%  The CPI bank
% ======================================================================
for wIdx = 1:windowLength

    if (poolIn.active(wIdx))
        % ------------------------------------------------------------------
        %  1. age the window, buffer this epoch, propagate its coast
        % ------------------------------------------------------------------
        age = poolIn.windowAge(wIdx) + 1;
        poolOut.windowAge(wIdx) = age;

        % fixed MAX_MEAS layouts: copy whole (rows beyond numMeas are padding)
        poolOut.innovationBuffer(:, age, wIdx)          = kfMeas.innovation;
        poolOut.innovationCovBuffer(:, :, age, wIdx)    = kfMeas.innovationCov;
        poolOut.obsMatrixBuffer(:, :, age, wIdx)        = kfMeas.obsMatrix;
        poolOut.numMeasBuffer(age, wIdx)                = kfMeas.numMeas;

        % the coast from the window's open: what the anchor becomes at a clean close
        poolOut.separation(:, wIdx)         = Phi * poolIn.separation(:, wIdx) + kfIncrement;             % E28 (increment form)
        poolOut.coastCovariance(:, :, wIdx) = Phi * poolIn.coastCovariance(:, :, wIdx) * Phi' + Q;        % E31

        % ------------------------------------------------------------------
        %  2. window complete: CPI verdict per axis, then close
        % ------------------------------------------------------------------
        if (age >= windowLength)
            windowCrept = false(1, 3);
            for idx = 1:numAxes
                axisIdx = monitoredAxes(idx);  % actual state index
                [cpiAlarm, qStatistic, ~, cpiFault, creepCount, creepEarly, creepLate] = SPF_cpiMonitor( ...
                    poolOut.innovationBuffer(:, 1:windowLength, wIdx), ...
                    poolOut.innovationCovBuffer(:, :, 1:windowLength, wIdx), ...
                    poolOut.obsMatrixBuffer(:, :, 1:windowLength, wIdx), ...
                    poolOut.numMeasBuffer(1:windowLength, wIdx), ...
                    axisIdx, CST_spfParam.CPI_NOMINAL_BIAS(axisIdx));

                if (cpiFault)
                    report.solveFault = true;          % telemetry: a buffered S was unusable
                end % ELSE is trivial
                ratio = qStatistic / CST_spfParam.CPI_THRESHOLD;   % telemetry: CPI margin
                if (ratio > report.cpiRatio(idx))
                    report.cpiRatio(idx) = ratio;
                end % ELSE is trivial

                if (cpiAlarm)
                    report.cpiAlarm                = true;
                    report.anyAlarm                = true;
                    poolOut.hadAlarm(wIdx)         = true;
                    report.alarmPerAxis(idx)       = true;   % monitored-axis index (as SPF_ssMonitor)
                    report.cpiAlarmPerAxis(idx)    = true;   % the CPI's own, the separation's left out
                end % ELSE is trivial

                % the creep read of the window, and its mark: crept, where
                % the reading stayed beyond the allowance on one side on all
                % the window's epochs but one at most, and its mean over the
                % later half of those epochs is above its mean over the
                % earlier half. A drag on its way to the alarm reads so. A
                % jump of the reading that the filter then follows, which
                % clean data has when the set of range rows changes, falls
                % from its first epoch on: where it holds the window it reads
                % smaller late than early, and where it changes side it does
                % not hold the window. The two halves and not the two end
                % epochs: one small reading before the jump would make the
                % ends read as growth. All but one and not all, for the one
                % epoch a drag's reading may miss (no rows, the row set
                % changing under it)
                report.cpiCreepCount(idx) = creepCount;
                report.cpiCreepEarly(idx) = creepEarly;
                report.cpiCreepLate(idx)  = creepLate;
                if (creepCount >= double(windowLength) - 1.0) && (creepLate > creepEarly)
                    windowCrept(idx) = true;
                end % ELSE: too few epochs beyond the allowance on one side, or the reading no larger late than early
            end

            if (~poolOut.hadAlarm(wIdx))
                % Whole life alarm-free: certified anchor candidate.
                % Caller commits it ONLY on a globally alarm-free epoch,
                % so the anchor always ends strictly before any detection.
                report.cleanCloseFound      = true;
                report.cleanCloseSeparation = poolOut.separation(:, wIdx);
                report.cleanCloseCovar      = poolOut.coastCovariance(:, :, wIdx);
                report.cleanCloseCrept      = windowCrept;
            end % ELSE is trivial

            poolOut.active(wIdx) = false;        % free the slot
        end % ELSE is trivial
    end % ELSE is trivial
end

% ======================================================================
%  The solution-separation bank
% ======================================================================
for wIdx = 1:ssWindowLength

    if (poolIn.ssActive(wIdx))
        % ------------------------------------------------------------------
        %  3. age the window, Solution-Separation test (all monitored axes)
        % ------------------------------------------------------------------
        age = poolIn.ssWindowAge(wIdx) + 1;
        poolOut.ssWindowAge(wIdx) = age;

        [newSeparation, newCoastCov, ssResult] = SPF_ssMonitor( ...
            poolIn.ssSeparation(:, wIdx), poolIn.ssCoastCovariance(:, :, wIdx), ...
            kfIncrement, kfMeas.postCov, propTel, CST_spfParam.SS_NOMINAL_BIAS);

        poolOut.ssSeparation(:, wIdx)         = newSeparation;
        poolOut.ssCoastCovariance(:, :, wIdx) = newCoastCov;

        if (ssResult.anyAlarm)
            report.ssAlarm      = true;
            report.anyAlarm     = true;
            report.alarmPerAxis = report.alarmPerAxis | ssResult.alarmPerAxis;
            % the oldest window that alarms, among those the caller allows:
            % its coast is the one the nav is shown to have left
            if (age <= ssAnchorMaxAge) && ((~report.ssAnchorFound) || (age > report.ssAnchorAge))
                report.ssAnchorFound      = true;
                report.ssAnchorAge        = age;
                report.ssAnchorSeparation = newSeparation;
                report.ssAnchorCovar      = newCoastCov;
            end % ELSE: too old to serve, or an older alarming window is kept
        end % ELSE is trivial
        % the window that opened before the CPI's alarming one did: its coast
        % shares no innovation with that window (CST_spfParam.CPI_ANCHOR_BEFORE)
        if (cpiAnchorAge > 0.0) && (double(age) == cpiAnchorAge)
            report.cpiAnchorFound      = true;
            report.cpiAnchorSeparation = newSeparation;
            report.cpiAnchorCovar      = newCoastCov;
        end % ELSE: not asked for, or another age

        if (ssResult.maxProtectionLevel > report.maxProtectionLevel)
            report.maxProtectionLevel = ssResult.maxProtectionLevel;
        end % ELSE is trivial

        % telemetry: SS margin per monitored axis, max over the open windows
        for idx = 1:numAxes
            if (ssResult.sigmaSeparation(idx) > 0.0)
                ratio = abs(ssResult.separation(idx)) / (CST_spfParam.K_FALSE_ALERT * ssResult.sigmaSeparation(idx) ...
                    + CST_spfParam.SS_NOMINAL_BIAS(monitoredAxes(idx)));
                if (ratio > report.ssRatio(idx))
                    report.ssRatio(idx)      = ratio;
                    report.ssSeparation(idx) = ssResult.separation(idx);        % telemetry: the d and sigma_SS behind the margin
                    report.ssSigma(idx)      = ssResult.sigmaSeparation(idx);
                end % ELSE is trivial
            end % ELSE: test undefined this epoch
        end

        if (age >= ssWindowLength)
            poolOut.ssActive(wIdx) = false;      % free the slot
        end % ELSE is trivial
    end % ELSE is trivial
end

end

%------------------------------------------------------------------------
