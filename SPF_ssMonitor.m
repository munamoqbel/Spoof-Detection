%******************************************************************************************
% DESCRIPTION:
% Solution-Separation test: one window, one epoch, ALL monitored axes.
%
% INCREMENT FORM. The window's coast is the solution at window open
% propagated INS-only. Because the host solution and the coast share the
% same propagation, their difference is the accumulation of the host KF's
% update increments since the window opened:
%     d_k = Phi_acc * d_(k-1) + (x+_k - x_bar_k)          (paper E28 / Eq. 49)
%     P_C = Phi_acc * P_C * Phi_acc' + Q_acc               (paper E31)
% so no absolute state is needed and the result is invariant to how the
% host splits its estimate between feedback and residual states.
%
% INPUTS:
%   - separation           [n x 1]  d_(k-1) for this window
%   - coastCovariance      [n x n]  P_C of this window's coast (previous epoch)
%   - kfIncrement          [n x 1]  x+ - x_bar of the watched filter this epoch
%   - kfCovariance         [n x n]  P+ of the watched filter this epoch
%   - propTel              .accumPhi / .accumQ  interval Phi / Q
%   - nominalBias          [1 x 3]  tolerated nominal excursion per NED position
%                          state (m), CST_spfParam.SS_NOMINAL_BIAS from the pool;
%                          a test passes its own
%   k_FA and k_MD are CST_spfParam.K_FALSE_ALERT / K_MISSED_DETECTION.
%
% OUTPUTS:
%   - separation           d_k
%   - coastCovariance      P_C propagated to this epoch
%   - ssResult             structure of type STRUCT_SPF.setSSmonitor
%
% ASSUMPTIONS AND LIMITATIONS:
% An undefined test (sigma_SS = 0) reports no alarm.
%
% REQUIREMENT TRACEABILITY:
% - PAPER MAPPING
%    coast propagation:     E28 (state, in increment form), E31 (covariance)
%    separation:            Eq. 49  q_SS = u'(x_KF - x_C) = u' d
%    separation variance:   Eq. 50  sigma_SS^2 = u'(P_C - P_KF)u
%    coast variance:        Eq. 52  sigma_C^2  = u' P_C u
%    protection level:      Eq. 51  PL = k_FA*sigma_SS + B + k_MD*sigma_C
%    alarm rule:            |q_SS| > k_FA * sigma_SS + B
%    (B = nominalBias(axis): the nominal bias allowance, 0 in the paper)
%
%******************************************************************************************
%#codegen
function [separation, coastCovariance, ssResult] = SPF_ssMonitor...
    (separation, coastCovariance, kfIncrement, kfCovariance, propTel, nominalBias)

% Define variables
monitoredAxes      = CST_spfParam.MONITORED_AXES;
kFalseAlert        = CST_spfParam.K_FALSE_ALERT;
kMissedDetection   = CST_spfParam.K_MISSED_DETECTION;
numAxes            = cast(numel(monitoredAxes), 'uint8');
sepAxis            = zeros(1, numAxes);
sigmaSeparation    = zeros(1, numAxes);
protectionLevel    = zeros(1, numAxes);
alarmPerAxis       = zeros(1, numAxes, 'logical');
anyAlarm           = false;
maxProtectionLevel = 0.0;

% Propagate the coast once (shared by all axes)
Phi = propTel.accumPhi;
Q   = propTel.accumQ;
separation      = Phi * separation + kfIncrement;                    % E28 (increment form)
coastCovariance = Phi * coastCovariance * Phi' + Q;                  % E31

% Scalar test per monitored axis
for idx = 1:numAxes

    axisIdx = monitoredAxes(idx);    % actual state index

    sepAxis(idx)       = separation(axisIdx);                            % Eq. 49
    varianceSeparation = coastCovariance(axisIdx, axisIdx) ...
        - kfCovariance(axisIdx, axisIdx);                                % Eq. 50
    varianceCoast      = coastCovariance(axisIdx, axisIdx);              % Eq. 52

    % Exception handler: sigma_SS = 0 (window just opened, or numerical)
    % means the test is undefined; report no alarm rather than |q| > 0.
    testable = false;
    if (varianceSeparation > 0.0)
        sigmaSeparation(idx) = sqrt(varianceSeparation);
        testable = true;
    end % ELSE is trivial

    if (varianceCoast > 0.0)
        sigmaCoast = sqrt(varianceCoast);
    else % Exception handler
        sigmaCoast = 0.0;
    end

    gate = kFalseAlert * sigmaSeparation(idx) + nominalBias(axisIdx);   % k_FA sigma_SS + B
    protectionLevel(idx) = gate + kMissedDetection * sigmaCoast;         % Eq. 51 with the allowance

    % alarm rule (section 5 under Eq. 52), with the nominal bias allowance
    if testable && (abs(sepAxis(idx)) > gate)
        alarmPerAxis(idx) = true;
        anyAlarm = true;
    end % ELSE is trivial

    if (protectionLevel(idx) > maxProtectionLevel)
        maxProtectionLevel = protectionLevel(idx);
    end
end

ssResult = STRUCT_SPF.setSSmonitor(alarmPerAxis, anyAlarm, ...
    sepAxis, sigmaSeparation, protectionLevel, maxProtectionLevel);

end

%------------------------------------------------------------------------
