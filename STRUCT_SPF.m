%******************************************************************************************
% DESCRIPTION:
% Struct constructors for the spoofing-detection gate (definitions only).
% Every struct used by SPF_gate / SPF_protectedNav / SPF_monitorPool is built
% here so Coder sees one fixed layout per type. All vector/matrix fields are
% sized from CST_gnssHybrid.NO_STATES, CST_spfParam.MAX_MEAS,
% CST_spfParam.WINDOW_LENGTH and CST_spfParam.SS_WINDOW_LENGTH.
%
% STATE CONVENTION (host error-state EKF, closed loop):
%   The gate never uses an absolute state. It accumulates the host KF's
%   UPDATE INCREMENTS  dx = postState - priorState  (= K*y), propagated with
%   the host's own interval matrices (propTel.accumPhi / accumQ). This is
%   invariant to how the host splits its estimate between the mechanization
%   feedback and the residual KF.states.
%
% ASSUMPTIONS AND LIMITATIONS:
%
% REQUIREMENT TRACEABILITY:
%
%******************************************************************************************
%#codegen
classdef STRUCT_SPF
    methods(Static)

        %% ---------------- inputs from the host ----------------
        function [kfMeas] = setKfMeas(innovation, innovationCov, obsMatrix, ...
                measNoiseCov, numMeas, priorState, postState, postCov)

            % Exception handler: never index past the fixed MAX_MEAS layout
            numMeasClamped = (double(numMeas) > double(CST_spfParam.MAX_MEAS));
            numMeasUsed    = uint8(min(double(numMeas), double(CST_spfParam.MAX_MEAS)));

            % one S: the host applies what the gate reads
            kfMeas = STRUCT_SPF.setKfMeasBoth(innovation, innovationCov, obsMatrix, ...
                measNoiseCov, numMeas, priorState, postState, postCov, ...
                innovationCov, measNoiseCov);
        end

        function [kfMeas] = setKfMeasBoth(innovation, innovationCov, obsMatrix, ...
                measNoiseCov, numMeas, priorState, postState, postCov, ...
                innovationCovHost, measNoiseCovHost)
            % The S and R the gate reads (innovationCov, measNoiseCov) carry
            % the NOMINAL measurement noise, the noise the design assumes under
            % no spoof, on all the rows the host built. A host that scales R
            % up on large innovations (its spike handling) or drops satellites
            % for some epochs after a jump in their range (its spike filter) for
            % its own update would otherwise normalise a spoof innovation to
            % one sigma before the gate saw it: on the vehicle data a 20 m
            % step read 0.85 of the CPI threshold with the host's R and 1.37
            % at its second epoch with the nominal R, and the re-validation
            % in COAST passed on 30 m residuals (q at 0.42 of its threshold)
            % and handed the nav back into the spoof. The host's own S and R
            % travel beside the gate's for the record (innovationCovHost,
            % measNoiseCovHost; a row the host did not apply at a very large
            % variance); no monitor reads them. The host's own update keeps
            % its scaling and its rejections.

            % Exception handler: never index past the fixed MAX_MEAS layout
            numMeasClamped = (double(numMeas) > double(CST_spfParam.MAX_MEAS));
            numMeasUsed    = uint8(min(double(numMeas), double(CST_spfParam.MAX_MEAS)));

            % Define structure (rows/cols 1:numMeas are valid)
            kfMeas = struct( ...
                'innovation',        innovation, ...        % y = z - h(xPrior)      [MAX_MEAS x 1]
                'innovationCov',     innovationCov, ...     % S = H P H' + R, nominal R  [MAX_MEAS x MAX_MEAS]
                'obsMatrix',         obsMatrix, ...         % H(x)                   [MAX_MEAS x n]
                'measNoiseCov',      measNoiseCov, ...      % R nominal              [MAX_MEAS x MAX_MEAS]
                'numMeas',           numMeasUsed, ...       % rows the host built this epoch (0 = no GNSS), <= MAX_MEAS
                'numMeasClamped',    logical(numMeasClamped), ... % host passed more rows than MAX_MEAS
                'priorState',        priorState, ...        % x_bar into the update  [n x 1]
                'postState',         postState, ...         % x+ out of the update   [n x 1]
                'postCov',           postCov, ...           % P+                     [n x n]
                'innovationCovHost', innovationCovHost, ... % S as the host applied it  [MAX_MEAS x MAX_MEAS]
                'measNoiseCovHost',  measNoiseCovHost);     % R as the host applied it  [MAX_MEAS x MAX_MEAS]
        end

        function [kfMeas] = kfMeasFromUpdate(innovation, obsMatrix, measNoiseCov, ...
                numMeas, priorState, priorCov, postState, postCov)
            % Host convenience: kfUpdate exposes only y, H, R, numMeas and
            % x+, P+; the innovation covariance is formed HERE from the prior
            % covariance the host had going into the update (KF.covariance
            % as extrapolated at 100 Hz):  S = H P_bar H' + R.
            % Arrays may be exact-size (numMeas rows) or padded to MAX_MEAS.

            mMax = double(CST_spfParam.MAX_MEAS);
            n    = CST_gnssHybrid.NO_STATES;
            m    = min(double(numMeas), mMax);    % exception handler: rows beyond MAX_MEAS are dropped

            % pad the host arrays to the fixed layout. Element loops, not
            % 1:m slices: MATLAB Coder cannot bound a variable-length slice
            % of a host array whose size it does not know ("Could not
            % determine the size of this expression"); loops with a
            % run-time bound are fine and need no dynamic allocation.
            innovationP = zeros(mMax, 1);
            obsMatrixP  = zeros(mMax, n);
            measNoiseP  = zeros(mMax, mMax);
            for rowIdx = 1:m
                innovationP(rowIdx) = innovation(rowIdx);
                for colIdx = 1:n
                    obsMatrixP(rowIdx, colIdx) = obsMatrix(rowIdx, colIdx);
                end
                for colIdx = 1:m
                    measNoiseP(rowIdx, colIdx) = measNoiseCov(rowIdx, colIdx);
                end
            end

            % S on the padded (fixed-size) matrices: rows/cols beyond m are
            % zero because the padded H rows and R entries are zero
            S = obsMatrixP * priorCov * obsMatrixP' + measNoiseP;
            innovationCov = (S + S') / 2;

            kfMeas = STRUCT_SPF.setKfMeas(innovationP, innovationCov, obsMatrixP, ...
                measNoiseP, numMeas, priorState, postState, postCov);
        end

        function [kfMeas] = kfMeasFromUpdateBoth(innovation, obsMatrix, measNoiseCov, ...
                measNoiseCovHost, numMeas, priorState, priorCov, postState, postCov)
            % As kfMeasFromUpdate, with the host's own R beside the nominal
            % one: both S are formed from the same P_bar on the same rows, so
            % the record shows exactly what the host's scaling changed.

            mMax = double(CST_spfParam.MAX_MEAS);
            n    = CST_gnssHybrid.NO_STATES;
            m    = min(double(numMeas), mMax);    % exception handler: rows beyond MAX_MEAS are dropped

            innovationP = zeros(mMax, 1);
            obsMatrixP  = zeros(mMax, n);
            measNoiseP  = zeros(mMax, mMax);
            measNoiseHP = zeros(mMax, mMax);
            for rowIdx = 1:m                       % element loops, not slices (Coder)
                innovationP(rowIdx) = innovation(rowIdx);
                for colIdx = 1:n
                    obsMatrixP(rowIdx, colIdx) = obsMatrix(rowIdx, colIdx);
                end
                for colIdx = 1:m
                    measNoiseP(rowIdx, colIdx)  = measNoiseCov(rowIdx, colIdx);
                    measNoiseHP(rowIdx, colIdx) = measNoiseCovHost(rowIdx, colIdx);
                end
            end

            HPH = obsMatrixP * priorCov * obsMatrixP';
            S  = HPH + measNoiseP;
            SH = HPH + measNoiseHP;
            innovationCov     = (S + S') / 2;
            innovationCovHost = (SH + SH') / 2;

            kfMeas = STRUCT_SPF.setKfMeasBoth(innovationP, innovationCov, obsMatrixP, ...
                measNoiseP, numMeas, priorState, postState, postCov, ...
                innovationCovHost, measNoiseHP);
        end

        function [coastCovBound] = boundCoastCov(coastCov, sigmaFloor)
            % The coast covariance as the re-admission tests may use it. The
            % re-validation (H P_C H' + R) and the first probation window
            % (sigma_SS from P_C) loosen as the coast ages; past the point
            % where k sigma_C covers a spoof offset the paper's recovery
            % re-admits the GNSS as an error within the protection level
            % (measured: a 30 m step re-admitted 57 s after the latch at a
            % coast sigma of 6 m). Here no sigma of the COAST_BOUND_STATES
            % exceeds COAST_SIGMA_MAX: the NED position, and the receiver
            % clock bias, which every range row carries, so that an offset
            % common to all rows (a clock spoof, most of a vertical one) is
            % not absorbed by a clock variance growing freely through the
            % coast (measured on a 20 m D step: the chi-square passed on 60 %
            % of the coast epochs and the coast CPI fell from 6 to 2 over
            % 100 s with the position bounded alone). The matrix is scaled by
            % congruence (d P d'), which keeps it symmetric positive
            % semi-definite and lets the cross terms follow the bounded
            % states. The nav's own sigma keeps using the unbounded P_C.
            n = CST_gnssHybrid.NO_STATES;
            states = CST_spfParam.COAST_BOUND_STATES;
            sigmaMax = CST_spfParam.COAST_SIGMA_MAX;
            scale = ones(n, 1);
            for idx = 1:numel(states)
                stateIdx = states(idx);
                cap = max(sigmaMax, sigmaFloor(stateIdx));   % the floor: the coast's own sigma at the latch
                if (coastCov(stateIdx, stateIdx) > cap * cap)
                    scale(stateIdx) = cap / sqrt(coastCov(stateIdx, stateIdx));
                end % ELSE: within the bound: the state is left as it is
            end
            coastCovBound = zeros(n, n);
            for rowIdx = 1:n                       % element loops: deterministic, no temporaries for Coder
                for colIdx = 1:n
                    coastCovBound(rowIdx, colIdx) = scale(rowIdx) * scale(colIdx) * coastCov(rowIdx, colIdx);
                end
            end
        end

        function [kfMeas] = zeroKfMeas
            m = double(CST_spfParam.MAX_MEAS);
            n = CST_gnssHybrid.NO_STATES;
            kfMeas = STRUCT_SPF.setKfMeas(zeros(m, 1), zeros(m, m), zeros(m, n), ...
                zeros(m, m), 0, zeros(n, 1), zeros(n, 1), eye(n));
        end

        function [propTel] = setPropTel(accumPhi, accumQ)

            % Define structure: interval matrices accumulated on the 100 Hz
            % side since the previous GNSS epoch (spfAccumProp)
            propTel = struct( ...
                'accumPhi', accumPhi, ...
                'accumQ',   accumQ);
        end

        function [propTel] = zeroPropTel
            n = CST_gnssHybrid.NO_STATES;
            propTel = STRUCT_SPF.setPropTel(eye(n), zeros(n, n));
        end

        %% ---------------- monitor pool ----------------
        function [pool] = setMonitorPool(active, hadAlarm, windowAge, ...
                separation, coastCovariance, innovationBuffer, ...
                innovationCovBuffer, obsMatrixBuffer, numMeasBuffer, ...
                ssActive, ssWindowAge, ssSeparation, ssCoastCovariance)
            % Two banks of windows, opened on the same epochs. The CPI bank
            % (N = WINDOW_LENGTH slots) buffers the innovations of each window
            % and carries its coast, which a clean close hands to the anchor.
            % The solution-separation bank (N_SS = SS_WINDOW_LENGTH slots)
            % carries the coast of each window the separation test reads.

            % Define structure
            pool = struct( ...
                'active',              logical(active), ...   % the CPI bank             [N x 1]
                'hadAlarm',            logical(hadAlarm), ...
                'windowAge',           windowAge, ...
                'separation',          separation, ...        % d_w = KF - coast (increments) [n x N]
                'coastCovariance',     coastCovariance, ...   % P_C per window               [n x n x N]
                'innovationBuffer',    innovationBuffer, ...
                'innovationCovBuffer', innovationCovBuffer,...
                'obsMatrixBuffer',     obsMatrixBuffer, ...
                'numMeasBuffer',       numMeasBuffer, ...
                'ssActive',            logical(ssActive), ... % the separation bank      [N_SS x 1]
                'ssWindowAge',         ssWindowAge, ...
                'ssSeparation',        ssSeparation, ...      % d_w of each separation window [n x N_SS]
                'ssCoastCovariance',   ssCoastCovariance);    % its P_C                      [n x n x N_SS]
        end

        function [pool] = zeroMonitorPool

            % Define variables (buffers sized to the measurement upper bound;
            % numMeasBuffer holds the valid row count per buffered epoch)
            windowLength = CST_spfParam.WINDOW_LENGTH;
            numStates = CST_gnssHybrid.NO_STATES;
            num_meas  = CST_spfParam.MAX_MEAS;

            active   = false(windowLength, 1);
            hadAlarm = false(windowLength, 1);
            windowAge = zeros(windowLength, 1);

            separation      = zeros(numStates, windowLength);
            coastCovariance = zeros(numStates, numStates, windowLength);

            innovationBuffer = zeros(num_meas, windowLength, windowLength);
            innovationCovBuffer = zeros(num_meas, num_meas, windowLength, ...
                windowLength);
            obsMatrixBuffer = zeros(num_meas, numStates, windowLength, ...
                windowLength);
            numMeasBuffer = zeros(windowLength, windowLength, 'uint8');

            % the solution-separation bank, its own length
            ssWindowLength = CST_spfParam.SS_WINDOW_LENGTH;
            ssActive    = false(ssWindowLength, 1);
            ssWindowAge = zeros(ssWindowLength, 1);
            ssSeparation      = zeros(numStates, ssWindowLength);
            ssCoastCovariance = zeros(numStates, numStates, ssWindowLength);

            % Set the output
            pool = STRUCT_SPF.setMonitorPool(active, hadAlarm, windowAge, ...
                separation, coastCovariance, innovationBuffer, ...
                innovationCovBuffer, obsMatrixBuffer, numMeasBuffer, ...
                ssActive, ssWindowAge, ssSeparation, ssCoastCovariance);
        end

        function [report] = setMonitorReport(alarmPerAxis, anyAlarm, ...
                maxProtectionLevel, ssAlarm, cpiAlarm, cleanCloseFound, ...
                cleanCloseSeparation, cleanCloseCovar, solveFault, ssRatio, cpiRatio, ssSeparation, ssSigma, ...
                ssAnchorFound, ssAnchorAge, ssAnchorSeparation, ssAnchorCovar, ...
                cpiAnchorFound, cpiAnchorSeparation, cpiAnchorCovar, ...
                cpiAlarmPerAxis, cleanCloseCrept, cpiCreepCount, cpiCreepEarly, cpiCreepLate)

            % Define structure
            report = struct( ...
                'alarmPerAxis',         logical(alarmPerAxis), ...
                'anyAlarm',             logical(anyAlarm), ...
                'maxProtectionLevel',   maxProtectionLevel, ...
                'ssAlarm',              logical(ssAlarm), ...
                'cpiAlarm',             logical(cpiAlarm), ...
                'cleanCloseFound',      logical(cleanCloseFound), ...
                'cleanCloseSeparation', cleanCloseSeparation, ...
                'cleanCloseCovar',      cleanCloseCovar, ...
                'solveFault',           logical(solveFault), ... % a CPI epoch had an unusable S
                'ssRatio',              ssRatio, ...     % [1x3] max over windows of |d|/(k_FA sigma_SS); alarm at > 1
                'cpiRatio',             cpiRatio, ...    % [1x3] q/T_N of the window(s) closed this epoch; alarm at > 1
                'ssSeparation',         ssSeparation, ... % [1x3] d of the window with the largest SS margin per axis (m)
                'ssSigma',              ssSigma, ...     % [1x3] its sigma_SS (m): the margin is |d| / (k_FA sigma_SS + B)
                'ssAnchorFound',        logical(ssAnchorFound), ...  % a separation window no older than the caller allows alarmed
                'ssAnchorAge',          ssAnchorAge, ...             % the age of the oldest that did, epochs, its open counted
                'ssAnchorSeparation',   ssAnchorSeparation, ...      % [n x 1] its separation: the nav minus its coast
                'ssAnchorCovar',        ssAnchorCovar, ...           % [n x n] its coast covariance
                'cpiAnchorFound',       logical(cpiAnchorFound), ... % the separation window of the age the caller asked for is open
                'cpiAnchorSeparation',  cpiAnchorSeparation, ...     % [n x 1] its separation: the coast that started before the
                                                                 ... % window the CPI alarms on (CPI_ANCHOR_BEFORE)
                'cpiAnchorCovar',       cpiAnchorCovar, ...          % [n x n] its coast covariance
                'cpiAlarmPerAxis',      logical(cpiAlarmPerAxis), ... % [1x3] the axes the CPI alarmed on, the separation's left out
                'cleanCloseCrept',      logical(cleanCloseCrept), ... % [1x3] with cleanCloseFound: the mark of that window per axis,
                                                                 ... % crept: the reading beyond the allowance on one side on all
                                                                 ... % its epochs but one at most and larger late than early
                'cpiCreepCount',        cpiCreepCount, ...           % [1x3] of the window closed this epoch: its epochs beyond the
                                                                 ... % allowance on the side that holds more of them
                'cpiCreepEarly',        cpiCreepEarly, ...           % [1x3] m: the mean size of the reading over the earlier half of them
                'cpiCreepLate',         cpiCreepLate);               % [1x3] m: and over the later half
        end

        function [report] = zeroMonitorReport

            % Init values
            axisAlarm = zeros(1, 3, 'logical');
            alarm = false;
            scalar = 0.0;
            zeroState = zeros(CST_gnssHybrid.NO_STATES, 1);
            zeroCovar = zeros(CST_gnssHybrid.NO_STATES, CST_gnssHybrid.NO_STATES);

            report = STRUCT_SPF.setMonitorReport(axisAlarm, alarm, ...
                scalar, alarm, alarm, alarm, zeroState, zeroCovar, alarm, zeros(1, 3), zeros(1, 3), zeros(1, 3), zeros(1, 3), ...
                alarm, scalar, zeroState, zeroCovar, alarm, zeroState, zeroCovar, ...
                axisAlarm, axisAlarm, zeros(1, 3), zeros(1, 3), zeros(1, 3));
        end

        function [poolOut] = closeAllWindows(poolIn)

            % Set the output
            poolOut = poolIn;
            poolOut.active(:)    = false;
            poolOut.hadAlarm(:)  = false;
            poolOut.windowAge(:) = 0;
            poolOut.ssActive(:)    = false;
            poolOut.ssWindowAge(:) = 0;

        end

        function [poolOut] = openWindow(poolIn, kfMeas)
            % Open a window in each bank on this epoch's post-update solution:
            % the CPI's (openCpiWindow) and the solution separation's, whose
            % coast is that solution propagated INS-only, so its separation
            % starts at zero and its covariance at P+ (paper E24).

            % Set the output
            poolOut = STRUCT_SPF.openCpiWindow(poolIn, kfMeas);

            % ---- find the first free slot of the separation bank ----
            slotFound = false;
            freeSlot = uint8(1);
            ssWindowLength = CST_spfParam.SS_WINDOW_LENGTH;

            for wIndx = 1:ssWindowLength
                if (~slotFound) && (~poolIn.ssActive(wIndx))
                    freeSlot = wIndx;
                    slotFound = true;
                end % ELSE: an open window, or the free slot is found already
            end

            % ---- initialise the window ----
            if (slotFound)
                poolOut.ssActive(freeSlot)    = true;
                poolOut.ssWindowAge(freeSlot) = 1;

                poolOut.ssSeparation(:, freeSlot)         = zeros(CST_gnssHybrid.NO_STATES, 1);
                poolOut.ssCoastCovariance(:, :, freeSlot) = kfMeas.postCov;
            end % ELSE: no free slot, the bank is full

        end

        function [poolOut] = openCpiWindow(poolIn, kfMeas)
            % Open a window of the CPI bank alone on this epoch's post-update
            % solution: its innovation buffer starts with this epoch, and its
            % coast (the anchor at a clean close) is that solution propagated
            % INS-only, separation zero and covariance P+ (paper E24). The
            % caller in COAST opens these alone: no update there, so the
            % separation has nothing to read.

            % Set the output
            poolOut = poolIn;

            % ---- find the first free slot ----
            slotFound = false;
            freeSlot = uint8(1);
            windowLength = CST_spfParam.WINDOW_LENGTH;

            for wIndx = 1:windowLength
                if (~slotFound) && (~poolIn.active(wIndx))
                    freeSlot = wIndx;
                    slotFound = true;
                end
            end

            % ---- initialise the window ----
            if (slotFound)
                poolOut.active(freeSlot)    = true;
                poolOut.hadAlarm(freeSlot)  = false;
                poolOut.windowAge(freeSlot) = 1;

                poolOut.separation(:, freeSlot)         = zeros(CST_gnssHybrid.NO_STATES, 1);
                poolOut.coastCovariance(:, :, freeSlot) = kfMeas.postCov;

                % kfMeas arrays are fixed MAX_MEAS layouts (rows beyond numMeas
                % are padding, never read): copy whole, no variable slices
                poolOut.innovationBuffer(:, 1, freeSlot)          = kfMeas.innovation;
                poolOut.innovationCovBuffer(:, :, 1, freeSlot)    = kfMeas.innovationCov;
                poolOut.obsMatrixBuffer(:, :, 1, freeSlot)        = kfMeas.obsMatrix;
                poolOut.numMeasBuffer(1, freeSlot)                = kfMeas.numMeas;
            end

        end

        %% ---------------- SS result ----------------
        function [SPF_ssMonitor] = setSSmonitor(alarmPerAxis, anyAlarm, ...
                separation, sigmaSeparation, protectionLevel, ...
                maxProtectionLevel)

            % Define structure
            SPF_ssMonitor = struct( ...
                'alarmPerAxis',       logical(alarmPerAxis), ...
                'anyAlarm',           logical(anyAlarm), ...
                'separation',         separation, ...
                'sigmaSeparation',    sigmaSeparation, ...
                'protectionLevel',    protectionLevel, ...
                'maxProtectionLevel', maxProtectionLevel);
        end

        function [SPF_ssMonitor] = zeroSSmonitor

            % Init values
            axisAlarm = zeros(1, 3, 'logical');
            alarm = false;
            zeroVector = zeros(1, 3);
            scalar = 0.0;

            SPF_ssMonitor = STRUCT_SPF.setSSmonitor(axisAlarm, alarm, ...
                zeroVector, zeroVector, zeroVector, scalar);
        end

        %% ---------------- FSM state ----------------
        function [anchor] = setAnchor(valid, separation, covariance, epoch)
            % Certified-clean coast, kept live: separation = (host solution
            % now) - (anchor coast now), accumulated increments since the
            % anchor window opened; covariance = that coast's P_C. crept is
            % the mark of the clean close the anchor came from, per
            % monitored axis (SPF_monitorPool); an anchor set here, a seed,
            % carries none, and the caller that refreshes it sets the mark.

            % Define structure
            anchor = struct( ...
                'valid',      logical(valid), ...
                'separation', separation, ...
                'covariance', covariance, ...
                'epoch',      uint32(epoch), ...
                'crept',      false(1, 3));
        end

        function [anchor] = zeroAnchor

            % Init values
            valid = false;
            separation = zeros(CST_gnssHybrid.NO_STATES, 1);
            covariance = zeros(CST_gnssHybrid.NO_STATES, CST_gnssHybrid.NO_STATES);
            epoch = uint32(0);

            anchor = STRUCT_SPF.setAnchor(valid, separation, covariance, epoch);

        end

        function [longCoast] = setLongCoast(separation, covariance, epoch, next, restartAt)
            % the long coasts kept beside the anchor: separation(:, i) = host solution minus an INS-only coast
            % started at epoch(i) (0 = not started), covariance(:, :, i) its P_C; restarted in turn every
            % RETURN_RESTART epochs (next, restartAt), so the oldest always spans 80 to 120 s
            longCoast = struct( ...
                'separation', separation, ...       % [n x RETURN_BANK]
                'covariance', covariance, ...       % [n x n x RETURN_BANK]
                'epoch',      uint32(epoch), ...    % [1 x RETURN_BANK] start epoch, 0 = not started
                'next',       uint8(next), ...      % the one restarted next
                'restartAt',  uint32(restartAt));   % the epoch of the next restart
        end

        function [longCoast] = zeroLongCoast
            n  = CST_gnssHybrid.NO_STATES;
            nb = double(CST_spfParam.RETURN_BANK);
            longCoast = STRUCT_SPF.setLongCoast(zeros(n, nb), zeros(n, n, nb), zeros(1, nb), 1, 0);
        end

        function [sys] = setSys(mode, coastCov, probSep, pool, anchor, ...
                dwellCount, probationCount, coastCount, armed, armCount, longCoast, sigmaLatch, probationPastLimit, nominalRun)

            % Define structure
            sys = struct( ...
                'mode',           mode, ...           % CST_spfMode
                'coastCov',       coastCov, ...       % covariance of the protected solution
                'probSep',        probSep, ...        % (active filter) - (coast), increments [n x 1]
                'pool',           pool, ...
                'anchor',         anchor, ...
                'dwellCount',     dwellCount, ...
                'probationCount', probationCount, ...
                'coastCount',     coastCount, ...
                'armed',          logical(armed), ... % monitors active (after the warm-up)
                'armCount',       armCount, ...       % consecutive qualifying epochs so far
                'longCoast',      longCoast, ...      % the long coasts of the return path (setLongCoast)
                'sigmaLatch',     sigmaLatch, ...     % [n x 1] the coast's sigma at the latch: the floor of the
                                                  ... % bound the re-admission tests use (boundCoastCov)
                'probationPastLimit', logical(probationPastLimit), ...  % the open probation's dwell counted passes on the
                                                  ... % coast's own covariance, the hold limit passed: its hand-back is not certified
                'nominalRun',     nominalRun);        % armed NOMINAL epochs in a row since the arming or the hand-back: the
                                                      % separation windows opened within it may serve as the anchor of a latch
        end

        function [sys] = zeroSys

            % Init values
            mode = CST_spfMode.NOMINAL;
            n = CST_gnssHybrid.NO_STATES;
            coastCov = eye(n);
            probSep = zeros(n, 1);
            pool = STRUCT_SPF.zeroMonitorPool;
            anchor = STRUCT_SPF.zeroAnchor;
            dwellCount = 0.0;
            probationCount = 0.0;
            coastCount = 0.0;
            armed = false;
            armCount = 0.0;
            longCoast = STRUCT_SPF.zeroLongCoast;
            sigmaLatch = zeros(n, 1);
            probationPastLimit = false;
            nominalRun = 0.0;

            sys = STRUCT_SPF.setSys(mode, coastCov, probSep, pool, ...
                anchor, dwellCount, probationCount, coastCount, armed, armCount, longCoast, sigmaLatch, probationPastLimit, nominalRun);
        end

        %% ---------------- telemetry / commands ----------------
        function [spoofTel] = setTel(info, kfCommand, nav)

            % Define structure
            spoofTel = struct( ...
                'info',      info, ...
                'kfCommand', kfCommand, ...
                'nav',       nav);
        end

        function [spoofTel] = zeroTel

            % Init values
            info = STRUCT_SPF.zeroInfo;
            kfCommand = STRUCT_SPF.zeroCommand;
            nav = STRUCT_SPF.zeroNav;

            % Define structure
            spoofTel = STRUCT_SPF.setTel(info, kfCommand, nav);
        end

        function [info] = setInfo(mode, ssAlarm, cpiAlarm, ...
                alarmPerAxis, maxProtectionLevel, qReval, revalComputed,...
                dwellCount, eventLatched, eventAnchorEpoch, eventProbationStarted,...
                eventProbationVetoed, eventHandback, anchorMissing, coastEpochs, ...
                inputFault, numMeasClamped, solveFault, ssRatio, cpiRatio, armed, ...
                resetInhibit, coastBudgetExceeded, eventReturn, returnChecked, returnWander, returnLanding, ...
                returnYardstick, handbackUncertified, longSeparation, longSigma, longAge, ssSeparation, ssSigma, eventOwnAnchor, ...
                eventAnchorBefore, anchorCrept, cpiCreepCount, cpiCreepEarly, cpiCreepLate)

            % Define structure
            info = struct( ...
                'mode',                  mode, ...
                'ssAlarm',               logical(ssAlarm), ...
                'cpiAlarm',              logical(cpiAlarm), ...
                'alarmPerAxis',          logical(alarmPerAxis), ...
                'maxProtectionLevel',    maxProtectionLevel, ...
                'qReval',                qReval, ...
                'revalComputed',         logical(revalComputed), ...
                'dwellCount',            dwellCount, ...
                'eventLatched',          logical(eventLatched), ...
                'eventAnchorEpoch',      uint32(eventAnchorEpoch), ...
                'eventProbationStarted', logical(eventProbationStarted), ...
                'eventProbationVetoed',  logical(eventProbationVetoed), ...
                'eventHandback',         logical(eventHandback), ...
                'anchorMissing',         logical(anchorMissing), ...
                'coastEpochs',           coastEpochs, ...
                'inputFault',            logical(inputFault), ...     % non-finite input: gate reset this epoch
                'numMeasClamped',        logical(numMeasClamped), ... % host passed > MAX_MEAS rows (clamped)
                'solveFault',            logical(solveFault), ...     % S or residual covariance unusable this epoch
                'ssRatio',               ssRatio, ...    % [1x3] SS margin: |d|/(k_FA sigma_SS), max over open windows (alarm > 1)
                'cpiRatio',              cpiRatio, ...   % [1x3] CPI margin: q/T_N of windows closed this epoch (alarm > 1)
                'armed',                 logical(armed), ...       % monitors active (false during the warm-up after init)
                'resetInhibit',          logical(resetInhibit), ... % the gate is armed: the host must not apply its protective reset
                'coastBudgetExceeded',   logical(coastBudgetExceeded), ... % the hold limit COAST_BUDGET_EPOCHS has passed: the host may reset
                'eventReturn',           logical(eventReturn), ...   % a return: the nav corrected back to the long coast (at a latch, or in COAST)
                'returnChecked',         logical(returnChecked), ... % the return check ran this epoch (a latch, or a COAST epoch with rows)
                'returnWander',          returnWander, ...           % m: the nav's horizontal wander from the oldest long coast
                'returnLanding',         returnLanding, ... % m: where the GNSS lands, horizontal, from the oldest long coast
                'returnYardstick',       returnYardstick, ... % m: the yardstick of both tests this epoch, K_MISSED_DETECTION * sigma of
                                                        ... % that coast (horizontal) + B; RETURN_WANDER / RETURN_RADIUS never below it
                'handbackUncertified',   logical(handbackUncertified), ... % with eventHandback: the probation opened past the hold
                                                        ... % limit COAST_BUDGET_EPOCHS, the re-admission on the coast's own covariance
                                                        ... % (the paper's recovery): integrity not assured across this hand-back
                'longSeparation',        longSeparation, ... % [1x2] m: the oldest long INS coast, nav minus coast on N and E (the INS's
                                                        ... % own wander over its age while the GNSS is trusted)
                'longSigma',             longSigma, ...      % [1x2] m: that coast's sigma on N and E
                'longAge',               uint32(longAge), ... % epochs since that coast started, 0 with none
                'ssSeparation',          ssSeparation, ...  % [1x3] m: the separation d of the window with the largest SS margin per axis
                'ssSigma',               ssSigma, ...       % [1x3] m: its sigma_SS; the margin is |d| / (K_FALSE_ALERT sigma_SS + B),
                                                        ... % so a clean run's largest |d| is the B the host sets (SS_NOMINAL_BIAS)
                'eventOwnAnchor',        logical(eventOwnAnchor), ... % with eventLatched: the fall-back was on the alarming separation
                                                        ... % window's own coast, not on the anchor; eventAnchorEpoch is then the
                                                        ... % epoch that window opened, where for the anchor it is its last refresh
                'eventAnchorBefore',     logical(eventAnchorBefore), ... % with eventLatched: the CPI alarmed after a clean close
                                                        ... % marked crept and the fall-back was on the coast that started before
                                                        ... % its alarming window (CPI_ANCHOR_BEFORE); eventAnchorEpoch is then
                                                        ... % the epoch that coast started
                'anchorCrept',           logical(anchorCrept), ... % [1x3] the mark the anchor carries after this epoch, per monitored
                                                        ... % axis: its window read as a drag creeping up; on a latch epoch
                                                        ... % the mark the choice of the coast was made on
                'cpiCreepCount',         cpiCreepCount, ... % [1x3] of the CPI window closed this epoch: its epochs with the reading
                                                        ... % beyond the allowance on the side that holds more of them
                'cpiCreepEarly',         cpiCreepEarly, ... % [1x3] m: the mean size of the reading over the earlier half of them
                'cpiCreepLate',          cpiCreepLate);     % [1x3] m: and over the later half; crept is all but one epoch at
                                                            % most and the later above the earlier. The read behind the mark an
                                                            % anchor carries is that of the epoch the anchor was refreshed on
        end

        function [info] = zeroInfo

            % Init values
            mode                  = CST_spfMode.NOMINAL;
            ssAlarm               = false;
            cpiAlarm              = false;
            alarmPerAxis          = false(1, 3);
            maxProtectionLevel    = 0.0;
            qReval                = 0.0;
            revalComputed         = false;
            dwellCount            = 0;
            eventLatched          = false;
            eventAnchorEpoch      = uint32(0);
            eventProbationStarted = false;
            eventProbationVetoed  = false;
            eventHandback         = false;
            anchorMissing         = false;
            coastEpochs           = 0;
            inputFault            = false;
            numMeasClamped        = false;
            solveFault            = false;
            ssRatio               = zeros(1, 3);
            cpiRatio              = zeros(1, 3);
            armed                 = false;
            resetInhibit          = false;
            coastBudgetExceeded   = false;
            eventReturn           = false;
            returnChecked         = false;
            returnWander          = 0.0;
            returnLanding         = 0.0;
            returnYardstick       = 0.0;
            handbackUncertified   = false;
            longSeparation        = zeros(1, 2);
            longSigma             = zeros(1, 2);
            longAge               = uint32(0);
            ssSeparation          = zeros(1, 3);
            ssSigma               = zeros(1, 3);
            eventOwnAnchor        = false;
            eventAnchorBefore     = false;
            anchorCrept           = false(1, 3);
            cpiCreepCount         = zeros(1, 3);
            cpiCreepEarly         = zeros(1, 3);
            cpiCreepLate          = zeros(1, 3);

            % Define structure
            info = STRUCT_SPF.setInfo(mode, ssAlarm, cpiAlarm, ...
                alarmPerAxis, maxProtectionLevel, qReval, revalComputed,...
                dwellCount, eventLatched, eventAnchorEpoch, eventProbationStarted,...
                eventProbationVetoed, eventHandback, anchorMissing, coastEpochs, ...
                inputFault, numMeasClamped, solveFault, ssRatio, cpiRatio, armed, ...
                resetInhibit, coastBudgetExceeded, eventReturn, returnChecked, returnWander, returnLanding, ...
                returnYardstick, handbackUncertified, longSeparation, longSigma, longAge, ssSeparation, ssSigma, eventOwnAnchor, ...
                eventAnchorBefore, anchorCrept, cpiCreepCount, cpiCreepEarly, cpiCreepLate);
        end

        function [command] = setCommand(startTrial)
            % startTrial true = probation opens: the host must start its TRIAL
            % filter as a copy of the operational (coasting) KF, states and
            % covariance as the 100 Hz side extrapolated them.

            % Define structure
            command = struct( ...
                'startTrial', logical(startTrial));
        end

        function [command] = zeroCommand

            % Init values
            startTrial = false;

            % Define structure
            command = STRUCT_SPF.setCommand(startTrial);
        end

        function [nav] = setNav(applyCorrection, state, correction, covar, sigmaPosition)
            % applyCorrection true on LATCH and COMMIT epochs: (state, covar)
            % is a complete update result (x+, P+) for the OPERATIONAL KF,
            % expressed in the host's KF-state space. The host passes it to
            % its normal setKF exactly like any kfUpdate result.
            % correction = state - (this epoch's x+ of the active filter) is
            % the same information as an increment (diagnostics / harness).

            % Define structure
            nav = struct( ...
                'applyCorrection', logical(applyCorrection), ...
                'state',           state, ...         % [n x 1] x+ to hand to setKF
                'correction',      correction, ...    % [n x 1] increment form of the same
                'covar',           covar, ...         % [n x n] P+ / protected-solution covariance
                'sigmaPosition',   sigmaPosition);    % [3 x 1] 1-sigma of position
        end

        function [nav] = zeroNav

            % Init values
            n = CST_gnssHybrid.NO_STATES;
            nav = STRUCT_SPF.setNav(false, zeros(n, 1), zeros(n, 1), eye(n), zeros(3, 1));
        end

        %% ---------------- host-side Doppler episode screen ----------------
        function [screen] = dopplerScreenState

            % Init values: no coast, no previous velocity, no episode (SPF_dopplerScreen)
            screen = struct( ...
                'anchored',   false, ...          % a coast exists
                'inEpisode',  false, ...          % the range-rate rows are held out
                'havePrev',   false, ...          % a previous velocity to difference against
                'vCoast',     zeros(1, 3), ...    % [1 x 3] NED m/s, the coast
                'vHatPrev',   zeros(1, 3), ...    % [1 x 3] NED m/s, nav velocity less prior state at the previous call
                'incPrev',    zeros(1, 3), ...    % [1 x 3] NED m/s, the update's velocity step at the previous call, host-written
                'hold',       0, ...              % epochs in the episode
                'blind',      0, ...              % consecutive calls without rows to judge, the coast carried blind
                'rel',        0, ...              % consecutive epochs back within the tolerance
                'above',      0, ...              % consecutive epochs beyond it, before an episode
                'tAnchor',    0.0, ...            % s since the coast was anchored on the rows
                'speedSince', 0.0);               % m/s of speed change since then
        end

        function [prm] = dopplerScreenParam

            % the screen's constants (docs/HOST_DECISIONS.md section 17)
            prm = struct( ...
                'FLOOR',         0.20, ...        % m/s, the tolerance on a fresh anchor
                'DRIFT_RATE',    0.005, ...       % m/s per s of coast, tilt and bias drift of the IMU
                'HEADING_SIGMA', 5.0e-3, ...      % rad, a heading error on the speed change since the anchor
                'ALPHA',         0.10, ...        % the anchor's share of each accepted epoch's rows
                'CONFIRM',       2, ...           % epochs beyond the tolerance that start an episode
                'RELEASE',       4, ...           % epochs within it that end one
                'RELEASE_GROW',  10, ...          % one more release epoch per this many epochs held
                'HOLD',          40, ...          % epochs after which the IMU alone can no longer judge
                'EPOCH_DT',      0.5, ...         % s between calls
                'MIN_RATE_ROWS', 4, ...           % rate rows needed for a fit with redundancy
                'ROWS_SIGN',     -1);             % -1: the innovation is predicted minus measured
        end

        %% ---------------- host-side altitude cross-check ----------------
        function [state] = altCheckState

            % Init values: no calibration, no window, no flag (SPF_altCheck)
            windowLength = 10;                                % epochs, the cross-check's own window: 5 s at EPOCH_DT. It does
                                                              % not follow the gate's WINDOW_LENGTH when that is retuned
            state = struct( ...
                'init',      false, ...                       % the calibration holds a first pair
                'armed',     false, ...                       % the change test judges
                'suspected', false, ...                       % the change test's flag
                'absLast',   false, ...                       % the absolute test's verdict on the last valid pair
                'havePrev',  false, ...                       % a valid pair one epoch back
                'count',     0, ...                           % valid epochs since the calibration or the window started
                'gap',       0, ...                           % consecutive epochs without a valid pair
                'above',     0, ...                           % consecutive epochs with the window median over its gate
                'below',     0, ...                           % consecutive epochs with it under
                'fill',      0, ...                           % epochs in the window
                'difFill',   0, ...                           % changes in the scatter buffer
                'calib',     zeros(3, 1), ...                 % offset at the present height (m), height term (m per km), timing term (s)
                'calibCov',  zeros(3, 3), ...                 % their covariance
                'dPrev',     0.0, ...                         % m, the difference at the previous valid pair
                'hPrev',     0.0, ...                         % m, the pressure altitude there
                'sink',      0.0, ...                         % m/s, the pressure altitude's smoothed rate of change, positive up:
                                                          ... % negative in a descent
                'innBuf',    zeros(windowLength, 1), ...      % m, the last innovations
                'difBuf',    zeros(3 * windowLength, 1));     % m, the last sample-to-sample changes of the difference: three
                                                              % windows, so that the scatter does not fall with one quiet window
        end

        function [prm] = altCheckParam

            % the cross-check's constants (docs/HOST_DECISIONS.md section 18)
            prm = struct( ...
                'EPOCH_DT',      0.5, ...         % s between calls
                'K_SIGMA',       5.2331, ...      % the article's k_FA for a window of 10 epochs at the SS false-alert budget of
                                              ... % kujur_params over three axes, on the window median; the cross-check's
                                              ... % own figure, which does not follow the gate's when that is retuned
                'BARO_NOMINAL_BIAS',  0.0, ...    % m, the allowance B: the host's. It carries the receiver's own slow height error,
                                              ... % which the scatter does not see: the largest excess held for CONFIRM epochs
                                              ... % over several clean flights, not over one
                'SIGMA_MIN',     1.0, ...         % m, the scatter never read below this: a receiver's height noise. Without it
                                              ... % quantised or repeated samples read a scatter of zero and close the gate
                'SIGMA_START',   5.0, ...         % m, the scatter and the offset's sigma before the buffer can say
                'MIN_CHANGES',   5, ...           % changes in the buffer before the scatter is read from it; with fewer than a
                                              ... % window it is not read below SIGMA_START
                'SIGMA_HEIGHT0', 100.0, ...       % m per km: 10 %, the standard atmosphere 30 K off, the edge of the climate
                                              ... % taken as one sigma
                'SIGMA_TIMING0', 0.29, ...        % s: the two samples up to one epoch apart either way, spread evenly: 0.5 / sqrt(3)
                'Q_OFFSET',      0.04, ...        % m^2 per s: 2 m in 100 s, a hPa per 100 km at sea level crossed at 250 m/s. The
                                              ... % receiver's own slow error is not in it and goes to B. A level flag on a
                                              ... % jump of J m stands (J / K_SIGMA)^2 / Q_OFFSET seconds
                'Q_HEIGHT',      225.0, ...       % (m per km)^2 per km of height change: 15 m per km per root km, some 5 K between
                                              ... % layers. Provisional and the host's: from the wander of the learned height
                                              ... % term along a clean descent. It sets the gate in a descent: at 25 a 40 m
                                              ... % jump at 120 m/s was flagged in 72 % of synthetic flights against 13 % here
                'Q_TIMING',      1.0e-6, ...      % s^2 per s: the mismatch is the installation's and stays
                'ALPHA_SINK',    0.25, ...        % the share of each epoch's rate in the smoothed sink: 2 s at EPOCH_DT
                'GATE',          3.0, ...         % sigma: an innovation beyond it is not learned
                'CONFIRM',       3, ...           % epochs over the gate that set the flag
                'RELEASE',       10, ...          % judged epochs under it that clear the flag: a number of its own, one window here
                'ARM_EPOCHS',    20, ...          % valid epochs before the change test judges
                'GAP_MAX',       10, ...          % epochs without a valid pair after which the window starts afresh
                'ABS_BASE',      440.0, ...       % m: the geoid under an ellipsoidal height (107 m) and 40 hPa of surface pressure at 8.3 m per hPa
                'ABS_SLOPE',     0.10);           % m per m of pressure altitude: 10 %, the standard atmosphere 30 K off
        end

        function [altXCheck] = setAltXCheck(suspect, changeSuspected, absSuspected, armed, valid, ...
                altDiff, innovation, sigma, ratio, excess, noiseSigma, calib)

            % Define structure
            altXCheck = struct( ...
                'suspect',         logical(suspect), ...          % either test
                'changeSuspected', logical(changeSuspected), ...  % the difference moved away from its calibration
                'absSuspected',    logical(absSuspected), ...     % the difference itself is beyond the absolute limit
                'armed',           logical(armed), ...            % the change test judges
                'valid',           logical(valid), ...            % both altitudes usable this call
                'altDiff',         altDiff, ...                   % m, receiver altitude minus pressure altitude
                'innovation',      innovation, ...                % m, what the calibration does not explain
                'sigma',           sigma, ...                     % m, of the innovation
                'ratio',           ratio, ...                     % the window median beyond the allowance over its gate, over above 1
                'excess',          excess, ...                    % m, the window median beyond its gate before the allowance: held for
                                                              ... % CONFIRM armed epochs on clean flights it is what B has to cover
                'noiseSigma',      noiseSigma, ...                % m, the scatter read from the sample-to-sample changes
                'calib',           calib);                        % [3 x 1] offset (m), height term (m per km), timing term (s)
        end

        function [altXCheck] = zeroAltXCheck

            % Init values
            altXCheck = STRUCT_SPF.setAltXCheck(false, false, false, false, false, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, zeros(3, 1));
        end

    end
end

%------------------------------------------------------------------------
