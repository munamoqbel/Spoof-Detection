%******************************************************************************************
% DESCRIPTION:
% Altitude cross-check for the host: is the receiver's altitude moving in a
% way the pressure altitude does not? The pressure altitude is the one
% height reference a spoofer of the GNSS signals cannot touch, so a
% vertical spoof shows as a change of the difference between the two.
%
% The difference itself is not small and not constant. The standard
% atmosphere is not the atmosphere of the day (some 8 m per hPa of surface
% pressure, a few per cent of the height per 10 K of temperature), the
% receiver may give a height above the ellipsoid, and the two samples are
% not taken at the same instant, which reads as the sink rate times the
% mismatch. So two tests run side by side:
%   absolute      |rxAlt - pressAlt| against ABS_BASE + ABS_SLOPE * height:
%                 loose by nature, it needs no history and so is the only
%                 test that can see a spoof already on at start-up or
%                 placed at a reset
%   change        the difference against a calibration learned while the
%                 two agree: a three-state Kalman filter of
%                     offset      the difference at the present height (m)
%                     heightTerm  its local slope with height (m per km)
%                     timingTerm  what goes with the sink rate (s): the
%                                 mismatch of the two samples and whatever
%                                 else the first seconds of a dive held;
%                                 not a measurement of the mismatch
%                 with  offset <- offset + heightTerm * dh  from epoch to
%                 epoch and  d = offset + timingTerm * sink + noise.  The
%                 sink is the pressure altitude's own smoothed rate, and
%                 both it and the height change dh come from the samples
%                 before the current one, and both are zero while the sink
%                 is within GATE sigma of what the noise alone gives its
%                 smoothed rate: a regressor made of noise is read as a
%                 height term, minus one when it holds the current sample,
%                 plus a few tenths after an hour of level flight when it
%                 holds the earlier ones, and the next change of altitude
%                 is then flagged. The innovation nu is what the
%                 calibration cannot explain.
%   scatter       from the sample-to-sample changes of the difference, as a
%                 median absolute deviation about their median, over the
%                 last N changes and over the whole buffer, the larger of
%                 the two and never below SIGMA_MIN. A jump of the
%                 difference is one change among many and leaves the
%                 median where it was; a noisy phase moves every change and
%                 raises it within half a window; a steady ramp is the
%                 median itself and is taken out. With fewer changes than
%                 a window the scatter is not read below SIGMA_START: a few
%                 changes can read low by chance, and the calibration
%                 would then fit the noise.
%   statistic     the median of the last N innovations against
%                     K_SIGMA * sqrt(calVar + (pi / 2) * noiseVar / N) + B
%                 the article's separation gate (the alarm rule under
%                 Eq. 52: a separation against k_FA sigma plus the
%                 allowance) on a window median instead of one sample.
%                 A shift moves the median once it fills half the window;
%                 a burst of noise does not, and by the time it fills half
%                 the window the scatter has risen with it. A sum of
%                 squares over the window reads such a burst as a shift for
%                 the seconds the scatter takes to follow.
%   flag          CONFIRM consecutive epochs over the gate set
%                 changeSuspected; RELEASE consecutive judged epochs under
%                 it clear it. The calibration learns on epochs that are
%                 not flagged, with the window median under its gate and
%                 nu within GATE sigma of that median: a single wild sample
%                 is refused, and a shift the median confirms and the gate
%                 cannot call one is learned, or the calibration would
%                 stand frozen and silent for good. While it is frozen its
%                 variance keeps growing (Q_OFFSET, Q_HEIGHT) and the gate
%                 with it, so the flag is an event and not a state: a jump
%                 of J metres that stays is flagged for about
%                 (J / K_SIGMA)^2 / Q_OFFSET seconds on a level leg, a
%                 minute and a half for 10 m, and for seconds in a fast
%                 descent, where the gate outgrows it with the height
%                 crossed; it is then learned in full. A host that must act
%                 for longer latches the flag itself and clears it with
%                 reset.
% When a new dynamic regime starts (a dive) the height and timing terms are
% not known yet; their variance enters calVar through the height change
% and the sink, so the test is desensitised for the seconds it takes to
% learn them and recovers by itself. An event that shifts the static
% source itself is a jump of the difference like any other, and the host
% marks it with reset, held until the shift is over: a change of
% configuration, or of the flow around the static port with speed or load
% factor. The receiver's own steps, a new satellite set or the first fixes
% after an outage, are a clean flight's excess and belong in
% PRESS_NOMINAL_BIAS.
%
% INPUTS:
%   - stateIn        STRUCT_SPF.altCheckState, carried by the host from
%                    call to call
%   - pressAlt       pressure altitude from the static pressure (m), the
%                    host's own conversion
%   - pressAltValid  logical
%   - rxAlt          the receiver's altitude (m), any datum
%   - rxAltValid     logical
%   - reset          logical, true starts the calibration afresh
%   - prm            STRUCT_SPF.altCheckParam
%
% OUTPUTS:
%   - stateOut       the state for the next call
%   - altXCheck      STRUCT_SPF.setAltXCheck: suspect (either test),
%                    changeSuspected, absSuspected, armed (the change test
%                    judges), valid (both altitudes usable this call),
%                    altDiff (m), innovation (m), sigma (m, of the
%                    innovation), ratio (the statistic over its gate),
%                    excess (m, the window median beyond its gate before
%                    the allowance), noiseSigma (m), calib ([3 x 1]
%                    offset, height term, timing term)
%
% ASSUMPTIONS AND LIMITATIONS:
% One call per epoch of EPOCH_DT; an epoch without a valid pair is counted
% as a gap, and after more than GAP_MAX of them the window starts afresh
% and the test judges again ARM_EPOCHS valid epochs later. On a call
% without a valid pair the two flags are the last ones and the numbers
% are zero. The window, N epochs, and the counts of altCheckParam are
% epochs: the delays and the reach quoted in section 18 are for N = 10 at
% an EPOCH_DT of 0.5 s and scale with both. The change
% test judges after ARM_EPOCHS valid epochs with a full window, so a spoof
% already on when the calibration starts, at start-up or at a reset, is
% calibrated in and left to the absolute test, which is loose: a jump
% placed from CONFIRM epochs before a reset to the re-arming after it
% passes whole. The host can check a marked event itself: altDiff before
% it against altDiff after it, within the shift a clean event showed.
% What the calibration can follow it learns without a flag: with the
% constants here a drag under about 0.3 m/s on a level leg, a jump under
% about 4 m there and under about 50 m in a descent of 120 m/s with 7 m of
% pressure noise, and in a descent a drag under about a tenth of the sink
% rate, which is not separable from the height term. A gap in a descent
% costs the calibration its reach with the height crossed, so a jump
% inside it can pass, and gaps that keep recurring keep the test from
% arming. The scatter is read from the receiver's altitude too: noise on
% it opens the gate, so the host watches noiseSigma and armed as it
% watches the flags. The timing term is read low and the height term is
% disturbed by a pull-out: a second descent starts from that. A spoof that
% holds the receiver's height true is not seen at all. The allowance B is
% zero here and is the host's, as the gate's two allowances are: it carries
% the receiver's own slow height
% error, which the scatter does not see, and is the largest excess held
% for CONFIRM epochs over several clean flights, not over one
% (tools/altCheckReplay). Element loops on fixed sizes (Coder); no
% persistent state.
%
% REQUIREMENT TRACEABILITY:
% docs/HOST_DECISIONS.md section 18
% - PAPER MAPPING (Kujur 2024, on one scalar)
%    alarm rule under Eq. 52: |q| > k_FA * sigma + B, q the window median
%
%******************************************************************************************
%#codegen
function [stateOut, altXCheck] = SPF_altCheck(stateIn, pressAlt, pressAltValid, rxAlt, rxAltValid, reset, prm)

% Define variables
NUM_CAL       = 3;                                  % offset, height term, timing term
MAD_TO_STD    = 1.4826;                             % median absolute deviation to sigma, normal scatter
MEDIAN_FACTOR = 1.5707963267948966;                 % pi / 2: the variance of a median over that of a mean
M_PER_KM      = 1000.0;
windowLength  = numel(stateIn.innBuf);
difLength     = numel(stateIn.difBuf);
stateOut  = stateIn;
altXCheck = STRUCT_SPF.zeroAltXCheck;

if (reset)
    stateOut = STRUCT_SPF.altCheckState;
end % ELSE: the state carries on

pressAltM = double(pressAlt);                       % the host's altitudes in whatever class it keeps them
rxAltM    = double(rxAlt);
valid = pressAltValid && rxAltValid && isfinite(pressAltM) && isfinite(rxAltM);

if (~valid)
    % ---- a gap: nothing to judge; both flags and the calibration stand ----
    stateOut.gap = stateOut.gap + 1;
    if (stateOut.gap > prm.GAP_MAX)
        stateOut.havePrev = false;                  % no change is read across a long gap
        stateOut.armed    = false;                  % the window starts afresh after a long gap
        stateOut.fill    = 0;
        stateOut.difFill = 0;
        stateOut.count   = 0;
        stateOut.above   = 0;
        stateOut.below   = 0;
    end % ELSE: a short gap: the window is kept, and the next change is read across it, as with a receiver
        %       that gives its altitude on every second call
    altXCheck.changeSuspected = stateOut.suspected;
    altXCheck.absSuspected    = stateOut.absLast;
    altXCheck.suspect         = stateOut.suspected || stateOut.absLast;
    altXCheck.armed           = stateOut.armed;
    altXCheck.calib           = stateOut.calib;
else
    altDiff = rxAltM - pressAltM;
    elapsed = (stateOut.gap + 1.0) * prm.EPOCH_DT;

    % ---- the absolute test: no history needed ----
    absSuspected = (abs(altDiff) > prm.ABS_BASE + prm.ABS_SLOPE * max(pressAltM, 0.0));
    stateOut.absLast = absSuspected;

    innovation = 0.0;
    sigma      = 0.0;
    ratio      = 0.0;
    excess     = 0.0;
    noiseSigma = prm.SIGMA_START;

    if (~stateOut.init)
        % ---- the calibration starts on this pair ----
        stateOut.init     = true;
        stateOut.sink     = 0.0;
        stateOut.count    = 1;
        stateOut.calib    = zeros(NUM_CAL, 1);
        stateOut.calib(1) = altDiff;
        stateOut.calibCov = zeros(NUM_CAL, NUM_CAL);
        stateOut.calibCov(1, 1) = prm.SIGMA_START * prm.SIGMA_START;
        stateOut.calibCov(2, 2) = prm.SIGMA_HEIGHT0 * prm.SIGMA_HEIGHT0;
        stateOut.calibCov(3, 3) = prm.SIGMA_TIMING0 * prm.SIGMA_TIMING0;
    else
        % ---- the scatter of the difference, from its sample-to-sample changes ----
        if (stateOut.havePrev)
            for i = 1:(difLength - 1)
                stateOut.difBuf(i) = stateOut.difBuf(i + 1);
            end
            stateOut.difBuf(difLength) = altDiff - stateOut.dPrev;
            stateOut.difFill = min(stateOut.difFill + 1, difLength);
        end % ELSE: no change to read on the first pair or across a long gap
        if (stateOut.difFill >= prm.MIN_CHANGES)
            numShort   = min(stateOut.difFill, windowLength);
            sigmaShort = MAD_TO_STD * SPF_medianDeviation(stateOut.difBuf, numShort) / sqrt(2.0);
            sigmaLong  = MAD_TO_STD * SPF_medianDeviation(stateOut.difBuf, stateOut.difFill) / sqrt(2.0);
            noiseSigma = max(prm.SIGMA_MIN, max(sigmaShort, sigmaLong));
            if (stateOut.difFill < windowLength)
                noiseSigma = max(noiseSigma, prm.SIGMA_START);   % fewer changes than a window can read low by chance: they may
            end % ELSE: a full window of changes, its own reading stands  % raise the starting scatter, not lower it
        end % ELSE: too few changes yet, the starting scatter stands
        noiseVar = noiseSigma * noiseSigma;

        % ---- the regressors only when the sink stands clear of what the noise alone gives its smoothed rate:
        %      the sigma of the smoothed rate of a white noise of noiseSigma is noiseSigma * sqrt(2 a^2 / (2 - a)) / dt ----
        sinkNoise = noiseSigma * sqrt(2.0 * prm.ALPHA_SINK * prm.ALPHA_SINK / (2.0 - prm.ALPHA_SINK)) / prm.EPOCH_DT;
        if (abs(stateOut.sink) > prm.GATE * sinkNoise)
            sinkUsed = stateOut.sink;
        else
            sinkUsed = 0.0;                         % level flight: nothing to regress on but noise
        end

        % ---- the calibration carried to this epoch: the offset moves with the
        %      height term over the height change expected from the earlier samples ----
        heightStep = sinkUsed * elapsed / M_PER_KM;                      % km
        stateOut.calib(1) = stateOut.calib(1) + stateOut.calib(2) * heightStep;
        carry = eye(NUM_CAL);
        carry(1, 2) = heightStep;
        calibCov = carry * stateOut.calibCov * carry';
        % the height term walks with the height crossed; over one step that walk reaches the offset too
        calibCov(1, 1) = calibCov(1, 1) + prm.Q_OFFSET * elapsed + prm.Q_HEIGHT * abs(heightStep) * heightStep * heightStep / 3.0;
        calibCov(1, 2) = calibCov(1, 2) + prm.Q_HEIGHT * abs(heightStep) * heightStep / 2.0;
        calibCov(2, 1) = calibCov(2, 1) + prm.Q_HEIGHT * abs(heightStep) * heightStep / 2.0;
        calibCov(2, 2) = calibCov(2, 2) + prm.Q_HEIGHT * abs(heightStep);
        calibCov(3, 3) = calibCov(3, 3) + prm.Q_TIMING * elapsed;

        obs = [1.0; 0.0; sinkUsed];
        predicted = 0.0;
        calVar    = 0.0;
        for i = 1:NUM_CAL
            predicted = predicted + obs(i) * stateOut.calib(i);
            for j = 1:NUM_CAL
                calVar = calVar + obs(i) * calibCov(i, j) * obs(j);
            end
        end
        innovation = altDiff - predicted;
        sigma      = sqrt(calVar + noiseVar);

        % ---- the window: the median of the last innovations against the gate ----
        for i = 1:(windowLength - 1)
            stateOut.innBuf(i) = stateOut.innBuf(i + 1);
        end
        stateOut.innBuf(windowLength) = innovation;
        stateOut.fill = min(stateOut.fill + 1, windowLength);
        shift = SPF_medianOfLast(stateOut.innBuf, stateOut.fill);
        gate   = prm.K_SIGMA * sqrt(calVar + MEDIAN_FACTOR * noiseVar / stateOut.fill);
        ratio  = max(abs(shift) - prm.PRESS_NOMINAL_BIAS, 0.0) / gate;
        excess = abs(shift) - gate;                     % m, before the allowance: what B has to cover on a clean flight

        % ---- arming and the flag ----
        stateOut.count = stateOut.count + 1;
        stateOut.armed = (stateOut.count >= prm.ARM_EPOCHS) && (stateOut.fill >= windowLength);
        over = stateOut.armed && (ratio > 1.0);
        if (over)
            stateOut.above = stateOut.above + 1;
            stateOut.below = 0;
        elseif (stateOut.armed)
            stateOut.below = stateOut.below + 1;
            stateOut.above = 0;
        else
            stateOut.above = 0;                         % not judging: no epoch counts towards the release
        end
        if (~stateOut.suspected) && (stateOut.above >= prm.CONFIRM)
            stateOut.suspected = true;
        elseif (stateOut.suspected) && (stateOut.below >= prm.RELEASE)
            stateOut.suspected = false;
        end % ELSE: the flag stands as it is

        % ---- the calibration learns what is not flagged: the window median under its gate, and this sample
        %      within GATE sigma of that median. A single wild sample is refused; a shift the median confirms
        %      and the gate cannot call one is learned, or the calibration would stand frozen and silent ----
        learn = (ratio <= 1.0) && (~stateOut.suspected) && (abs(innovation - shift) <= prm.GATE * sigma);
        if (learn)
            innovVar = calVar + noiseVar;
            gain = zeros(NUM_CAL, 1);
            for i = 1:NUM_CAL
                for j = 1:NUM_CAL
                    gain(i) = gain(i) + calibCov(i, j) * obs(j);
                end
                gain(i) = gain(i) / innovVar;
            end
            keep = eye(NUM_CAL);
            for i = 1:NUM_CAL
                stateOut.calib(i) = stateOut.calib(i) + gain(i) * innovation;
                for j = 1:NUM_CAL
                    keep(i, j) = keep(i, j) - gain(i) * obs(j);
                end
            end
            calibCov = keep * calibCov * keep' + (gain * gain') * noiseVar;   % Joseph form
        end % ELSE: frozen, the variance carried forward as grown
        stateOut.calibCov = (calibCov + calibCov') / 2.0;

        % ---- the sink rate from the pressure altitude itself, smoothed, for the next call ----
        rate = (pressAltM - stateOut.hPrev) / elapsed;
        stateOut.sink = stateOut.sink + prm.ALPHA_SINK * (rate - stateOut.sink);
    end

    stateOut.dPrev    = altDiff;
    stateOut.hPrev    = pressAltM;
    stateOut.havePrev = true;
    stateOut.gap      = 0;

    altXCheck = STRUCT_SPF.setAltXCheck(stateOut.suspected || absSuspected, stateOut.suspected, absSuspected, ...
        stateOut.armed, true, altDiff, innovation, sigma, ratio, excess, noiseSigma, stateOut.calib);
end

end

%------------------------------------------------------------------------

function [deviation] = SPF_medianDeviation(buffer, count)
% the median absolute deviation about the median of the last count entries of buffer
bufLength = numel(buffer);
work = zeros(bufLength, 1);
num  = min(max(count, 1), bufLength);
center = SPF_medianOfLast(buffer, num);
for i = 1:num
    work(i) = abs(buffer(bufLength - num + i) - center);
end
deviation = SPF_medianOfFirst(work, num);
end

%------------------------------------------------------------------------

function [med] = SPF_medianOfLast(buffer, count)
% the median of the last count entries of buffer
bufLength = numel(buffer);
work = zeros(bufLength, 1);
num  = min(max(count, 1), bufLength);
for i = 1:num
    work(i) = buffer(bufLength - num + i);
end
med = SPF_medianOfFirst(work, num);
end

%------------------------------------------------------------------------

function [med] = SPF_medianOfFirst(work, num)
% the median of the first num entries of work, by insertion sort on a copy
sorted = work;
for i = 2:num
    key = sorted(i);
    j = i - 1;
    while (j >= 1) && (sorted(j) > key)
        sorted(j + 1) = sorted(j);
        j = j - 1;
    end
    sorted(j + 1) = key;
end
half = floor(num / 2);
if (2 * half == num)
    med = (sorted(half) + sorted(half + 1)) / 2.0;
else
    med = sorted(half + 1);
end
end
