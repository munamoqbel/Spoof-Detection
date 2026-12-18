function [res] = altCheckReplay(t, rxAlt, pressAlt, valid, prm, resetAt, probes, dtCall)
%ALTCHECKREPLAY  SPF_altCheck replayed over a logged flight: what it reads, the allowance the flight needs and
%   what it would catch.
%   res = altCheckReplay(t, rxAlt, pressAlt)                 every sample valid, the constants of STRUCT_SPF.altCheckParam,
%                                                            one call every 0.5 s
%   res = altCheckReplay(t, rxAlt, pressAlt, valid)          valid [K x 1] logical, or [K x 2] for the receiver and the
%                                                            pressure; [] for all valid
%   res = altCheckReplay(..., valid, prm)                    the constants to try; [] for the defaults
%   res = altCheckReplay(..., prm, resetAt)                  [n x 2] intervals (s) over which the host holds reset, an
%                                                            event that shifts the static source; [] for none
%   res = altCheckReplay(..., resetAt, probes)               what to inject into the receiver's altitude to read the reach:
%                                                            a struct with jump (m), drag (m/s) and every (s between
%                                                            injection times); [] for jumps of 10 20 30 50 100 m, drags
%                                                            of 0.5 1 2 m/s, every 30 s; false for no probing
%   res = altCheckReplay(..., probes, dtCall)                the interval of the host's calls (s), default 0.5
%   t (s), rxAlt the receiver's altitude (m) and pressAlt the pressure altitude (m) of a flight WITHOUT a spoof, at any
%   rate; the tool takes the sample nearest each call time, as a host calling every dtCall would.
%
%   1. The flight as the function reads it: per band of sink rate (level under 5 m/s, 5 to 50 m/s, above 50 m/s) the
%      epochs, the scatter it measures (median and largest), the largest statistic over its gate, and the flagged epochs;
%      the calibration it ends with. A flag on a clean flight is a false one.
%   2. The allowance by the host's rule: the smallest B on a half-metre grid, up to 30 m, with which the flight raises no
%      change flag, beside the largest excess over the gate the flight held for CONFIRM epochs. It is the PRESS_NOMINAL_BIAS of
%      STRUCT_SPF.altCheckParam for this installation, to be taken over several clean flights with the margin the host
%      wants: the allowance of one flight is exceeded by the next about every second time.
%   3. The reach, with that allowance: each jump and each drag injected into the receiver's altitude at one time after
%      another, the function restarted from the state it had there on the clean flight; per size and band the share
%      flagged within 40 s (jumps) or 60 s (drags) and the median delay. What is not flagged at a size is not seen at
%      that size on this flight.
%   MATLAB desktop tool, not codegen. Runs under Octave with tools/octave_shim (slowly: a call costs milliseconds there).
%
%   Result: t (the call times), n, change, absolute, armed, ratio, excess, noise, innovation, sigma, calib, sink (per call),
%   heldExcess (m, the largest excess held for CONFIRM armed epochs with the constants as given), bands
%   (names and per band epochs, noiseMedian, noiseMax, ratioMax, flagged), heightTerm (m per km, the median while the
%   sink rate is above 5 m/s, NaN on a level flight), allowance (m, NaN when 30 m is not enough),
%   flaggedAtGiven (epochs flagged with the constants as given), and probe (a struct array: kind, size, band, tried,
%   caught, delayMedian), empty without probing.

if nargin < 4, valid = []; end
if nargin < 5 || isempty(prm), prm = STRUCT_SPF.altCheckParam; end
if nargin < 6, resetAt = []; end
if nargin < 7, probes = []; end
if nargin < 8 || isempty(dtCall), dtCall = 0.5; end
t = double(t(:));  rxAlt = double(rxAlt(:));  pressAlt = double(pressAlt(:));
K = min([numel(t), numel(rxAlt), numel(pressAlt)]);
if K < 2, error('altCheckReplay: at least two samples'); end
if isempty(valid), valid = true(K, 2); end
if size(valid, 2) == 1, valid = [valid(:), valid(:)]; end
doProbe = ~(islogical(probes) && isscalar(probes) && ~probes);
if ~doProbe || isempty(probes)
    probes = struct('jump', [10 20 30 50 100], 'drag', [0.5 1 2], 'every', 30);
end
JUMP_WAIT = 40.0;  DRAG_WAIT = 60.0;  GRID = 0:0.5:30;
BAND_EDGES = [5 50];  bandNames = {'level, under 5 m/s', '5 to 50 m/s', 'above 50 m/s'};

%% the calls a host would make
tc = (t(1):dtCall:t(K))';  n = numel(tc);
idx = round(interp1(t(1:K), (1:K)', tc, 'linear'));
idx = min(max(idx, 1), K);
rx = rxAlt(idx);  pr = pressAlt(idx);
okRx = logical(valid(idx, 1));  okPr = logical(valid(idx, 2));
reset = false(n, 1);
for i = 1:size(resetAt, 1)
    reset = reset | (tc >= resetAt(i, 1) & tc < resetAt(i, 2));
end
prm.EPOCH_DT = dtCall;

%% 1. the flight as given
[run, states] = flyThrough(rx, pr, okRx, okPr, reset, prm, 1, [], zeros(n, 1));
band = 1 + (abs(run.sink) >= BAND_EDGES(1)) + (abs(run.sink) >= BAND_EDGES(2));
bands = struct('name', bandNames, 'epochs', 0, 'noiseMedian', NaN, 'noiseMax', NaN, 'ratioMax', NaN, 'flagged', 0);
for b = 1:3
    in = (band == b) & run.valid;
    bands(b).epochs = sum(in);
    if any(in)
        bands(b).noiseMedian = median(run.noise(in));  bands(b).noiseMax = max(run.noise(in));
        bands(b).ratioMax = max(run.ratio(in));  bands(b).flagged = sum(run.change(in));
    end
end

% the largest excess over the gate held for CONFIRM consecutive armed epochs: what B has to cover, as the function reports it
confirm = round(prm.CONFIRM);  heldExcess = NaN;
for k = confirm:n
    if all(run.armed(k - confirm + 1:k)) && all(run.valid(k - confirm + 1:k))
        heldExcess = max([heldExcess, min(run.excess(k - confirm + 1:k))]);
    end
end

%% 2. the allowance by the host's rule
allowance = NaN;
for g = 1:numel(GRID)
    trial = prm;  trial.PRESS_NOMINAL_BIAS = GRID(g);
    r = flyThrough(rx, pr, okRx, okPr, reset, trial, 1, [], zeros(n, 1));
    if ~any(r.change), allowance = GRID(g);  break; end
end

%% 3. the reach with that allowance
probe = struct('kind', {}, 'size', {}, 'band', {}, 'tried', {}, 'caught', {}, 'delayMedian', {});
if doProbe && isfinite(allowance)
    use = prm;  use.PRESS_NOMINAL_BIAS = max(prm.PRESS_NOMINAL_BIAS, allowance);
    [clean, states] = flyThrough(rx, pr, okRx, okPr, reset, use, 1, [], zeros(n, 1));
    kinds = {'jump', 'drag'};  waits = [JUMP_WAIT DRAG_WAIT];
    starts = (tc(1) + probes.every):probes.every:(tc(n) - DRAG_WAIT);
    for kd = 1:2
        sizes = probes.(kinds{kd});
        for is = 1:numel(sizes)
            tried = zeros(1, 3);  caught = zeros(1, 3);  delays = cell(1, 3);
            for ip = 1:numel(starts)
                k0 = find(tc >= starts(ip), 1);
                kEnd = min(n, k0 + round(waits(kd) / dtCall));
                if ~clean.armed(k0) || any(clean.change(max(1, k0 - 20):kEnd)) || any(reset(k0:kEnd)), continue; end
                off = zeros(n, 1);
                if kd == 1, off(k0:kEnd) = sizes(is);
                else, off(k0:kEnd) = sizes(is) * (tc(k0:kEnd) - tc(k0)); end
                r = flyThrough(rx, pr, okRx, okPr, reset, use, k0, states{k0}, off, kEnd);
                b = band(k0);  tried(b) = tried(b) + 1;
                kFlag = find(r.change(k0:kEnd), 1);
                if ~isempty(kFlag)
                    caught(b) = caught(b) + 1;  delays{b}(end + 1) = tc(k0 + kFlag - 1) - tc(k0);
                end
            end
            for b = 1:3
                dm = NaN;
                if ~isempty(delays{b}), dm = median(delays{b}); end
                probe(end + 1) = struct('kind', kinds{kd}, 'size', sizes(is), 'band', b, 'tried', tried(b), ...
                    'caught', caught(b), 'delayMedian', dm); %#ok<AGROW>
            end
        end
    end
end

%% printout
fprintf('altCheckReplay: %d calls every %.2f s over %.0f s; pressure altitude %.0f to %.0f m; sink rate %.1f to %.1f m/s\n', ...
    n, dtCall, tc(n) - tc(1), min(pr(okPr)), max(pr(okPr)), min(run.sink), max(run.sink));
moving = run.valid & (abs(run.sink) >= BAND_EDGES(1));
heightTerm = NaN;
if any(moving), heightTerm = median(run.calib(moving, 2)); end
fprintf('   offset at the end %.1f m; height term while climbing or descending %.1f m per km (median; not observable in level flight); timing term at the end %.3f s; absolute flags on %d calls\n', ...
    run.calib(n, 1), heightTerm, run.calib(n, 3), sum(run.absolute));
fprintf('--- the flight as the function reads it, B = %.1f m ---\n', prm.PRESS_NOMINAL_BIAS);
fprintf('  band                 epochs   scatter median   largest   statistic over its gate, largest   flagged epochs\n');
for b = 1:3
    fprintf('  %-20s %6d   %10.2f m  %7.2f m   %14.2f   %24d\n', bands(b).name, bands(b).epochs, bands(b).noiseMedian, ...
        bands(b).noiseMax, bands(b).ratioMax, bands(b).flagged);
end
fprintf('  largest excess over the gate held for %d epochs: %.1f m (negative: that much under the gate throughout)\n', confirm, heldExcess);
if isfinite(allowance)
    fprintf('--- the allowance this flight needs for no flag: B = %.1f m; one flight only, take the largest over several, with margin ---\n', allowance);
else
    fprintf('--- no allowance up to %.0f m keeps this flight silent: look at where it flags before using the function ---\n', GRID(end));
end
if ~isempty(probe)
    fprintf('--- the reach with B = %.1f m: share flagged and median delay, by sink band at the injection ---\n', max(prm.PRESS_NOMINAL_BIAS, allowance));
    fprintf('  injected            %-26s %-26s %-26s\n', bandNames{1}, bandNames{2}, bandNames{3});
    for i = 1:3:numel(probe)
        if strcmp(probe(i).kind, 'jump'), lab = sprintf('jump %5.0f m', probe(i).size);
        else, lab = sprintf('drag %5.1f m/s', probe(i).size); end
        fprintf('  %-18s', lab);
        for b = 0:2
            p = probe(i + b);
            if p.tried == 0, fprintf('  %-25s', 'not tried');
            elseif p.caught == 0, fprintf('  %-25s', sprintf('0 of %d', p.tried));
            else, fprintf('  %-25s', sprintf('%d of %d, after %.1f s', p.caught, p.tried, p.delayMedian)); end
        end
        fprintf('\n');
    end
end

res = struct('t', tc, 'n', n, 'change', run.change, 'absolute', run.absolute, 'armed', run.armed, 'ratio', run.ratio, ...
    'excess', run.excess, 'heldExcess', heldExcess, ...
    'noise', run.noise, 'innovation', run.innovation, 'sigma', run.sigma, 'calib', run.calib, 'sink', run.sink, ...
    'bands', bands, 'heightTerm', heightTerm, 'allowance', allowance, 'flaggedAtGiven', sum(run.change), 'probe', probe);
end

function [r, states] = flyThrough(rx, pr, okRx, okPr, reset, prm, kStart, state0, offset, kStop)
% the function over the calls from kStart (from the state given, or afresh), the offset added to the receiver's altitude
n = numel(rx);
if nargin < 10, kStop = n; end
r = struct('change', false(n, 1), 'absolute', false(n, 1), 'armed', false(n, 1), 'valid', false(n, 1), 'ratio', zeros(n, 1), 'excess', zeros(n, 1), ...
    'noise', zeros(n, 1), 'innovation', zeros(n, 1), 'sigma', zeros(n, 1), 'calib', zeros(n, 3), 'sink', zeros(n, 1));
states = cell(n, 1);
if isempty(state0), state = STRUCT_SPF.altCheckState; else, state = state0; end
for k = kStart:kStop
    if nargout > 1, states{k} = state; end                   % the state BEFORE call k
    [state, x] = SPF_altCheck(state, pr(k), okPr(k), rx(k) + offset(k), okRx(k), reset(k), prm);
    r.change(k) = x.changeSuspected;  r.absolute(k) = x.absSuspected;  r.armed(k) = x.armed;  r.valid(k) = x.valid;
    r.ratio(k) = x.ratio;  r.excess(k) = x.excess;  r.noise(k) = x.noiseSigma;  r.innovation(k) = x.innovation;  r.sigma(k) = x.sigma;
    r.calib(k, :) = x.calib';  r.sink(k) = state.sink;
end
end
