%******************************************************************************************
% DESCRIPTION:
% Define all global constants specifically used for WSM1 project.
%
% ASSUMPTIONS AND LIMITATIONS:
% - MAX_ANCHOR_AGE:
% Max anchor age at latch; drift budget @ 10 m alert limit (harness Phi/Q,
% 02/09/2026); older anchor -> fallback refused + anchorMissing.
% NOTE: the anchor is refreshed on every alarm-free clean close, so at a
% latch it is normally 1 epoch old; this guard only bites for the startup
% anchor (initial state) before the first clean close. The coasting budget
% (Implementation Guide rule 4) is the hold limit COAST_BUDGET_EPOCHS below.
% - ARM_EPOCHS / ARM_PL_MAX (warm-up):
% After a (re)initialisation the host filter is not converged (initial P,
% few rows, interval matrices just reset) and its increments do not match
% any coast model: the first windows would alarm at once. The monitors
% therefore arm only after ARM_EPOCHS NOMINAL epochs with at least
% REVAL_MIN_MEAS rows and a protection level below ARM_PL_MAX. A protection
% level above the limit restarts the count; a row dropout with the level
% still inside only pauses it (so an outage, whose PL grows past the limit,
% restarts the count, a few-epoch dropout does not). Until armed no latch
% is possible and the anchor follows the current solution. The monitors
% run in shadow meanwhile (windows open and close as in NOMINAL, the
% margins are logged, the alarm flags stay down) and a shadow alarm
% restarts the count, so the gate arms only after ARM_EPOCHS epochs on
% which it would not have alarmed: a transient the host's covariance does
% not admit (a heading still converging, a constellation joining the
% solution) delays the arming instead of latching right after it.
% A protection level above ARM_PL_MAX on an armed NOMINAL epoch returns
% the monitors to shadow, the count from zero (a long gap: the INS-only
% solution has grown past what the monitors can certify, and the GNSS met
% at the reacquisition cannot be judged against it; measured on the long
% vehicle run, a 350 m jump after a 450 s gap read 14 sigma, latched, and
% the coast to hold was the drifted INS). A re-initialisation does the
% same. info.armed reports the state. The host runs ARM_EPOCHS = 120 (60 s): its
% bias convergence after a protective reset takes that long; 10 is the
% value the simulation references were built with.
% - Hold limit and the host's reset (Implementation Guide rule 4, on time):
% While the gate is armed the host must NOT apply its protective reset
% (info.resetInhibit): an armed gate judges every GNSS-vs-INS discrepancy
% itself, it alarms and holds or there is none to act on. The flag is a
% state, not the event of one epoch, so its value from the call before is
% as good as this call's: a host whose fast side meets a jump of the
% receiver before the 2 Hz call has run on it, or whose row screen keeps
% the jumping rows from the gate for some seconds, finds the reset
% inhibited all the same. The reset belongs to a gate that cannot judge:
% the warm-up, the shadow after a long gap (above ARM_PL_MAX), and a hold
% past its limit. Not covered: a spoof met in the warm-up or right after a
% long gap goes through the reset, as it did.
% COAST_BUDGET_EPOCHS bounds how long a hold can inhibit. It is the hold limit:
% after that many COAST + PROBATION epochs info.coastBudgetExceeded is
% raised and the host may reset (integrity not assured across that
% reset), and the gate's own re-admission runs as the paper's recovery:
% the re-validation and the probation's windows on the coast's own
% covariance instead of the bound, the CPI against the coast no longer a
% condition, so the GNSS is admitted as an error within the PL through
% the normal dwell and probation, the hand-back carrying
% info.handbackUncertified (integrity not assured across it). An offset
% outside the coast's own covariance stays refused past the limit.
% The limit alone raises the flag. The guide's budget on the coast's own
% protection level, K_MISSED_DETECTION * sigma_C (P_C propagated with Phi,
% Q, never updated) against ARM_PL_MAX, was part of the flag and was taken
% out. It needs a sigma_C that tracks the true INS drift, and on the
% vehicle, with run-wide floors, it was passed 30 to 50 s into a hold
% against a few metres of real drift: a reset freed that early lands the
% nav on the receiver's solution, which a real attack has moved, and as a
% trigger of the re-admission it would have ended a hold at 50 s and
% handed the nav to the spoofer. Before the limit a step spoof is held on
% the bound for its whole duration and the clean GNSS at its end
% re-validated through the bound, for as long as the coast's real drift
% stays within the bound's reach (about 150 s on the vehicle). The limit
% bounds the one hold nothing else can end: measured on the vehicle, a
% followed 0.3 m/s drag whose 30 m step back latched left the clean GNSS
% refused for the rest of the run, the nav INS-only and 1.5 km off after
% 15 minutes; with the limit the loss is the INS drift over its length. It
% is set long (600 s) so that it never cuts a spoof the bound would still
% hold; the host sets it from the longest hold it accepts. The coast's
% sigma is in nav.sigmaPosition for a host that wants the level.
% - COAST_SIGMA_MAX (metres, per monitored position axis):
% The re-validation compares the GNSS rows with the coast through
% H P_C H' + R and the probation compares the trial's move with the coast
% through sigma_SS, so both loosen as the coast covariance P_C grows: once
% k sigma_C covers a spoof offset the paper's recovery admits the GNSS as
% an error within the protection level. Measured on the vehicle data, a
% 30 m step on every constellation was re-admitted 57 s after the latch
% with the coast sigma at 6 m, the nav then following the spoof. The gate
% therefore bounds the coast covariance the re-admission tests may use:
% STRUCT_SPF.boundCoastCov scales P_C by congruence so that no sigma of
% the COAST_BOUND_STATES exceeds COAST_SIGMA_MAX. The clock bias is among
% them: every range row carries it, so an offset common to all rows (a
% clock spoof, and most of a vertical one, since every satellite is above
% the horizon) is absorbed by a clock variance that grows freely through
% the coast (measured on a 20 m D step: the chi-square passed on 60 % of
% the coast epochs and the coast CPI fell from 6 to 2 over 100 s with the
% position bounded alone). With 3 m and 5 m range rows the
% re-validation refuses any offset above about 24 m for as long as it
% lasts and still re-admits clean GNSS after a real coast whose drift stays
% below that (two to three minutes on the vehicle INS); beyond it the gate
% stays in COAST until the hold limit. The nav's own sigma keeps using the
% unbounded P_C.
% - RETURN_BANK, RETURN_RESTART, RETURN_WANDER, RETURN_RADIUS (the return path):
% The end of a followed spoof and the onset of a step spoof are the same
% innovations: "the GNSS is 30 m from the nav". The paper re-admits both
% once the coast covariance covers the offset; the bound refuses both for
% as long as the offset lasts, which strands a nav that had followed a
% slow spoof (measured: a 0.3 m/s ramp followed for 100 s, 30 m; at the
% step back the gate latched on the clean GNSS and coasted to the end of
% the run, the coast moving at the ramp's own velocity, 57 m by then).
% The inertial sensors tell the two apart: in a followed spoof the nav
% has wandered from where the INS alone would have carried it over the
% last minutes, and the returning GNSS lands on that INS coast within its
% drift; a spoof onset lands away from both the nav and the INS coast,
% and the nav had not wandered. So the gate keeps RETURN_BANK long coasts
% beside the anchor (host solution minus an INS-only coast, propagated as
% the anchor is, restarted in turn every RETURN_RESTART epochs so that
% the oldest always spans 80 to 120 s), and at a latch, and on every
% COAST epoch (the clean GNSS reaches the gate only once the host's
% spike filter has released its rows), reads the position the rows ask
% for against the oldest long coast: a return when the nav before the
% event (the anchor at a latch, the coasting nav in COAST) had wandered
% from it horizontally by more than the yardstick and the GNSS lands
% within the yardstick of it. The yardstick is that coast's own
% horizontal protection level at its age, K_MISSED_DETECTION * sigma_long
% + B with sigma_long from the long coast's covariance (what its drift can
% be, as the gate's Q states it), and never below RETURN_WANDER /
% RETURN_RADIUS, which sit below the smallest step the gate latches on
% (about 20 m) so that no onset qualifies through them. On a return the
% nav is corrected back to the long coast, velocity included, and the
% coast's uncertainty becomes that coast's own (the bound's floor,
% STRUCT_SPF.boundCoastCov), so the clean GNSS re-validates and the
% hand-back follows in about 15 s; the first probation window keeps the
% short bound, so a trial that jumps more than about 20 m is still vetoed.
% Otherwise nothing changes. Fixed radii alone were not enough: sized
% above a two-minute INS drift of 7 to 11 m, they met a vehicle whose long
% coast drifted 15 m in 100 s, where a 20 m onset landed 15 m from that
% coast while the nav had wandered 15 m from it, read as a return,
% loosened the re-validation to the long coast's own uncertainty and
% handed the nav to the spoofer. With the yardstick the return path
% reaches only followed spoofs larger than the INS's own drift uncertainty
% at that age (its reach is the IMU's grade through sigma_long; a smaller
% followed spoof that ends with a latch is held on the clean GNSS until the
% hold limit), and the door lets a spoofer in only within the yardstick
% of the long coast, after a drag of at least the yardstick the spoofer
% could make anyway. Vertical returns are not read (the GLONASS
% clock-height pattern reads 7 to 11 m on single epochs in D).
% - COAST_Q_DATASHEET, IMU_*, COAST_*_STATES, COAST_Q_INTERVAL (the gate's own Q):
% An INS-only coast drifts by the sensor; the host's Q is a filter tuning,
% inflated to keep the filter responsive under the GNSS, and carried into
% a coast it overstated the drift three times in sigma on the vehicle host
% (tools/coastDriftCheck). Every gate threshold is k times the coast sigma,
% so with COAST_Q_DATASHEET the gate propagates its coasts (windows, anchor,
% long coasts, the coast in COAST) with a Q built from the IMU datasheet,
% SPF_coastQ: the velocity from the VRW, the attitude from the ARW, the two
% bias blocks from their in-run stability (a Markov bias read as a walk
% over a coast) and their walk, the position without noise, along the
% host's own accumPhi, and the host's accumQ on every state the IMU does
% not drive. The IMU_* values are the vehicle IMU's datasheet as its Allan
% plots confirmed them; the COAST_*_STATES name the blocks in the state
% layout, the same in the simulation and on the host: gyro biases 10:12,
% accelerometer biases 13:15. The repository value is false (the
% published design, the test references); the host sets true, as with
% ARM_EPOCHS.
% - COAST_SIGMA_FLOOR_STATES / _VALUES (the host's P as the gate reads it):
% The gate starts every coast from the host's P and subtracts it in the
% separation test. A host whose P underestimates its own errors on some
% states (tools/navConsistency: the rows that read below 1 with the mean
% out; on the vehicle host the heading, which nothing observes on a
% straight leg, the tilt and the horizontal velocity in the turns) hands
% the gate coasts that are too sure of themselves. The floors raise those
% diagonals to the sigma the consistency read measured, once per epoch on
% kfMeas.postCov, so that a coast start and the filter covariance the
% separation subtracts carry the same floor: the floor cancels in the
% separation and only its growth through the dynamics remains. The lists
% are empty in the repository; the host fills them from its own read.
% - REVAL_MIN_MEAS:
% Minimum valid rows for a re-validation pass. The host's measurement
% vector always carries the pressure-altitude row, so numMeas >= 1 even in
% a GNSS outage; without this floor ten baro-only epochs in COAST would
% open a probation with no GNSS evidence. qReval is still computed and
% logged whenever numMeas > 0.
% - REVAL_THRESHOLD_TABLE(m) = chi2inv(1 - 1e-3, m), m = 1..60
% (Implementation Guide Sec. 5: one gate per possible row count). The
% table must cover CST_gnssHybrid.MAX_MEASURES; SPF_revalidation clamps the
% index to the table length as a safeguard. Recompute offline if the 1e-3
% allocation changes or MAX_MEASURES exceeds 60.
% - MAX_MEAS is CST_gnssHybrid.MAX_MEASURES (the host's own bound): all
% monitor buffers are sized to it.
% - CPI_NOMINAL_BIAS (nominal bias allowance, metres per NED position state):
% the part of a GNSS-vs-INS discrepancy the host accepts as normal and
% does not want latched on: multipath and reacquisition episodes of a few
% metres that the KF follows while its P does not admit them. The
% solution-separation gate becomes K_FALSE_ALERT * sigma_SS + B, the
% protection level (Eq. 51) grows by B, and the CPI counts only the part
% of the axis innovation beyond B (a deadband of B metres on the
% position-domain innovation). The separation reads its B from
% SS_NOMINAL_BIAS, the CPI and the return path from CPI_NOMINAL_BIAS (the
% return path reads the CPI's own projection, the position the rows ask
% for). A spoofer must move the solution beyond B
% before either test can see it: the host sets B from the largest
% separation a clean run produced, and accepts that detection comes B
% metres later. The repository value is 0 (the design as published, the
% test references); the host sets its own, as with ARM_EPOCHS.
%
% - SS_WINDOW_LENGTH, SS_NOMINAL_BIAS (the solution separation's own window
% and allowance):
% The two monitors are two detectors over one hold. The CPI reads the last
% WINDOW_LENGTH innovations; the solution separation reads how far the nav
% has moved from an INS-only coast, and a drag the filter follows needs
% tens of seconds to separate from one. Nothing ties the two to one
% length, so the pool keeps two banks of windows, opened on the same
% epochs: the CPI's, WINDOW_LENGTH long, whose clean close refreshes the
% anchor, and the separation's, SS_WINDOW_LENGTH long, tested on every
% epoch of its life with K_FALSE_ALERT and SS_NOMINAL_BIAS.
% K_FALSE_ALERT is the article's threshold at the separation's own length,
% norminv(1 - (P_FA_minus / nAxes / SS_WINDOW_LENGTH) / 2): 5.2331 at 10,
% 5.3598 at 20, 5.4836 at 40, 5.6049 at 80, 5.6748 at 120; the two are set
% together. SS_NOMINAL_BIAS is the allowance of the separation gate and of
% its protection level; CPI_NOMINAL_BIAS is the CPI's deadband and the
% return path's. A longer window reaches slower drags only as far as the
% coast sigma lets it: tools/ssReplay reads, on the host's own records,
% the allowance a clean run needs and the slowest drag caught per length,
% before the constant is touched. info.maxProtectionLevel is the largest
% over the separation's windows, so with a longer one it reads the oldest
% window's. The repository values equal WINDOW_LENGTH and CPI_NOMINAL_BIAS
% (the published design, the test references); the host sets its own.
%
% - SS_ANCHOR_OWN (the anchor of a latch by the separation alone):
% At a latch the gate falls back on the anchor, the coast of the CPI's last
% clean close, WINDOW_LENGTH increments back. For a drag the nav follows
% and only a longer separation window sees, that coast opened inside the
% drag: it has inherited the drag's velocity, separates from nothing, and
% a hold that starts on it keeps the drag (tools/ssReplay reads both
% coasts at the first alarm of a spoofed run). With SS_ANCHOR_OWN the gate
% falls back instead on the own coast of the oldest separation window that
% alarms, every state with it, when three things hold. The CPI does not
% alarm on that epoch: with the CPI alarming the event is in the last
% innovations and the coast for it is the anchor, or with
% CPI_ANCHOR_BEFORE, where that alarm crept up, the one from before the
% CPI's window, and at the end of a followed drag the older coasts ride
% the drag. The window opened before
% the anchor's. And it opened in armed NOMINAL, from the arming or the
% hand-back epoch on: a window of the warm-up or of a probation is watched
% but is no anchor. What it costs: the GNSS is then at
% K_FALSE_ALERT * sigma_SS + B or more from the coast the nav is put on,
% and the bounded re-admission refuses it until it comes back. Right for a
% drag; for a false alarm of the separation on an older window it turns a
% blip of some 14 s into a hold to COAST_BUDGET_EPOCHS, so the switch wants
% an allowance SS_NOMINAL_BIAS with margin. The coast's sigma at the latch,
% the floor of the bound, is then that older coast's. info.eventOwnAnchor
% marks such a latch. false in the repository, the published design; with
% SS_WINDOW_LENGTH no longer than WINDOW_LENGTH it has no effect.
%
% - CPI_ANCHOR_BEFORE (the anchor of a latch with the CPI alarming):
% The anchor is the coast of the CPI's last clean close, WINDOW_LENGTH
% increments back. The windows slide by one epoch, so that close shares all
% but one of its innovations with the window that alarms. For a jump it
% started before the jump all the same. For a drag that needs longer than
% a window to alarm it started inside the drag, has inherited a part of the
% drag's velocity and keeps it through the hold (measured on the vehicle:
% a 3 m/s drag latched after 11.4 s, the anchor 6.4 s inside it; the nav
% stood 22 m off when the drag ended, outside the bounded re-admission, and
% the clean GNSS waited for the hold limit). With CPI_ANCHOR_BEFORE the
% gate falls back instead on the coast of the last window that closed
% before the alarming one opened, 2 * WINDOW_LENGTH - 1 increments back,
% where the alarm crept up, and keeps the anchor where it did not. That
% older window shares no innovation with the alarming one: the article's
% own order, a clean batch and then the batch that alarms.
% Crept up: the CPI alarms on an axis its last clean close, the anchor's
% own window, is marked crept on. The mark is set at the close, per axis:
% the position-domain innovation of that axis beyond the allowance
% CPI_NOMINAL_BIAS, on one side, on all the window's epochs but one at most,
% and larger on average over the later half of those epochs than over the
% earlier half. A drag on its way to the alarm reads so. A jump of the
% reading that the filter then follows falls from its first epoch on, and
% clean data has those (measured on the vehicle with the replay of the
% reading, tools/cpiReplay: the set of range rows changing moves the
% reading beyond its allowance within one epoch, and it falls back over
% the ten to twenty epochs after, or changes side from epoch to epoch; of
% sixteen such spells none held a window beyond the allowance and read
% larger late than early). All but one and not all, for the one epoch a
% drag's reading may miss. The two halves and not the two end epochs: one
% small reading ahead of a jump would make the ends read as growth. The
% older coast is the right one for the drag alone. For a jump both coasts
% start before it, and the older one lacks the filter's last corrections:
% what they are worth grows through the hold (measured on a step: 5 to
% 8 m at the end of a 100 s hold), so every latch by the CPI sent to the
% older coast, as the switch first did, costs the steps what it spares
% the drags.
% The coast is the separation bank's window of that age, so the switch
% needs SS_WINDOW_LENGTH of at least 2 * WINDOW_LENGTH and has no effect
% below; and the window must have opened in armed NOMINAL, from the arming
% or the hand-back epoch on, else the anchor serves as before. A return,
% and a latch by the separation alone with SS_ANCHOR_OWN, keep their own
% coasts.
% What it does not do. A drag whose reading is inside the allowance, or on
% the other side, on two or more of the window's epochs, or has levelled
% before the alarm, reads as a jump and keeps the anchor, as without the
% switch. A drag that takes longer than 2 * WINDOW_LENGTH - 1 increments
% to alarm starts the older coast inside it as well. At the step back of a
% drag the nav followed to its end both coasts ride the drag
% (docs/HOST_DECISIONS.md section 20). A jump on the epoch after a clean
% close that is marked goes to the older coast as a drag does. And with a
% zero allowance every epoch counts on its side, so the mark is left to
% the noise: white noise marks about one clean close in a hundred per
% axis.
% info.eventAnchorBefore marks such a latch. info.anchorCrept is the mark
% the anchor carries. info.cpiCreepCount, cpiCreepEarly and cpiCreepLate
% are the read of the window closed on that epoch: the read behind the
% mark of a latch is the one of the epoch before it, where the anchor was
% refreshed. false in the repository, the published design.
%
% - CPI_CLOCK_STATES / CPI_CLOCK_SIGMA (the monitors' S carries the gate's
% covariance): S = H P H' + R comes from the host with its own P. The gate
% reads that P floored (COAST_SIGMA_FLOOR_*) and adds the same increase to
% the S its monitors read, S + H dP H' (SPF_floorInnovCov), and on the
% receiver clock bias states it carries CPI_CLOCK_SIGMA. A shift common to
% every range is a clock, by definition; with the clock held at the host's
% P after minutes of aiding the CPI projection reads it as position
% (measured: a 16 m common-mode excursion of two epochs read as 26 m on D
% and latched, while with the clocks free the rows put the shift at 1.4 m).
% The share of a common mode the projection gives the clock is sigma^2 over
% sigma^2 + R / n, so above ten times sqrt(R_range / REVAL_MIN_MEAS), 25 m
% with 5 m rows and four of them, the reading is the free-clock one and the
% value is immaterial. The repository leaves both off (the references); the
% host lists its clock bias states and 30 m. The re-validation keeps the
% bounded clock (COAST_BOUND_STATES): a vertical spoof is mostly a common
% mode and must not be re-admitted; the CPI against the coast reads the
% clock free like the CPI in NOMINAL (docs/HOST_DECISIONS.md section 14).
%
% REQUIREMENT TRACEABILITY:
%
%******************************************************************************************
%#codegen
classdef CST_spfParam
    properties (Constant = true)

        %------------------------------------------------------------------
        % Kujur Configuration
        %------------------------------------------------------------------
        WINDOW_LENGTH = uint8(10);                        % N (epochs): the CPI's window
        CPI_THRESHOLD = 45.639677645740022;               % T_N  (Eq. 35)
        SS_WINDOW_LENGTH = uint8(10);                     % epochs: the solution separation's own window (see header)
        K_FALSE_ALERT = 5.233126417847868;                % SS gate, at SS_WINDOW_LENGTH
        K_MISSED_DETECTION = 4.753424308817088;           % PL term
        MONITORED_AXES = [1 2 3];                         % NED position state indices
        CPI_NOMINAL_BIAS = [0.0 0.0 0.0];                 % m per NED position state: tolerated nominal
                                                          % GNSS excursion as the CPI reads it, its deadband,
                                                          % and the return path's (0 = the published design;
                                                          % the host sets its own, see header)
        SS_NOMINAL_BIAS = [0.0 0.0 0.0];                  % m per NED position state: the same allowance as the solution
                                                          % separation reads it, its gate and its protection level
        SS_ANCHOR_OWN = false;                            % a latch by the separation alone, on a window opened in armed NOMINAL
                                                          % before the anchor's, falls back on that window's own coast (see header)
        CPI_ANCHOR_BEFORE = false;                        % a latch with the CPI alarming, where its alarm crept up, falls back on
                                                          % the coast that started before the alarming window, 2 * WINDOW_LENGTH - 1
                                                          % increments back, instead of the anchor, WINDOW_LENGTH back (see header)
        COAST_BUDGET_EPOCHS = uint32(1200);               % the hold limit: past 600 s of COAST + PROBATION the gate
                                                          % re-admits on the coast's own covariance, flagged, and
                                                          % coastBudgetExceeded is raised: the host may reset
        REVAL_THRESHOLD = 39.252354790768472;     % chi-square gate, m = 16 (kept for reference)
        REVAL_THRESHOLD_TABLE = [ ...                 % chi2inv(1 - 1e-3, m), m = 1..60 (>= MAX_MEAS)
            10.82756617066, 13.81551055796, 16.26623619624, 18.46682695290, ...
            20.51500565243, 22.45774448483, 24.32188634786, 26.12448155838, ...
            27.87716487126, 29.58829844507, 31.26413362024, 32.90949040736, ...
            34.52817897487, 36.12327368040, 37.69729821835, 39.25235479077, ...
            40.79021670690, 42.31239633168, 43.82019596452, 45.31474661813, ...
            46.79703804156, 48.26794229084, 49.72823246643, 51.17859777738, ...
            52.61965577617, 54.05196238858, 55.47602020575, 56.89228539335, ...
            58.30117348979, 59.70306430443, 61.09830608106, 62.48721905709, ...
            63.87009852234, 65.24721746094, 66.61882884370, 67.98516762602, ...
            69.34645249624, 70.70288741151, 72.05466295199, 73.40195751899, ...
            74.74493839842, 76.08376270770, 77.41857824131, 78.74952422804, ...
            80.07673201082, 81.40032565871, 82.72042251912, 84.03713371722, ...
            85.35056460859, 86.66081519040, 87.96798047563, 89.27215083430, ...
            90.57341230530, 91.87184688166, 93.16753277223, 94.46054464188, ...
            95.75095383249, 97.03882856651, 98.32423413474, 99.60723306985];
        REVAL_DWELL_REQUIRED = uint8(10);         % passes -> probation
        REVAL_MIN_MEAS = uint8(4);                % rows needed for a re-validation PASS (3-D fix + clock;
                                                  % a pressure-only or single-satellite epoch cannot certify)
        ARM_EPOCHS = uint8(10);                   % consecutive qualifying NOMINAL epochs before the monitors arm
        ARM_PL_MAX = 100.0;                       % m; qualifying epoch: numMeas >= REVAL_MIN_MEAS and
                                                  % K_MISSED_DETECTION * sigma_pos(P+) < ARM_PL_MAX
        PROBATION_LENGTH = uint8(18);             % quiet epochs -> commit
        COAST_SIGMA_MAX = 3.0;                    % m: the coast sigma the re-admission tests (re-validation,
                                                  % first probation window) may use at most, per bounded state
        COAST_BOUND_STATES = [1 2 3 16];          % the states bounded: the NED position and the receiver
                                                  % clock bias (host indices, like MONITORED_AXES; a multi-system
                                                  % host lists one clock bias per constellation, e.g. [1 2 3 16 18 21])
        RETURN_BANK = uint8(3);                   % long coasts kept beside the anchor, restarted in turn
        RETURN_RESTART = uint32(80);              % epochs between restarts: the oldest long coast spans
                                                  % RETURN_RESTART * (RETURN_BANK - 1) to RETURN_RESTART * RETURN_BANK
                                                  % epochs, 80 to 120 s here
        RETURN_WANDER = 15.0;                     % m: the floor of the wander a return needs (horizontal, the nav from
                                                  % the long coast); the test uses the larger of this and the yardstick
        RETURN_RADIUS = 15.0;                     % m: the floor of the landing radius (horizontal, the GNSS from the long
                                                  % coast), likewise; the yardstick is K_MISSED_DETECTION * sigma_long + B
        MAX_ANCHOR_AGE = uint32(234);             % epochs, 0.5 s each
        COAST_Q_DATASHEET = false;                % the gate's coasts on the IMU datasheet Q (SPF_coastQ); false: the host's accumQ
        IMU_ARW = 0.05;                           % deg/sqrt(h)   angle random walk
        IMU_VRW = 0.0147;                         % m/s/sqrt(h)   velocity random walk (0.0015 g s/sqrt(h))
        IMU_GYRO_BIAS_SIGMA = 0.03;               % deg/h         in-run bias wander, the Allan floor
        IMU_ACC_BIAS_SIGMA = 4.0;                 % micro-g       in-run bias wander
        IMU_BIAS_TAU = 300.0;                     % s             its correlation time
        IMU_GYRO_WALK = 0.016;                    % deg/h per sqrt(h)   bias random walk
        IMU_ACC_WALK = 10.0;                      % micro-g per sqrt(h)
        COAST_POS_STATES = [1 2 3];               % the blocks in the host's state layout (here the simulation's)
        COAST_VEL_STATES = [4 5 6];
        COAST_ATT_STATES = [7 8 9];
        COAST_GYRO_BIAS_STATES = [10 11 12];      % gyro biases first, as the host orders them
        COAST_ACC_BIAS_STATES = [13 14 15];
        COAST_Q_INTERVAL = 0.5;                   % s: the interval when accumPhi carries no position-from-velocity entry
        COAST_SIGMA_FLOOR_STATES = zeros(1, 0);   % the host's P floored on these states (none here)
        COAST_SIGMA_FLOOR_VALUES = zeros(1, 0);   % at these sigmas, in the states' units
        CPI_CLOCK_STATES = zeros(1, 0);           % the receiver clock bias states the monitors' S carries free (none here;
                                                  % the host lists one per constellation, e.g. [16 18 21]; the drifts are the
                                                  % rate rows' and stay out)
        CPI_CLOCK_SIGMA = 0.0;                    % m: the clock sigma carried into the monitors' S (SPF_floorInnovCov); 0 off.
                                                  % Above ten times sqrt(R_range / REVAL_MIN_MEAS), 25 m with 5 m rows and
                                                  % four of them, the projection is the free-clock one and the value is immaterial
        MAX_MEAS = CST_gnssHybrid.MAX_MEASURES;   % max measurement rows per epoch (host class, uint8(51))


    end
end
%------------------------------------------------------------------------
