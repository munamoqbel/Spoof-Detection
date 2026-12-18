%***************************************************************************
% DESCRIPTION:
% Constants of the spoofing-detection gate: the window length and the
% three thresholds of the paper's design, the nominal bias allowance,
% the re-validation and probation rules of the recovery, the warm-up
% and the hold limit. The values are the published design; the host
% owns ARM_EPOCHS and the two allowances, CPI_NOMINAL_BIAS and
% SS_NOMINAL_BIAS. The rationale of each constant is in
% the reference copy in the repository root.
%
% INPUTS:
%   none (constant properties)
%
% OUTPUTS:
%   none
%
% ASSUMPTIONS AND LIMITATIONS:
% - WINDOW_LENGTH, CPI_THRESHOLD, K_FALSE_ALERT and K_MISSED_DETECTION
%   belong together: a new window or a new allocation needs the offline
%   design (tools/designConstants, solve_N_min) for all four.
% - SS_WINDOW_LENGTH is the solution separation's own window, in its own
%   bank of the pool; K_FALSE_ALERT belongs to it,
%   norminv(1 - (P_FA_minus / nAxes / SS_WINDOW_LENGTH) / 2), and
%   SS_NOMINAL_BIAS is its allowance. The values here equal WINDOW_LENGTH
%   and CPI_NOMINAL_BIAS, the design as published; the host sets its own
%   from tools/ssReplay on its records.
% - SS_ANCHOR_OWN true: a latch by the separation alone, on a window
%   that opened in armed NOMINAL before the anchor's, falls back on that
%   window's own coast instead of the anchor. It makes a latch on a
%   followed drag hold, and a false separation alarm on an older window
%   a hold to COAST_BUDGET_EPOCHS: the reference copy has both sides.
%   false here, and without effect while the two lengths are equal.
% - CPI_ANCHOR_BEFORE true: a latch with the CPI alarming, where its
%   alarm crept up, falls back on the coast that started before the
%   alarming window, 2 * WINDOW_LENGTH - 1 increments back, instead of
%   the anchor, WINDOW_LENGTH back: a drag that takes longer than a
%   window to alarm has already moved the anchor. Crept up: the CPI
%   alarms on an axis whose reading, in the anchor's own window, was
%   beyond CPI_NOMINAL_BIAS on one side on all its epochs but one at most
%   and larger over the later half of them than over the earlier half.
%   A jump keeps the anchor, the better coast for it. It needs
%   SS_WINDOW_LENGTH of at least 2 * WINDOW_LENGTH: the coast is the
%   separation bank's. false here, the design as published.
% - REVAL_THRESHOLD_TABLE must cover CST_gnssHybrid.MAX_MEASURES rows;
%   SPF_revalidation clamps the index to the table length.
% - CPI_NOMINAL_BIAS 0 is the design as published; the host sets per NED
%   axis the GNSS excursion it tolerates, and detection comes that much
%   later.
% - ARM_EPOCHS 10 is the value of the simulation references; the host
%   runs 120, the 60 s its biases take to converge after a reset.
%
% REQUIREMENT TRACEABILITY:
% Paper (Kujur 2024): N and T_N in Eq. 33 and 35; k_FA and k_MD in the
% SS gate and the protection level Eq. 51. Implementation Guide: Sec. 5,
% one chi-square gate per row count (REVAL_THRESHOLD_TABLE); rule 4,
% the coast budget, kept as the hold limit COAST_BUDGET_EPOCHS: the limit
% alone raises coastBudgetExceeded, the coast's protection level frees
% nothing.
%***************************************************************************
%#codegen
classdef CST_spfParam
    properties (Constant = true)

        WINDOW_LENGTH = uint8(10);                        % N, epochs (Eq. 33): the CPI's window
        CPI_THRESHOLD = 45.639677645740022;               % T_N (Eq. 35)
        SS_WINDOW_LENGTH = uint8(10);                     % epochs: the solution separation's own window
        K_FALSE_ALERT = 5.233126417847868;                % k_FA, SS gate (Eq. 51), at SS_WINDOW_LENGTH
        K_MISSED_DETECTION = 4.753424308817088;           % k_MD, PL term (Eq. 51)
        MONITORED_AXES = [1 2 3];                         % NED position state indices
        CPI_NOMINAL_BIAS = [0.0 0.0 0.0];                 % B per NED axis (m): the CPI's deadband and the return path's
        SS_NOMINAL_BIAS = [0.0 0.0 0.0];                  % B per NED axis (m) of the solution separation: SS gate + B, PL + B
        SS_ANCHOR_OWN = false;                            % a latch by the separation alone falls back on the alarming window's own coast
        CPI_ANCHOR_BEFORE = false;                        % a latch with the CPI alarming, its alarm crept up, falls back on the coast from before its alarming window
        COAST_BUDGET_EPOCHS = uint32(1200);               % the hold limit: the gate re-admits past it, flagged, and raises coastBudgetExceeded
        REVAL_THRESHOLD = 39.252354790768472;             % chi-square gate, m = 16 (reference only)
        REVAL_THRESHOLD_TABLE = [ ...                     % chi2inv(1 - 1e-3, m), m = 1..60 (Guide Sec. 5)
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
        REVAL_DWELL_REQUIRED = uint8(10);                 % consecutive passes -> PROBATION
        REVAL_MIN_MEAS = uint8(4);                        % rows for a pass: a 3-D fix and the clock
        ARM_EPOCHS = uint8(10);                           % qualifying epochs before the monitors arm (host: 120)
        ARM_PL_MAX = 100.0;                               % m: qualifying when K_MISSED_DETECTION * sigma_pos < it
        PROBATION_LENGTH = uint8(18);                     % quiet epochs -> hand-back
        COAST_SIGMA_MAX = 3.0;                            % m: the coast sigma the re-admission tests may use at most, per bounded state
        COAST_BOUND_STATES = [1 2 3 16];                  % the states bounded: the NED position and the receiver clock bias
        RETURN_BANK = uint8(3);                           % long coasts kept beside the anchor, restarted in turn
        RETURN_RESTART = uint32(80);                      % epochs between restarts: the oldest spans 160 to 240 epochs
        RETURN_WANDER = 15.0;                             % m: floors of the return check's two radii: the nav's wander from
        RETURN_RADIUS = 15.0;                             % the long coast, and the GNSS landing from it; each test uses the
                                                          % larger of its floor and the yardstick, K_MISSED_DETECTION * the
                                                          % long coast's horizontal sigma + B (its own PL at its age)
        MAX_ANCHOR_AGE = uint32(234);                     % epochs: an older anchor is refused at a latch
        COAST_Q_DATASHEET = false;                        % the gate's coasts on the IMU datasheet Q (SPF_coastQ); false: the host's accumQ
        IMU_ARW = 0.05;                                   % deg/sqrt(h)
        IMU_VRW = 0.0147;                                 % m/s/sqrt(h)
        IMU_GYRO_BIAS_SIGMA = 0.03;                       % deg/h, in-run
        IMU_ACC_BIAS_SIGMA = 4.0;                         % micro-g, in-run
        IMU_BIAS_TAU = 300.0;                             % s
        IMU_GYRO_WALK = 0.016;                            % deg/h per sqrt(h)
        IMU_ACC_WALK = 10.0;                              % micro-g per sqrt(h)
        COAST_POS_STATES = [1 2 3];                       % the blocks in the host's state layout
        COAST_VEL_STATES = [4 5 6];
        COAST_ATT_STATES = [7 8 9];
        COAST_GYRO_BIAS_STATES = [10 11 12];              % gyro biases first
        COAST_ACC_BIAS_STATES = [13 14 15];
        COAST_Q_INTERVAL = 0.5;                           % s, when accumPhi carries no position-from-velocity entry
        COAST_SIGMA_FLOOR_STATES = zeros(1, 0);           % the host's P floored on these states
        COAST_SIGMA_FLOOR_VALUES = zeros(1, 0);           % at these sigmas
        CPI_CLOCK_STATES = zeros(1, 0);                   % the receiver clock bias states the monitors' S carries free (host: one per constellation, e.g. [16 18 21])
        CPI_CLOCK_SIGMA = 0.0;                            % m, the clock sigma carried into the monitors' S (SPF_floorInnovCov); 0 off
        MAX_MEAS = CST_gnssHybrid.MAX_MEASURES;           % rows per epoch, the host's bound

    end
end
%------------------------------------------------------------------------
