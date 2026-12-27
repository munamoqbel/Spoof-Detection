function runAllTests()
%RUNALLTESTS  Pre-integration check: run every test in the recommended
%             order and summarise. Replaces the old test_all.m.
%
%   1. tests/test_monitors          engine math (unit + Monte-Carlo)
%   2. tests/test_variable_numMeas  varying satellite count, both kfMeas builders
%   3. tests/test_shadow_mode       guide Step 5: shadow mode, then attack
%   4. tests/test_feedback_split    host setKF split (GAIN) + drain in COAST; a host that feeds nothing in the hold; the drain for a fixed number of epochs
%   5. tests/test_error_handlers    unusable covariances, numMeas clamp, NaN input, anchor stamp
%   6. tests/test_matrixInv         contract of the host's SVD inverse (padding, accuracy, flags)
%   7. run_scheduler_test           100 Hz + 2 Hz architecture (T1-T6)
%   8. tests/test_designConstants   offline monitor design from recorded spfMeas (tools/designConstants)
%   9. tests/test_pairingCheck      pairingCheck on the host's per-epoch range log (tools/pairingLogUnpack)
%  10. tests/test_covPropCheck     cross terms of the host's P+ from one epoch to the next (tools/covPropCheck)
%  11. tests/test_spoofProfile     onset, end, size and system of a spoof from the spfMeas records (tools/spoofProfile)
%  12. tests/test_spoofInject      the injection of a step, ramp or clock push into the host's slot arrays (tools/spoofInject)
%  13. tests/test_feedbackCheck    the jump of the logged nav solution across each update against the KF increment (tools/feedbackCheck)
%  14. tests/test_gravityCheck     the WGS84 normal gravity at a run's site and the error of a host constant (tools/gravityCheck)
%  15. tests/test_dopplerCheck     what the range-rate rows do in the host update, from the spfMeas records (tools/dopplerCheck)
%  16. tests/test_updateStepCheck  the state increment at each update against the Kalman step the logged P and R imply (tools/updateStepCheck)
%  17. tests/test_rowScreen       the host-side row screen: rows judged against the rows' own fit (SPF_rowScreen)
%  18. tests/test_dopplerEpisodeCheck  the Doppler rows screened against the INS velocity: episodes caught and false flags, emulated offline (tools/dopplerEpisodeCheck)
%  19. tests/test_dopplerScreen  the host-side Doppler episode screen, epoch by epoch, against the offline tool (SPF_dopplerScreen)
%  20. tests/test_ssReplay       the SS test replayed at several window lengths against the gate's own log and SPF_ssMonitor (tools/ssReplay)
%  21. tests/test_altCheck      the host-side altitude cross-check on a synthetic flight with a dive: clean flights, jumps, drags, gaps (SPF_altCheck)
%  22. tests/test_altCheckReplay  the cross-check replayed over a logged flight: the allowance it needs and what it would catch (tools/altCheckReplay)
%  23. tests/test_spoofInjectSol  the scenario's offsets in the receiver's own solution, against the ranges of spoofInject (tools/spoofInjectSol)
%  24. tests/test_ssOwnWindow    the gate with a separation window of its own, 40 and 3 epochs beside a CPI window of 10, on a copy of the
%                                constants in a temporary folder: a drag latched by the longer window, the log against tools/ssReplay
%  25. tests/test_cpiAnchorBefore  the coast a latch with the CPI alarming falls back on with CPI_ANCHOR_BEFORE: the older coast where the
%                                alarm crept up and the anchor where it did not, the arming and the hand-back, the other coasts kept, the
%                                latch against tools/latchReplay
%  26. tests/test_matlabSyntax   every .m file read as text for what Octave accepts and MATLAB refuses: a comment-only or blank line
%                                inside a statement continued with three dots, and the operators and keywords of Octave alone
%
% Each test is run in its own workspace (they may 'clear'); its console
% output is captured and searched for its own PASS marker.

here = fileparts(mfilename('fullpath'));
addpath(here, fullfile(here, 'tests'));

tests = { ...
    'test_monitors',         '=== ALL MONITOR TESTS PASS ===';
    'test_variable_numMeas', '=== test_variable_numMeas PASS ===';
    'test_shadow_mode',      '=== test_shadow_mode PASS ===';
    'test_feedback_split',   '=== test_feedback_split PASS ===';
    'test_error_handlers',   '=== test_error_handlers PASS ===';
    'test_matrixInv',        '=== test_matrixInv PASS ===';
    'run_scheduler_test',    '=== ALL SCHEDULER TESTS PASS ===';
    'test_designConstants',  '=== test_designConstants PASS ===';
    'test_pairingCheck',     '=== test_pairingCheck PASS ===';
    'test_covPropCheck',     '=== test_covPropCheck PASS ===';
    'test_spoofProfile',     '=== test_spoofProfile PASS ===';
    'test_spoofInject',      '=== test_spoofInject PASS ===';
    'test_spoofInjectCheck', '=== test_spoofInjectCheck PASS ===';
    'test_matrixRow',        '=== test_matrixRow PASS ===';
    'test_imuModelCheck',    '=== test_imuModelCheck PASS ===';
    'test_imuModelTerms',    '=== test_imuModelTerms PASS ===';
    'test_coastDriftCheck',  '=== test_coastDriftCheck PASS ===';
    'test_navConsistency',   '=== test_navConsistency PASS ===';
    'test_leverArmCheck',    '=== test_leverArmCheck PASS ===';
    'test_cpiReplay',        '=== test_cpiReplay PASS ===';
    'test_measNoiseCheck',   '=== test_measNoiseCheck PASS ===';
    'test_kfMeasBoth',       '=== test_kfMeasBoth PASS ===';
    'test_coastBound',       '=== test_coastBound PASS ===';
    'test_coastQ',           '=== test_coastQ PASS ===';
    'test_floorInnovCov',    '=== test_floorInnovCov PASS ===';
    'test_unfloorCov',       '=== test_unfloorCov PASS ===';
    'test_shadowArm',        '=== test_shadowArm PASS ===';
    'test_feedbackCheck',    '=== test_feedbackCheck PASS ===';
    'test_gravityCheck',     '=== test_gravityCheck PASS ===';
    'test_dopplerCheck',     '=== test_dopplerCheck PASS ===';
    'test_updateStepCheck',  '=== test_updateStepCheck PASS ===';
    'test_rowScreen',        '=== test_rowScreen PASS ===';
    'test_dopplerEpisodeCheck', '=== test_dopplerEpisodeCheck PASS ===';
    'test_dopplerScreen',    '=== test_dopplerScreen PASS ===';
    'test_ssReplay',         '=== test_ssReplay PASS ===';
    'test_altCheck',         '=== test_altCheck PASS ===';
    'test_altCheckReplay',   '=== test_altCheckReplay PASS ===';
    'test_spoofInjectSol',   '=== test_spoofInjectSol PASS ===';
    'test_ssOwnWindow',      '=== test_ssOwnWindow PASS ===';
    'test_cpiAnchorBefore',  '=== test_cpiAnchorBefore PASS ===';
    'test_matlabSyntax',     '=== test_matlabSyntax PASS ==='};

fprintf('==============================================\n');
fprintf('  Spoof-detection pre-integration tests\n');
fprintf('==============================================\n');
nPass = 0;
for i = 1:size(tests, 1)
    fprintf('%-24s ... ', tests{i, 1});
    [txt, ok] = runOne(tests{i, 1}, tests{i, 2});
    if ok
        fprintf('PASS\n'); nPass = nPass + 1;
    else
        fprintf('FAIL\n%s\n', txt);
    end
end
fprintf('==============================================\n');
fprintf('  %d / %d passed\n', nPass, size(tests, 1));
if nPass == size(tests, 1)
    fprintf('  All tests passed. Wire per docs/HOST_2HZ_WIRING.m.\n');
else
    fprintf('  Fix failures before integrating.\n');
end
fprintf('==============================================\n');
close all
end

function [txt, ok] = runOne(name, marker)
txt = captureRun(name);
ok  = ~isempty(strfind(txt, marker)); %#ok<STREMP>
end

function txt = captureRun(name)
% own workspace: a test script's 'clear' wipes only this function's variables
try
    txt = evalc(name);
catch e
    txt = sprintf('ERROR: %s', e.message);
end
end
