%******************************************************************************************
% DESCRIPTION:
% A coast covariance as the host takes it over at a latch or at a return:
% the gate's sigma floors taken back out. The gate reads the host's P
% through floors (SPF_coastStartCov) and every coast it keeps starts from
% the floored P, so that its thresholds stand on the errors the host's own
% consistency read measured. The floors are the gate's instrument for its
% own tests, not a tuning of the host's filter: handed over with a coast's
% covariance they stood in the host's filter as its own sigmas (measured on
% the vehicle host: after a latch the filter carried the floors on its
% sensor biases for minutes, several times its own sigmas, and its
% estimates were thrown about at the next manoeuvre). So on every floored
% state the variance the floor adds to the host's own, floor^2 - P_host, is
% taken off the coast's variance: what stays is the host's own variance and
% what the coast grew by over its age. The row and the column of the state
% are scaled by congruence (d P d'), which keeps the matrix symmetric
% positive semi-definite and lets the cross terms follow. A state the host
% carries at or above its floor and a state without a floor pass as they
% came, and no variance goes below the host's own of this epoch. With empty
% lists, and for the host's own P at a commit, the covariance passes
% unchanged. The gate's own tests keep reading the coast's covariance as it
% is: no threshold moves.
%
% INPUTS:
%   coastCov     [n x n]  the coast's covariance, as the gate keeps it
%   hostCov      [n x n]  the host's P+ of this epoch, as it came
%   floorStates  [1 x m]  state indices (CST_spfParam.COAST_SIGMA_FLOOR_STATES)
%   floorSigmas  [1 x m]  the floors, in the states' units (sigma, not
%                         variance; CST_spfParam.COAST_SIGMA_FLOOR_VALUES)
%
% OUTPUTS:
%   covOut       [n x n]  the coast's covariance without the floors
%******************************************************************************************
%#codegen
function [covOut] = SPF_unfloorCov(coastCov, hostCov, floorStates, floorSigmas)

numStates = CST_gnssHybrid.NO_STATES;
scale     = ones(numStates, 1);
anyScaled = false;
for k = 1:numel(floorStates)
    idx      = floorStates(k);
    floorVar = floorSigmas(k) * floorSigmas(k);
    coastVar = coastCov(idx, idx);
    hostVar  = hostCov(idx, idx);
    lift     = floorVar - hostVar;              % what the floor adds to the host's own variance
    if (lift > 0.0) && (hostVar >= 0.0) && (coastVar > hostVar)
        targetVar = coastVar - lift;            % the coast's variance without it
        if targetVar < hostVar
            targetVar = hostVar;                % never below the host's own
        end % ELSE: what the coast grew by keeps it above the host's own
        scale(idx) = sqrt(targetVar / coastVar);
        anyScaled  = true;
    end % ELSE: the host carries the state at or above its floor, or the coast is no wider than the host's P: as it came
end
covOut = coastCov;
if anyScaled
    for rowIdx = 1:numStates                    % element loops: deterministic, no temporaries for Coder
        for colIdx = 1:numStates
            covOut(rowIdx, colIdx) = scale(rowIdx) * scale(colIdx) * coastCov(rowIdx, colIdx);
        end
    end
end % ELSE: nothing to take out: the covariance as it came
end
