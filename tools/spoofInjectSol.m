function [geoPos, velNed] = spoofInjectSol(geoPos, velNed, inj)
%SPOOFINJECTSOL  The scenario's offsets put into the receiver's own position and velocity solution.
%   [geoPos, velNed] = spoofInjectSol(geoPos, velNed, inj)
%   geoPos [lat lon h] (rad rad m) and velNed [vN vE vD] (m/s) of the receiver's solution, row or column; inj the struct
%   of spoofScenario(t, scn): dPosNed (m), dVelNed (m/s).
%   A receiver computes its position and velocity from the signals it tracks, so in a real attack its own solution sits
%   at the spoofed position. spoofInject puts a spoof into the ranges and range rates the host forms from a recording;
%   the receiver's solution in that recording was computed on the real signals and stays truthful. This puts the same
%   offset into it, so whatever the host does with the receiver's solution (an altitude cross-check, a reset on a gap
%   between the nav and the receiver, an alignment) sees what it would see in a real attack. Call it once per epoch on
%   the receiver's solution with the inj of that epoch, beside spoofInject.
%   The position offset is applied as spoofInject applies it: in the NED frame at the receiver's position, through
%   ECEF, with no linearisation, so the solution is the position the injected ranges describe. The velocity offset is
%   added in NED; the frame at the spoofed position differs from the one at the true position by the offset over the
%   earth's radius, a part in a thousand at 6 km. The clock offsets of a scenario do not move a position solution and
%   are not used. MATLAB desktop tool, not codegen. Runs under Octave.
A_WGS84  = 6378137.0;
E2_WGS84 = 6.69437999014e-3;
dPos = double(inj.dPosNed(:));
dVel = double(inj.dVelNed(:));
if any(dPos ~= 0)
    lat = geoPos(1);  lon = geoPos(2);  hgt = geoPos(3);
    sLat = sin(lat);  cLat = cos(lat);  sLon = sin(lon);  cLon = cos(lon);
    rn = A_WGS84 / sqrt(1 - E2_WGS84 * sLat^2);
    pos = [(rn + hgt) * cLat * cLon; (rn + hgt) * cLat * sLon; (rn * (1 - E2_WGS84) + hgt) * sLat];
    nedRows = [-sLat * cLon, -sLat * sLon, cLat; -sLon, cLon, 0; -cLat * cLon, -cLat * sLon, -sLat];   % N, E, D in ECEF
    pos = pos + nedRows' * dPos;
    % back to latitude, longitude and height
    lonNew = atan2(pos(2), pos(1));
    rad = hypot(pos(1), pos(2));
    latNew = atan2(pos(3), rad * (1 - E2_WGS84));
    hgtNew = 0;
    for it = 1:8
        rn = A_WGS84 / sqrt(1 - E2_WGS84 * sin(latNew)^2);
        hgtNew = rad / cos(latNew) - rn;
        latNew = atan2(pos(3), rad * (1 - E2_WGS84 * rn / (rn + hgtNew)));
    end
    rn = A_WGS84 / sqrt(1 - E2_WGS84 * sin(latNew)^2);
    hgtNew = rad / cos(latNew) - rn;
    geoPos(1) = latNew;  geoPos(2) = lonNew;  geoPos(3) = hgtNew;
end
for i = 1:3
    velNed(i) = velNed(i) + dVel(i);
end
end
