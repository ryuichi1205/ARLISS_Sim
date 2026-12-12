function [cmd, diff] = arliss_navSteerCmd(lat, lng, gpsValid, heading, goalLat, goalLng, P)
%ARLISS_NAVSTEERCMD 不感帯つき3値バンバン制御（navigation.cpp navSteerCmd の写し）
%  cmd: 0=STOP, 1=FORWARD, 3=LEFT, 4=RIGHT
%#codegen
target = arliss_bearingDeg(lat, lng, goalLat, goalLng);
heading_corrected = heading + P.HEADING_BIAS_CORRECTION_DEG;
diff = arliss_wrap180(target - heading_corrected);
if ~gpsValid
    cmd = 0;
elseif diff > P.HEADING_TOL_DEG
    cmd = 4;
elseif diff < -P.HEADING_TOL_DEG
    cmd = 3;
else
    cmd = 1;
end
end
