function b = arliss_bearingDeg(lat1, lng1, lat2, lng2)
%ARLISS_BEARINGDEG 点1から見た点2の方位[deg]（北=0、時計回り。navigation.cpp bearingDeg の写し）
%#codegen
RAD = 0.017453292519943295;
dLng = (lng2 - lng1) * RAD;
y = sin(dLng) * cos(lat2 * RAD);
x = cos(lat1 * RAD) * sin(lat2 * RAD) - sin(lat1 * RAD) * cos(lat2 * RAD) * cos(dLng);
b = atan2(y, x) / RAD;
if b < 0
    b = b + 360;
end
end
