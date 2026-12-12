function d = arliss_distanceM(lat1, lng1, lat2, lng2)
%ARLISS_DISTANCEM 2点間の距離[m]（navigation.cpp distanceM の写し：平面近似）
%#codegen
RAD = 0.017453292519943295;
R   = 6371000.0;
dLat = (lat2 - lat1) * RAD;
dLng = (lng2 - lng1) * RAD;
mLat = (lat1 + lat2) * 0.5 * RAD;
x = dLng * cos(mLat) * R;
y = dLat * R;
d = sqrt(x*x + y*y);
end
