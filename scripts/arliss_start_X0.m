function X0 = arliss_start_X0(lat, lng, psi0, P)
%ARLISS_START_X0 開始点（緯度・経度・真方位）からプラントの初期状態 [x; y; psi; wL; wR]
%  x = 東, y = 北 [m]（ゴール基準の平面、arliss_xy2latlng の逆）
RAD = pi/180; R = 6371000;
y0 = (lat - P.GOAL_LAT) * RAD * R;
x0 = (lng - P.GOAL_LNG) * RAD * R * cos((lat + P.GOAL_LAT)/2 * RAD);
X0 = [x0; y0; psi0; 0; 0];
end
