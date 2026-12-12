function [lat, lng] = arliss_xy2latlng(x, y, P)
%ARLISS_XY2LATLNG ゴール基準の平面座標（東 x, 北 y [m]）→ 緯度経度
%  arliss_distanceM（中間緯度での平面近似）の逆変換になるようにしている
%#codegen
RAD = 0.017453292519943295;
R   = 6371000.0;
lat = P.GOAL_LAT + y / R / RAD;
mLat = (P.GOAL_LAT + lat) * 0.5 * RAD;
lng = P.GOAL_LNG + x / (R * cos(mLat)) / RAD;
end
