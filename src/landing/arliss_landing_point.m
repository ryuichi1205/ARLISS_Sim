function L = arliss_landing_point(hourLocal, u, LP)
%ARLISS_LANDING_POINT 風で流された着地点と着地時の向き
%  u: [0,1) の一様乱数 3 個（1: 風速の乱れ, 2: 風向のずれ, 3: 着地時の向き）。u(1)=u(2)=0.5 で乱れ・ずれ 0
%  L.lat, L.lng [deg] / L.psi0 [deg, 真方位] / L.windSpeed [m/s] / L.windToDeg [deg, 風下の方位] / L.driftM [m]
R = 6371000;
gust = LP.gustFrac * (2*u(1) - 1);
L.windSpeed = arliss_wind_base(hourLocal, LP) * (1 + gust);
L.windToDeg = LP.windToDeg0 + LP.dirSpread * (2*u(2) - 1);
L.driftM    = L.windSpeed * LP.tDescent;
dn = L.driftM * cosd(L.windToDeg);
de = L.driftM * sind(L.windToDeg);
L.lat  = LP.siteLat + dn / R * 180/pi;
L.lng  = LP.siteLng + de / (R * cosd(LP.siteLat)) * 180/pi;
L.psi0 = 360 * u(3);
end
