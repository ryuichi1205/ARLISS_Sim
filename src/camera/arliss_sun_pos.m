function [azDeg, elDeg] = arliss_sun_pos(utcDatenum, latDeg, lngDeg)
%ARLISS_SUN_POS 太陽の方位・高度（NOAA Solar Calculator の式、大気差なし）
%  utcDatenum: MATLAB datenum（UTC）。azDeg: 真北から時計回り [0,360)。elDeg: 地平線から
%#codegen
jd = utcDatenum + 1721058.5;                         % ユリウス日
T  = (jd - 2451545.0) / 36525;                       % ユリウス世紀
L0 = mod(280.46646 + T*(36000.76983 + T*0.0003032), 360);
M  = 357.52911 + T*(35999.05029 - 0.0001537*T);
e  = 0.016708634 - T*(0.000042037 + 0.0000001267*T);
C  = sind(M)*(1.914602 - T*(0.004817 + 0.000014*T)) + sind(2*M)*(0.019993 - 0.000101*T) + sind(3*M)*0.000289;
trueLong = L0 + C;
omega = 125.04 - 1934.136*T;
lam = trueLong - 0.00569 - 0.00478*sind(omega);
eps0 = 23 + (26 + (21.448 - T*(46.815 + T*(0.00059 - T*0.001813)))/60)/60;
epsl = eps0 + 0.00256*cosd(omega);
decl = asind(sind(epsl)*sind(lam));
y = tand(epsl/2)^2;
eqTime = 4*rad2deg(y*sind(2*L0) - 2*e*sind(M) + 4*e*y*sind(M)*cosd(2*L0) ...
        - 0.5*y^2*sind(4*L0) - 1.25*e^2*sind(2*M));   % 均時差 [min]
minUtc = mod(utcDatenum, 1) * 1440;
tst = mod(minUtc + eqTime + 4*lngDeg, 1440);         % 真太陽時 [min]
ha = tst/4 - 180;                                    % 時角 [deg]
cz = sind(latDeg)*sind(decl) + cosd(latDeg)*cosd(decl)*cosd(ha);
cz = min(max(cz, -1), 1);
zen = acosd(cz);
elDeg = 90 - zen;
den = cosd(latDeg)*sind(zen);
if abs(den) < 1e-9
    azDeg = 180;
else
    ca = (sind(latDeg)*cz - sind(decl)) / den;
    ca = min(max(ca, -1), 1);
    if ha > 0
        azDeg = mod(acosd(ca) + 180, 360);
    else
        azDeg = mod(540 - acosd(ca), 360);
    end
end
end
