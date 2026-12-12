function [gs, meas] = arliss_gnss_step(gs, x, y, tMs, P, randn2)
%ARLISS_GNSS_STEP 1 Hz 更新・サンプル＆ホールドの GNSS 模擬
%  誤差は東西・南北それぞれ1次マルコフ（標準偏差 P.gnss.sigma_m、相関時間 P.gnss.tau_s）
%  randn2: 標準正規乱数 2 個（呼び出し側から渡す）
%#codegen
if tMs - gs.lastFixMs >= 1000
    a = exp(-1 / P.gnss.tau_s);
    q = P.gnss.sigma_m * sqrt(1 - a^2);
    gs.ex = a*gs.ex + q*randn2(1);
    gs.ey = a*gs.ey + q*randn2(2);
    [gs.lat, gs.lng] = arliss_xy2latlng(x + gs.ex, y + gs.ey, P);
    gs.lastFixMs = tMs;
end
meas.lat = gs.lat;
meas.lng = gs.lng;
meas.gpsValid = true;
end
