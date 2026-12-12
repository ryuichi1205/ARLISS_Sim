function [dx, dh] = arliss_flight_deriv(x, h, pwmL, pwmR, P, M, goalMode, Ds)
%ARLISS_FLIGHT_DERIV 降下〜走行をつなぐ状態微分（段階⑥）
%  x = [東; 北; 真方位 deg; 左輪; 右輪]、h = 地面からの高さ [m]
%  h > 0（空中）：位置は風で流され、高さは落ちる速さで下がる。向き・車輪は動かさない（arliss_descent_deriv）
%  h ≤ 0（地面）：今までの走行の式そのまま（arliss_plant_deriv）。高さは変えない
%  位置は同じ x(1:2) なので、着地点から走行へ途切れずにつながる
%#codegen
if h > 0
    d = arliss_descent_deriv(h, Ds);
    dx = [d(1); d(2); 0; 0; 0];
    dh = d(3);
else
    dx = arliss_plant_deriv(x, pwmL, pwmR, P, M, goalMode);
    dh = 0;
end
end
