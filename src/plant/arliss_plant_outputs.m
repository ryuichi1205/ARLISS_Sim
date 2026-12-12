function [v, psiDot_dps, r_dps] = arliss_plant_outputs(x, P)
%ARLISS_PLANT_OUTPUTS 状態 x=[x;y;psi;wL;wR] から車速[m/s]と角速度を出す
%  psiDot_dps: コンパス方位の変化率（右回り正） / r_dps: ジャイロZ相当（右回り負）
%#codegen
v = P.k_v * P.r_w * (x(4) + x(5)) / 2;
k = P.k_yaw;
if x(4) * x(5) < 0          % 左右逆回転＝その場旋回：滑りが大きいぶん遅い
    k = k * P.k_pivot;
elseif max(abs(x(4)), abs(x(5))) > 0.5 && min(abs(x(4)), abs(x(5))) < 0.25 * max(abs(x(4)), abs(x(5)))
    k = k * P.k_onewheel;   % 片輪だけ回る（LEFT_ONLY / RIGHT_ONLY）：止まった輪が地面を引きずる
end
r_dps = -k * (P.r_w * (x(4) - x(5)) / P.W) * 180/pi;
psiDot_dps = -r_dps;
end
