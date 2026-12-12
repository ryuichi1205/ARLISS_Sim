function dx = arliss_plant_deriv(x, pwmL, pwmR, P, M, goalMode)
%ARLISS_PLANT_DERIV 2輪差動駆動＋DCモータ2個の状態微分
%  x = [x_east; y_north; psi_deg; wL; wR]（wL,wR は出力軸の角速度 [rad/s]）
%  PWM=0 は TB67H450 の両入力LOW＝惰性（電流0）として扱う
%  goalMode = 1（段階④）：車体前端がコーンの底の中にあり押し込む向きなら並進を止める（コーンに当たって進めない）
%#codegen
if nargin < 6, goalMode = 0; end
g = 9.80665;
J = (P.m/2) * P.r_w^2;                    % 1輪あたりの等価慣性
T_roll = P.Crr * P.m * g / 2 * P.r_w;     % 1輪あたりの転がり抵抗トルク
w = [x(4); x(5)];
pwm = [pwmL; pwmR];
dw = zeros(2,1);
for k = 1:2
    if pwm(k) == 0
        i = 0;
    else
        V = pwm(k)/255 * P.Vbatt;
        i = (V - M.Ke * w(k) * P.motor.gear) / M.R;
    end
    s = tanh(w(k)/0.1);                   % 摩擦の向き（0付近を滑らかに。0.01 だと 1 ms ステップで数値的に不安定）
    T = P.motor.gear * (M.Kt*i - M.T_fric*s) - T_roll*s;
    dw(k) = T / J;
end
[v, psiDot] = arliss_plant_outputs(x, P);
dx = [v*sind(x(3)); v*cosd(x(3)); psiDot; dw];
if goalMode == 1
    f = [x(1) + P.ROVER_FRONT_M*sind(x(3)); x(2) + P.ROVER_FRONT_M*cosd(x(3))];
    d = norm(f);
    if d < P.CONE_R && d > 1e-9
        n = f / d;                       % コーンの軸から外向き
        vn = dx(1)*n(1) + dx(2)*n(2);
        if vn < 0                        % 押し込む向き：横滑りもさせず止める（当たったまま回り込まない）
            dx(1) = 0;
            dx(2) = 0;
        end
    end
end
end
