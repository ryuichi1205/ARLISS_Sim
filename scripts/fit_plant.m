function [k_v, k_yaw] = fit_plant()
%FIT_PLANT k_v, k_yaw を本番1回目ログの定常値に合わせる（結果は arliss_params.m に手で書く）
%  目標: FORWARD 0.931 m/s、RIGHT -60.8 deg/s（analyze_flight1_turns の結果）
P = arliss_params(); P.k_v = 1; P.k_yaw = 1; M = arliss_motor_consts(P.motor);
v0 = steady(P, M, 2); [~, r0] = steady(P, M, 5);
k_v = 0.931 / v0;
k_yaw = -60.8 / r0;
fprintf('k_v = %.4f (v0 = %.4f m/s), k_yaw = %.4f (r0 = %.2f deg/s)\n', k_v, v0, k_yaw, r0);
end
function [v, r] = steady(P, M, row)
x = zeros(5,1); dt = 1e-3;
for k = 1:20000
    x = x + dt*arliss_plant_deriv(x, P.PWM(row,1), P.PWM(row,2), P, M);
end
[v, ~, r] = arliss_plant_outputs(x, P);
end
