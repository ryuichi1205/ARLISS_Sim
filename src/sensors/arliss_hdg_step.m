function [hs, err] = arliss_hdg_step(hs, reinit, u, Ts, H)
%ARLISS_HDG_STEP BNO055 heading の誤差 [deg]（真の磁方位に足す量）を 1 ステップ進める
%  err = b0 + d*(再初期化からの時間) + 跳び
%   b0 : 再初期化ごとに一様 [-b0max, b0max]
%   d  : 再初期化ごとに |d| 一様 [dmin, dmax]、符号は等確率
%   跳び: 正常／偽の2状態。偽の滞在は平均 tauJ の指数分布、偽の間は A（|A| 一様 [Amin, Amax]、符号ランダム）
%         正常→偽の確率は、全時間あたりの頻度が lambda_pm [回/分] になるよう λ/(1-λ·tauJ/60) で回す
%  u: [0,1) の一様乱数 5 個（1:b0, 2:|d|, 3:d の符号, 4:跳びの状態遷移, 5:跳び幅と符号）
%#codegen
if ~hs.drawn || reinit
    hs.b0 = H.b0max * (2*u(1) - 1);
    hs.d  = H.dmin + (H.dmax - H.dmin) * u(2);
    if u(3) < 0.5
        hs.d = -hs.d;
    end
    hs.tSince = 0;
    hs.jumpOn = false;
    hs.A      = 0;
    hs.drawn  = true;
else
    if ~hs.jumpOn
        lamOn = H.lambda_pm / 60;                      % 全時間あたり [回/s]
        rateN = lamOn / max(1 - lamOn*H.tauJ, 1e-6);    % 正常状態にいる時間あたり
        if u(4) < rateN * Ts
            hs.jumpOn = true;
            s = 1;
            if u(5) < 0.5
                s = -1;
            end
            m = mod(2*u(5), 1);
            hs.A = s * (H.Amin + (H.Amax - H.Amin) * m);
        end
    else
        if u(4) < Ts / H.tauJ
            hs.jumpOn = false;
        end
    end
end
err = hs.b0 + hs.d * hs.tSince;
if hs.jumpOn
    err = err + hs.A;
end
hs.tSince = hs.tSince + Ts;
end
