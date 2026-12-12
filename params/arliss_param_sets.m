function [c, h] = arliss_param_sets(calibId, hdgId)
%ARLISS_PARAM_SETS 較正の組 c と heading モデルの組 h（ID の意味は arliss_params_set を参照）
%#codegen
% ---- 定期較正（ARS-main 9/16 以降 phase_gnss_run.cpp / config.h） ----
c.ENABLED         = calibId ~= 0;
c.REINIT_ENABLED  = true;
c.DRIVE_MS        = 10000;
c.REINIT_MS       = 3400;    % imuInit() のブロッキング時間（sim では STOP で留まる）
c.GYRO_MS         = 30000;
c.TURN_COUNT      = 16;
c.TURN_DEG        = 90;
c.TURN_TIMEOUT_MS = 20000;
c.BACK_MS         = 3000;
if calibId == 2
    c.DRIVE_MS = 600000;
end

% ---- heading モデル（analyze_debug_runs の結果） ----
h.b0max     = 15;     % 再初期化直後のずれ [deg]（±）
h.dmin      = 0.03;   % 坂の速さ [deg/s]
h.dmax      = 0.15;
h.lambda_pm = 5;      % 跳びの頻度 [回/分]
h.tauJ      = 0.11;   % 偽の値に留まる平均時間 [s]
h.Amin      = 60;     % 跳び幅 [deg]
h.Amax      = 180;
if hdgId == 2
    h.lambda_pm = 105;
end
end
