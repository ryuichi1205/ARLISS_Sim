function P = arliss_params()
%ARLISS_PARAMS 本番1回目（ARS-main 7c5332c ＋本番ゴール座標）の定数と物理パラメータ
%#codegen

% ---- config.h（本番1回目の版） ----
P.GOAL_LAT  = 40.8830334;          % ゴール緯度 [deg]
P.GOAL_LNG  = -119.14747835;       % ゴール経度 [deg]
P.HEADING_TOL_DEG             = 9.0;
P.HEADING_BIAS_CORRECTION_DEG = 14.0;
P.GOAL_SWITCH_DIST_M          = 3.0;
P.GOAL_NEAR_CONFIRM_MS        = 3000;
P.ESCAPE_RUN_MS               = 10000;
% 段階⑥：WAIT・DESCENT・DEPLOY（config.h。本番は放出・着地の判定を使わず、この時間切れだけで進んだ）
P.WAIT_FORCE_EXIT_MS          = 8400000;   % WAIT に入ってから DESCENT へ（140 分）
P.LANDING_FORCE_TIMEOUT_MS    = 600000;    % DESCENT に入ってから DEPLOY へ（10 分）
P.NICHROME_INTERVAL_MS        = 3000;      % 次のニクロム線までの間
P.NICHROME_RUN_MS             = 3000;      % 最後の線の通電時間
% 行 = MotorCmd+1、列 = [左 右]
%  0 STOP, 1 FORWARD, 2 BACKWARD, 3 LEFT, 4 RIGHT, 5 PIVOT(右その場), 6 FWD_SLOW, 7 LEFT_SLOW,
%  8 RIGHT_SLOW, 9 PIVOT_LEFT, 10 LEFT_ONLY, 11 RIGHT_ONLY（6〜8・10・11 は段階④：今の config.h / motor.cpp）
P.PWM = [   0    0;
          255  255;
         -255 -255;
          200  255;
          255  200;
          255 -255;
          200  200;
           90  150;
          150   90;
         -255  255;
            0  200;
          200    0];

% ---- 段階④ GOAL_APPROACH（今の ARS-main config.h） ----
P.goal.RED_DRIVE_START     = 0.1;      % [%]
P.goal.CONE_CENTER         = 0.2;
P.goal.SEARCH_STEP_DEG     = 45;
P.goal.SEARCH_MAX_ROTATE   = 6;
P.goal.ROTATE_TIMEOUT_MS   = 10000;
P.goal.RED_SETTLE_MS       = 500;
P.goal.SWEEP_WAIT_TIMEOUT_MS = 10000;
P.goal.FRESH_FRAMES        = 2;
P.goal.FORWARD_PULSE_MS    = 500;
P.goal.TURN_PULSE_MS       = 500;
P.goal.GNSS_TIME_MS        = 20000;
P.goal.CHARGE_RED          = 20;       % 判定① [%]
P.goal.CONTACT_RED         = 10;       % 判定② [%]
P.goal.CHARGE_MS           = 5000;
P.goal.TIMEOUT_MS          = 2400000;  % GOAL_APPROACH_TIMEOUT_MS（コメントは 20 分だが値は 40 分）
P.goal.NAV_SAMPLE_COUNT    = 10;
P.goal.NAV_SAMPLE_TIMEOUT_MS = 10000;
P.goal.NAV_DRIVE_MS        = 5000;
P.ROVER_FRONT_M = 0.15;   % 車軸中心から車体前端まで [m]（仮置き：寸法未確認）
P.CONE_R        = 0.15;   % コーンの底の半径 [m]（arliss_cam_params と同じ）

% ---- 実行周期・環境 ----
P.Ts_ctrl         = 0.011;   % 制御周期 [s]（本番ログの記録間隔の中央値）
P.Vbatt           = 12.0;    % バッテリ電圧 [V]（一定）
P.declination_deg = 12.85;   % 偏角（東偏）。磁北方位 = 真方位 - 偏角

% ---- 車体 ----
P.r_w = 0.070;   % タイヤ半径 [m]（旧モデルの値・仮置き）
P.W   = 0.20;    % トレッド [m]（旧モデルの値・仮置き）
P.m   = 0.90;    % 走行時質量 [kg]（仮置き）
P.Crr = 0.05;    % 転がり抵抗係数（仮置き）
P.k_v   = 1.2940;  % 速度の補正係数（fit_plant: FORWARD 0.931 m/s に合わせた）
P.k_yaw = 1.2827;  % 旋回角速度の補正係数（fit_plant: RIGHT -60.8 deg/s に合わせた）
P.k_pivot = 0.785; % その場旋回（左右逆回転）だけ掛ける滑り係数（デバッグ走行1の PIVOT 約 415 deg/s）
P.k_onewheel = 0.146; % 片輪駆動だけ掛ける滑り係数（telemetry_20260908_125520 の LEFT_ONLY 474 ms → 18° に合わせた。1 回分だけ、ユーザー判断 2026-12-05）

% ---- モータ Pololu #3230 (75:1 25D MP 12V) ----
P.motor.gear       = 74.83;
P.motor.V_rated    = 12.0;
P.motor.rpm_noload = 100;
P.motor.I_noload   = 0.080;
P.motor.I_stall    = 1.8;
P.motor.T_stall_Nm = 8.5*0.0980665;   % 8.5 kgf·cm

% ---- GNSS 誤差（Task 5 で合わせ込み） ----
P.gnss.sigma_m = 1.86;  % fit_gnss_noise: 現地静止データ4本の平均
P.gnss.tau_s   = 46;    % fit_gnss_noise: 自己相関が 1/e になる時間の平均

% ---- 段階②：較正シーケンスと heading モデル（既定 = 較正なし・デバッグ並み） ----
[P.calib, P.hdg] = arliss_param_sets(0, 1);
end
