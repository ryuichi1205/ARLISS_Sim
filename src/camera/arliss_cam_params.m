function C = arliss_cam_params()
%ARLISS_CAM_PARAMS 段階④ 3D カメラ・判定・ESP32 ループの定数
%  寸法：ユーザー回答（2026-12-05）。判定：ESP32 config.h / CameraTest.cpp。
%  明るさ・フレア・画角・感度は calib_stage4_photos（3 m の写真 15 組、2026-12-05）で決めた。sky.a/sigDeg・flare.sigDeg・下向き角は仮置きのまま。
%#codegen
% ---- コーン（本番：赤一色、高さ約 50 cm、底の直径約 30 cm） ----
C.cone.H    = 0.50;
C.cone.R    = 0.15;
C.cone.rho  = [0.449 0.059 0.048]; % 赤い塗装の反射率（calib_stage4_photos 2026-12-05）
C.cone.type = 1;                  % 1 赤一色 / 2 白い帯 2 本 / 3 赤一色＋上に棒（2・3 は較正の写真用）
C.cone.stripeZ   = [0.20 0.26; 0.32 0.37];  % 白い帯の高さ範囲 [m]（type 2、写真から読んだ目安）
C.cone.stripeRho = [0.70 0.70 0.70];
C.cone.poleR   = 0.012;           % 上の棒の半径 [m]（type 3）
C.cone.poleTop = 0.80;            % 棒の上端の高さ [m]
C.cone.poleRho = [0.50 0.50 0.50];
% ---- 地面・空・太陽 ----
C.ground.rho = 0.375 * [1.0 0.95 0.88];  % 地面（calib_stage4_photos 2026-12-05、色味は固定）
C.sky.Lz     = 0.158;             % 空からの光（太陽直射 1 に対する比、calib_stage4_photos 2026-12-05）
C.sky.rgb    = [0.60 0.75 1.00];
C.sky.a      = 4.0;               % 太陽の近くの明るさの増え方
C.sky.sigDeg = 20;
C.sun.E       = 1.0;
C.sun.diskDeg = 0.27;
C.sun.diskL   = 1e4;
% ---- カメラ（OV2640、取り付けは 90° 傾き：生の画像は空が左） ----
C.cam.W = 160; C.cam.H = 120;     % 生の画像（横×縦）。正しい向きは 120×160
C.cam.height   = 0.125;           % 地面からの高さ [m]（ユーザー回答 10〜15 cm の中央）
C.cam.pitchDeg = 0;               % 下向き角（仮置き）
C.cam.hfovUprightDeg = 28.07;     % 正しい向きの横の画角（= 生の縦）。3 m の写真でコーン 50 cm が約 160 px（640 px 中）→ f≈960 px（calib, 2026-12-05）
C.cam.vfovUprightDeg = 36.87;     % 正しい向きの縦の画角（= 生の横）。同上
C.cam.k     = 0.1069;             % 感度（calib_stage4_photos 2026-12-05）
C.cam.gamma = 1.96;               % （calib_stage4_photos 2026-12-05：写真の平均の明るさ–aec と合う）
C.cam.aecAutoTarget = 0.0410;     % 自動露光：k·平均輝度·aec の目標（calib：自動の 1 枚の明るさから）
C.cam.aecMin = 1; C.cam.aecMax = 1200;
C.cam.wb    = [1 1 1];
% ---- フレア ----
C.flare.F      = 52.4;            % 光軸が太陽を向いたときに足す明るさ [0-255]（calib_stage4_photos 2026-12-05）
C.flare.sigDeg = 15;
% ---- 太陽の輪（レンズのにじみ、ピンク）----
%  写真 2026-09-14（ARLISS_0914、太陽が写った組）：暗い露光（aec 1〜12）で太陽のまわりがピンクに写り、
%  赤と判定される（aec 1 で平均 0.47%）。視線と太陽の角度 θ に対し Gs·θ^(−n)·tint を全画素に足す。
%  fitHalo（コーンに背を向け、太陽を画面内 3 か所）で aec ごとの 輪% に合わせた（2026-12-05、ユーザーの指示で追加）。
C.halo.Gs     = 10.68;
C.halo.n      = 1.767;
C.halo.tint   = [1 0.535 0.549];
C.halo.minDeg = 0.27;             % θ の下限（太陽の半径）
% ---- ESP32 ループ ----
C.exposures = [1 3 6 12 29];      % selectBestExposure() の候補（ゲイン 1）＋自動
C.frameMs   = 400;
C.red.MIN_VALUE = 1; C.red.MAX_VALUE = 255;
C.red.MIN_SAT = 0.20; C.red.MAX_SAT = 1.0;
C.red.HUE_LO = 340; C.red.HUE_HI = 15;
C.red.DETECT_PCT = 0.5;
C.gridCols = 16; C.gridRows = 12;
% ---- 日付・時刻 ----
C.date = [2026 9 14];             % 写真の日（本番の日付が決まれば差し替え）
C.utcOffsetH = -7;                % 現地 PDT
end
