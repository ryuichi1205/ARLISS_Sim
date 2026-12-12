function V = arliss_viz_params()
%ARLISS_VIZ_PARAMS 3D 表示の設定（見た目だけ。挙動には使わない）
V.Ts = 0.1;                 % 3D を描く間隔 [s]

% ---- 演出の時間割 [s]（降下 → 着地 → エンベロープ分離 → スタビライザ展開）
V.tDesc = 40;               % 降下を見せる時間
V.tLand = 3;                % 着地して倒れ込む
V.tSep  = 7;                % テグスを焼き切ってエンベロープが外れる
V.tStab = 4;                % スタビライザが伸びる
V.tSepFlight = 5;           % 降下を計算しているとき（段階⑥）の分離の時間。ニクロム 1 本目の通電から走り出しまでが 9 秒なので 5 + 4 に収める
V.tPre  = V.tDesc + V.tLand + V.tSep + V.tStab;   % 3D 表示を遅らせる時間（この間に演出を流す）
V.nDelay = round(V.tPre / V.Ts);

% ---- 降下（PM のビューアの値：毎秒 4〜6 m。風は作り物）
V.vDesc = 5;                % 降下の速さ [m/s]
V.windSpeed = 2;            % 横に流される速さ [m/s]
V.windToDeg = 70;           % 流される向き（真方位）[deg]
V.swayDeg = 8;              % 降下中の揺れ [deg]

% ---- 追いかける視点（機体の後ろ上）
V.chase = [-1.10 0 0.42];   % 機体から見た位置 [m]（前, 左, 上）
V.chaseLook = [0.15 0 0.09]; % 見る点
V.chaseTau = 2.5;           % 視点の向きの追従の時定数 [s]（その場で回るときに画面が振り回されないように）
V.descCam = [-7.5 0 1.2];   % 降下中の位置（パラシュートが入るように引く）

% ---- 自由に動かす視点（vizCamMode 1・2）の最初の置き方。見る相手から見た位置 [m] と向き [deg]（ロール, ピッチ, ヨー）
V.freeCam = [-6 0 2];
V.freeCamRot = [0 -15 0];
end
