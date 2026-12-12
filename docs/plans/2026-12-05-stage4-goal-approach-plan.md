# 段階④ カメラでのゴール接近 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 3D 空間でコーンを撮影 → 露光・白飛び・フレア → ESP32 と同じ赤判定 → Pico の GOAL_APPROACH → 少し動く、を繰り返し、太陽（Q1）と GNSS 引き継ぎ（Q2）の影響を数字と動画で出す。

**Architecture:** 3D カメラ・判定・ESP32 のループは `src/camera/` の codegen 対応 MATLAB 関数。Pico 側は `src/fsw/arliss_goal_approach_step.m` を `arliss_fsw_step` の phase 5 から呼ぶ。モデルには Camera サブシステムを足すが、変数 `goalMode = 0`（既定）では今までどおり phase 5 に入った時点で止まり、段階①〜③の結果は変わらない。

**Tech Stack:** MATLAB / Simulink R2026b、matlab.unittest。`src/` では Image Processing Toolbox を使わない（codegen・依存を増やさない）。写真の読み込みは `imread`。

**Spec:** `docs/2026-12-05-stage4-goal-approach-design.md`

## Global Constraints

- コーン：赤一色、高さ 0.50 m、底の直径 0.30 m、ゴール（座標原点 x=y=0）の真上。
- カメラ：高さ 0.125 m、下向き 0°（初期値、Task 3 で写真の地平線から確かめる）、ロール 90°。生の画像は 160×120（横×縦、VGA の 1/4）で、**空が左**。生の画像を時計回りに 90° 回したものが「正しい向き」（120×160、空が上）。
- 撮影 400 ms ごと。SWEEP の候補は aec {1,3,6,12,29}・ゲイン 1 ＋ 自動の 6 通り、赤% 最大を採用（`CameraTest.cpp` `selectBestExposure()`）。
- 赤判定は `CameraTest.cpp` の `isRedPixel`／`calcRedGrid` と、`.ino` の `updateRedDetection` の coneX をそのまま移植（しきい値は ESP32 `config.h` から）。ESP32 の検知フラグは赤% ≥ `RED_DETECT_THRESHOLD_PERCENT`（0.5）。
- `coneXMode`：1＝正しい向きの画像の列で計算（既定）、2＝生の画像の 16 列で計算（今のファーム）。
- `sweepMode`：1＝SWD を送らない（今のファーム、Pico は毎回 10 s 待つ。既定）、2＝SWD を送る。
- Pico の GOAL_APPROACH のしきい値・PWM・時間は ARS-main `config.h` と `src/hal/motor.cpp` の値を写す（出典をコメントに）。`GOAL_APPROACH_TIMEOUT_MS = 2400000`。
- 太陽：NOAA の式。場所はゴール座標、現地時刻は PDT（UTC−7）。写真のファイル名・metadata の時刻は JST（UTC+9）。既定の日付 2026-09-14（写真の日。本番の日付が決まれば差し替え）。
- 走行開始の現地時刻：打ち上げ時刻 ＋ (463 + 65·60 + 600 + 9) s（段階③の設計 §2）。本番1回目なら 11:03 → 12:26。
- 段階①〜③のテスト（`rt('tests')` → 63 passed）が全タスク後も全部通る。`goalMode = 0` の simlog は段階③と 1 ビットも変わらない。
- git 管理外。進捗は `docs/plans/progress-stage4.md`。表示・コメントは日本語。
- 根拠の無い仕組みは足さない。合わない所は「再現できない・原因不明」と記録する。

## Review Focus

1. 向きの取り違え：生の画像（空が左）↔ 正しい向き（空が上）の回転方向、左右の符号（コーンが左なら coneX < 0）、カメラの左右が鏡像になっていないか。
2. 太陽が地平線の下・真後ろ・画面の中にあるとき（フレアの角度、影の向き、太陽円盤の白飛び）で NaN や負の値が出ない。
3. コーンが画面の端で切れる・カメラのすぐ前（0.2 m）・6 m 以上遠い（赤 0）ときに、判定と Pico の状態遷移が止まらない。
4. SWEEP 中に Pico が待っている間はモータ停止、SWEEP の 6 枚の後に固定露光で RED 行が再開する（`sweepMode = 1` で 10 s、2 で SWD＋新しい 2 枚）。
5. `goalMode = 0` でモデル・ログの列が増えても、段階①〜③の結果が変わらない。

---

### Task 1: 太陽の位置とカメラの定数

**Files:**
- Create: `src/camera/arliss_sun_pos.m`, `src/camera/arliss_cam_params.m`
- Modify: `startup.m`（`src/camera` をパスに追加）
- Test: `tests/test_cam_sun.m`

**Interfaces:**
- Produces:
  - `[azDeg, elDeg] = arliss_sun_pos(utcDatenum, latDeg, lngDeg)`：方位は真北から時計回り [0,360)、高度は地平線から（大気差なし）。`utcDatenum` は MATLAB の datenum（UTC）。
  - `C = arliss_cam_params()`：`cone.H=0.50, cone.R=0.15, cone.rho=[r g b]`、`cone.type=1`（1 赤一色＝本番、2 白い帯 2 本、3 赤一色＋上に棒。2・3 は較正の写真用。帯の高さ・幅と棒の太さ・長さは写真から読んで置く）、`ground.rho`、`sky.Lz, sky.rgb, sky.a, sky.sigDeg`、`sun.E, sun.diskDeg=0.27`、`cam.W=160, cam.H=120`（生の画像）、`cam.height=0.125, cam.pitchDeg=0, cam.vfovUprightDeg, cam.hfovUprightDeg`（正しい向きの縦・横の画角。初期値は対角 66° を 4:3 に割った値、横=生の縦）、`cam.k, cam.gamma=2.2, cam.aecAutoTarget, cam.aecMin=1, cam.aecMax=1200`、`cam.wb=[1 1 1]`、`flare.F, flare.sigDeg`、`exposures=[1 3 6 12 29]`、`frameMs=400`、`red.*`（ESP32 `config.h` のしきい値：`MIN_VALUE, MAX_VALUE, MIN_SAT, MAX_SAT, HUE_LO=340, HUE_HI=15, DETECT_PCT=0.5`）、`gridCols=16, gridRows=12`、`date=[2026 9 14]`、`utcOffsetH=-7`。明るさ・フレアの値はこの時点では仮置き（Task 3 で写真から決める）とコメント。
- [ ] **Step 1: テストを書く** `test_cam_sun.m`
  - `noaaReference` (V16)：2026-09-14 19:00 UTC、ゴール座標で、NOAA Solar Calculator の値（実装者が NOAA の表計算版で求めてテストに書く）と方位・高度とも 0.5° 以内。
  - `nightIsNegative` (Review 2)：同日 07:00 UTC（現地 0 時）で高度 < 0。
  - `paramsShapes`：`C.cone.H == 0.5`、`C.cone.R == 0.15`、`numel(C.exposures) == 5`、`C.cam.W == 160 && C.cam.H == 120`。
- [ ] **Step 2: 失敗を確認** `rt('tests/test_cam_sun.m')` → FAIL（関数未定義）。
- [ ] **Step 3: 実装**。NOAA の一般的な式（ユリウス世紀 → 太陽の赤緯・均時差 → 時角 → 高度・方位）。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。

### Task 2: 3D カメラ・露光・赤判定

**Files:**
- Create: `src/camera/arliss_cam_render.m`, `src/camera/arliss_cam_expose.m`, `src/camera/arliss_cam_detect.m`, `src/camera/arliss_cam_isred.m`
- Test: `tests/test_cam_render.m`

**Interfaces:**
- Consumes: Task 1 の `C`、`arliss_sun_pos`。
- Produces:
  - `L = arliss_cam_render(pose, sunAzEl, C)`：`pose = [x y psiDeg]`（東・北 [m]、真方位 [deg]）。返り値は**正しい向き**の放射輝度画像 `L`（160×120×3 double、行 = 上→下、列 = 左→右、空が上）。画素ごとに視線を作り、コーン（有限円錐の二次方程式）・地面 z=0・空のうち最も近いものを取る。コーンと地面は `rho .* (sun.E·max(0,n·s)·(影でない) + sky.Lz)`、影は「点から太陽への視線がコーンに当たるか」。空は `sky.Lz·sky.rgb·(1 + sky.a·exp(−θ/sky.sigDeg))`（θ＝太陽からの角度）、θ < `sun.diskDeg` なら太陽円盤（十分大きな値）。太陽高度 < 0 なら直射 0・円盤なし。
  - `img = arliss_cam_expose(L, aec, gain, sunAzEl, pose, C)`：`v = C.cam.k·L·aec·gain .* wb` を [0,1] で頭打ち → `255·v^(1/gamma)` → フレア `F·exp(−φ/sigDeg)`（φ＝光軸と太陽の角度、太陽高度 < 0 なら 0）を 3 色に同じだけ足す → 255 で頭打ち → uint8。**正しい向き**のまま返す。
  - `aec = arliss_cam_auto_aec(L, C)`（同ファイル内の公開関数でも別ファイルでもよい）：aec=1・gain=1 の平均輝度が `C.cam.aecAutoTarget` になる aec を [aecMin, aecMax] で返す。自動露光のモデル。
  - `raw = arliss_cam_to_raw(img)`：`rot90(img, 1)`（反時計回り）＝生の画像（空が左、160×120 の横長）。`rot90(raw, -1)` で正しい向きに戻る。
  - `[ratio, flag, coneX] = arliss_cam_detect(raw, coneXMode, C)`：生の画像を受け取り、`calcRedGrid` と同じく 16×12 マスの赤画素比率と全体の赤%（0〜100）。flag = ratio ≥ `C.red.DETECT_PCT`。coneX：mode 2 は `.ino` と同じ生の 16 列の重心、mode 1 は `rot90(raw,-1)` の正しい向きの画像を 12 列（生の 12 行に当たる）に分けて同じ式（`(重心)/(列数−1) − 0.5`、赤が無ければ 0）。
  - `tf = arliss_cam_isred(r, g, b, C)`：`isRedPixel` の写し（色相の計算も C++ と同じ整数・float の順）。
- [ ] **Step 1: テストを書く** `test_cam_render.m`
  - `uprightSkyOnTop` (Review 1)：pose=[0 −3 0]（コーンの 3 m 南、北向き）、太陽は背中側（南、高度 40°）。正しい向きの画像の最上行が空、最下行が地面。`raw` の 1 列目が空。
  - `areaMatchesGeometry` (V17)：同じ条件、白飛びしない aec で、赤% がコーンの見かけの面積（三角形 H×2R を 3 m で投影した画素数／全画素）の ±10%、|coneX| < 0.05（mode 1）。
  - `leftRightSign` (V18, Review 1)：コーンが左 15° に見える向き（psi=15）で coneX < −0.05、右（psi=−15）で > 0.05（mode 1）。
  - `rawModeIsVertical` (V18)：mode 2 では psi=±15 で coneX の差が 0.05 未満、カメラの高さを変えて（コーンが画面の上下に動く）coneX が変わる。
  - `whiteoutLowersRed` (V20)：aec を 1 → 1200 に上げると、ある aec から赤% が下がり、aec=1200 ではコーンの画素の多くが 3 色とも 255。
  - `backlightLowersRed` (V20)：太陽を正面（北、高度 15°）にすると、背中側のときより最大赤%（5 候補＋自動の最大）が低い。
  - `edgeAndNearAndFar` (Review 3)：0.2 m 手前（画面がほぼ赤、例外なし）、10 m（赤 0 でも NaN なし、coneX=0）、画面端で切れる向き（psi=30）で例外なし・値が有限。
  - `coneTypesRender`：`cone.type` 2 では type 1 より赤% が低く（白い帯の分）、type 3 では棒の画素が増えても例外なし。
  - `sunInFrameFinite` (Review 2)：太陽が画面の中、太陽高度 −5° で、全画素が有限・uint8。
  - `isredMatchesCpp` (V19)：`ARLISS_0914` の 3 m の組の写真 3 枚（ファイル名をテストに書く）を `imread` → `imresize` を使わず 4 画素ごとに間引き → `arliss_cam_detect(raw,2,C)` の赤% と、同じ写真を 640×480 のまま `arliss_cam_isred` で数えた赤% の差が 0.3 ポイント以内（間引きの影響の確認）。さらに 640×480 での赤% が、ConeFieldTuner の PC アプリ／前回の Python 再実装の値（`out/stage4_photos_0914_*.jpg` のラベル）と 0.1 ポイント以内。
- [ ] **Step 2: 失敗を確認** → FAIL（関数未定義）。
- [ ] **Step 3: 実装**。光線はカメラ座標で作り（正しい向きの画像の (行, 列) → 縦・横の画角から方向）、ヨー＝psi、ピッチ＝下向き角で世界座標へ。カメラ位置は `[x y C.cam.height]`。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。

### Task 3: 写真に合わせる（較正）

**Files:**
- Create: `scripts/calib_stage4_photos.m`
- Modify: `src/camera/arliss_cam_params.m`（決まった値を書き、出典「calib_stage4_photos 2026-12-xx」をコメント）、`docs/2026-12-05-stage4-goal-approach-design.md`（末尾に「較正の結果」）
- Test: `tests/test_cam_calib.m`（`TestTags={'slow'}`）

**Interfaces:**
- Consumes: Task 2 のすべて。
- Produces: `K = calib_stage4_photos(photoRoot)`：`photoRoot` 既定 `%USERPROFILE%\ARS-main\tests\ConeFieldTuner\ARLISS_0914`。返り値 `K.params`（決めた値）、`K.bundles`（使った組の名前・時刻・コーンの種類）、`K.meas{i}`／`K.sim{i}`（aec ごとの赤%）、`K.rmse`。図 `out/stage4_calib.png`、`out/stage4_calib.mat`。
- 手順（実装者が書く中身）：
  1. 各組の各写真を生の画像として 4 画素ごとに間引き、`arliss_cam_detect(raw,2,C)` で赤%。最大赤% が 1〜4% の組を「3 m の組」とする。
  2. 写真の時刻（metadata `created_at`、JST）→ UTC → 太陽の方位・高度。**カメラがどちらを向いていたかは記録が無い**ので、各組の「太陽とカメラの向きの差」は未知数として組ごとに格子探索（0〜345°、15° 刻み）。コーンの種類は時刻で分ける（01:36〜01:43 JST＝`cone.type=2`、09:04〜09:16 JST＝`cone.type=3`）。
  3. 共通の値（`cam.k`、`cam.aecAutoTarget`、`cone.rho`、`ground.rho`、`sky.Lz`、`flare.F`、`flare.sigDeg`、`cam.vfovUprightDeg/hfovUprightDeg`、`cam.pitchDeg`）を格子探索 → 粗い最小から `fminsearch` で、全組の「aec ごとの赤%」の二乗誤差を最小に。画角とピッチは「3 m の写真のコーンの縦の画素数」と「地平線の位置」でも合わせる。
  4. 図：組ごとに実測と sim の赤%–aec 曲線、実写真と sim 画像の並び（どちらも正しい向き）。
- [ ] **Step 1: テストを書く** `test_cam_calib.m`
  - `runsAndWritesFigure` (V21)：`calib_stage4_photos()` が回り、`out/stage4_calib.png` ができ、`K.rmse` が有限、3 m の組が 1 組以上。数値の大きさは合否にしない。
  - `calibratedParamsUsed`：`arliss_cam_params()` の `cam.k` が `out/stage4_calib.mat` の `K.params.cam.k` と一致（書き写し忘れの防止）。
- [ ] **Step 2: 失敗を確認** → FAIL。
- [ ] **Step 3: 実装 → 実行 → `arliss_cam_params` に書き写す**。合わない組・合わない aec の範囲は設計書末尾に「再現できない・原因不明」として残す。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS（`test_cam_render` も較正後の値で通ること。通らなければ、テストの条件を較正後の値に合わせるのではなく原因を調べる）。

### Task 4: ESP32 のループと Pico の GOAL_APPROACH

**Files:**
- Create: `src/camera/arliss_cam_init.m`, `src/camera/arliss_cam_step.m`, `src/fsw/arliss_goal_approach_step.m`
- Modify: `src/fsw/arliss_fsw_init.m`（`startPhase` 引数、GOAL_APPROACH の状態）、`src/fsw/arliss_fsw_step.m`（phase 5 で `arliss_goal_approach_step` を呼ぶ、`out` に項目を足す）、`params/arliss_params.m`（`P.PWM` の 6〜8・10・11 行を `motor.cpp` の値で埋める、`P.goal.*` に `config.h` の GOAL_APPROACH 関係の値、`P.goalMode = 0`）
- Test: `tests/test_goal_approach.m`

**Interfaces:**
- Consumes: Task 2 の `arliss_cam_render/expose/auto_aec/to_raw/detect`、Task 1 の `arliss_sun_pos`。
- Produces:
  - `cs = arliss_cam_init(tMs)`；`[cs, line] = arliss_cam_step(cs, tMs, pose, sunAzEl, sweepReqCount, coneXMode, sweepMode, C)`：`tMs ≥ cs.nextFrameMs` のときだけ 1 枚撮る（400 ms ごと）。`sweepReqCount` が前回より増えたら SWEEP を始め、5 候補＋自動の 6 枚を順に撮って赤% 最大を採用・固定（自動を採用したら以後は毎フレーム自動の aec）。SWEEP 中は RED 行を出さない。`sweepMode = 2` のときだけ終了時に `swdCount` を 1 増やす。`line = [ratio flag coneX aec frameCount swdCount]`（aec は自動なら −1、`frameCount` は RED 行を出すたび +1）。
  - `[st, cmd, gdone] = arliss_goal_approach_step(st, sens, line, tMs, P)`：`phase_goal_approach.cpp` の状態 0〜5 の写し。`requestSweepAndWait` は `st.sweepReqCount` を +1 してモータ停止で待ち、`line` の `swdCount` が増えかつ `frameCount` が要求後に `CAM_FRESH_FRAMES`(2) 増えたら、または `CAM_SWEEP_WAIT_TIMEOUT_MS`(10000) で次の状態へ。`cmd` は `P.PWM` の行番号（MotorCmd）。`gdone`：0 継続、1 接触確定、2 タイムアウト。GNSS の状態は `arliss_navSteerCmd` を低速 PWM で使う（`phase_goal_approach.cpp` の NavigationPlus 呼び出しと同じ扱い。違いがあれば Ruling）。
  - `st = arliss_fsw_init(tMs, startPhase)`：`startPhase` 省略時 3。5 なら GOAL_APPROACH の onEnter から始まる。
  - `arliss_fsw_step` の `out` に足す（末尾）：`goalState, sweepReqCount, goalDone`。既存の項目の順番は変えない。
- [ ] **Step 1: テストを書く** `test_goal_approach.m`
  - `scriptedSequence` (V22)：`line` を台本で与える（最初 赤 0 → ROTATE、2 回目に赤 2%・coneX −0.3 → DRIVE で LEFT_ONLY、次に赤 25%・coneX 0 → CHARGE 5 s → CONTACT_CHECK で赤 30% → `gdone = 1`）。状態の順番と、`sweepMode = 1` 相当（swdCount が増えない）では各 SWEEP 待ちがちょうど 10 s。
  - `swdShortensWait` (V22, Review 4)：swdCount を増やし frameCount を 2 進めると 10 s より前に次へ。
  - `motorStopsWhileWaiting` (Review 4)：SWEEP 待ちの間 `cmd = 0`。
  - `sixRotationsThenGnss`：赤 0 のままで ROTATE 6 回の後 GNSS 状態、20 s で DETECT に戻る。
  - `timeoutAt40min`：赤 0 のまま `GOAL_APPROACH_TIMEOUT_MS` で `gdone = 2`。
  - `camSweepPicksMax` (Review 4)：`arliss_cam_step` に SWEEP 要求を出すと、6 フレームの間 RED 行が出ず（frameCount が増えない）、その後の aec が 6 候補の中で赤% 最大のもの。
  - `fswDefaultUnchanged` (Review 5)：`arliss_fsw_init(0)` から phase 3・4 の `arliss_fsw_step` の出力（既存の項目）が変更前と同じ（変更前の値をテストに固定）。
- [ ] **Step 2: 失敗を確認** → FAIL。
- [ ] **Step 3: 実装**。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。

### Task 5: モデルにつなぐ（カメラ・ぶつかり・ログ）

**Files:**
- Modify: `scripts/build_arliss_sim.m`（Camera サブシステム、FSW の入力 `cam` と出力幅、停止条件、ログ列）、`src/plant/arliss_plant_deriv.m`（ぶつかり）、`params/arliss_params.m`（`P.ROVER_FRONT_M = 0.15`、仮置きとコメント）、`scripts/arliss_sim_input.m`（引数 `opt`）、`scripts/arliss_sim_setup_ws.m`（`goalMode, coneXMode, sweepMode, startPhase, todStartH, camDate` の既定）、`scripts/arliss_postsim.m`（列を足す）
- Test: `tests/test_stage4_model.m`

**Interfaces:**
- Consumes: Task 4 の `arliss_cam_step`、`arliss_goal_approach_step`、`arliss_fsw_init(tMs, startPhase)`。
- Produces:
  - Camera サブシステム（サンプル 0.1 s、atomic）：入力 `pose = [x y psi]`（Plant から、Rate Transition）、FSW の `sweepReqCount`（1 ステップ遅らせる）。時刻から現地時刻 `todStartH + t/3600` → UTC → `arliss_sun_pos`。出力 `line`（6）。FSW へ Rate Transition。
  - 停止：`goalMode = 0` なら今までどおり phase ≥ 5 で停止。`goalMode = 1` なら `goalDone ≥ 1` で停止。
  - ぶつかり：`goalMode = 1` のとき、車体前端 `(x,y) + ROVER_FRONT_M·[sinψ cosψ]` がコーンの底（半径 0.15 m）の中にあり、速度がコーンの中心へ向かう成分を持つなら、その成分を 0 にする（回転・離れる向きは自由）。`goalMode = 0` では何もしない。
  - simlog に末尾の列 `goalState, coneRedRatio, coneX, camAec, contact` を足す（`contact` は前端がコーンの底に触れているか）。
  - `in = arliss_sim_input(headingMode, gnssSeed, calibSet, hdgSet, hdgSeed, start, opt)`：`opt` は struct（`goalMode, coneXMode, sweepMode, startPhase, todStartH, camDate`）。省略した項目は既定。
- [ ] **Step 1: テストを書く** `test_stage4_model.m`
  - `stage3Unchanged` (Review 5)：`arliss_sim_input(3,1,2,1,1)`、StopTime 300 s の simlog の既存 12 列が、変更前に保存した `tests/data/stage3_ref_300s.mat`（**Step 1 で変更前のモデルから作っておく**）と完全一致。
  - `endToEndContact` (V23)：`startPhase=5, goalMode=1`、コーンの 2 m 南・コーンが左 20° に見える向き、順光（太陽が背中側になる時刻・向き）→ `goalDone = 1`、最後の `contact = 1`、軌跡がコーンへ近づく（最後の距離 < 0.4 m）。
  - `cameraLinesArrive`：同じ実行で `coneRedRatio` が 0 より大きい値を持ち、`camAec` が 5 候補か −1。
  - `blockedAtCone`：前進だけ続けても、前端がコーンの中心から 0.15 m より内側に入らない。
- [ ] **Step 2: 失敗を確認** → FAIL（参照データは作られ、他は FAIL）。
- [ ] **Step 3: 実装 → `build_arliss_sim()` で作り直す**。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS（段階①〜③の 63 本を含む）。

### Task 6: 掃引・図・動画

**Files:**
- Modify: `scripts/run_stage3.m`（`R.endState(i,n) = [x y psi tEnd]` を保存）
- Create: `scripts/run_stage4.m`, `scripts/plot_stage4.m`, `scripts/make_stage4_video.m`
- Modify: `docs/2026-12-05-stage4-goal-approach-design.md`（末尾に「段階④の結果」）、`docs/plans/progress-stage4.md`
- Test: `tests/test_stage4_run.m`（`TestTags={'slow'}`）

**Interfaces:**
- Consumes: Task 5 の `arliss_sim_input(..., opt)`、simlog の新しい列、段階③の `out/stage3_R.mat`。
- Produces:
  - `M = run_stage4_map(dists, relAz, hours)`（`run_stage4.m` 内または別ファイル）：**静止の見え方の地図**（Q1a）。既定 距離 1:0.5:6 m、太陽とカメラの向きの差 0:15:345°、時刻 7:17 時。各点でコーンを正面に見て SWEEP（6 通り）の最大赤%・採用 aec・flag。走行しないので速い。
  - `R = run_stage4(which, N)`：`which` は `'q1'`（距離 3 m × 向き 0:45:315 × 時刻 {8,12,16}、走行あり）、`'q2'`（段階③の 45 本の `endState` から `startPhase=5`、時刻 = 打ち上げ時刻＋走行開始までの時間＋`tEnd`）、`'compare'`（q2 の組で `sweepMode=2`、`coneXMode=2` も回す）。各本の記録：接触確定、本当に触れたか（誤判定）、接触までの時間、SWEEP 待ちの合計時間、ROTATE 回数、GNSS に戻った回数、最初に flag=1 になった距離。
  - `plot_stage4(M, R)`：`out/stage4_map.png`（距離×太陽との角度の最大赤%、時刻ごと、flag の境界線）、`out/stage4_q1.png`、`out/stage4_q2.png`、`out/stage4_compare.png`。
  - `make_stage4_video(simlog, opt, file)`：simlog の位置・向き・aec から 0.4 s ごとに画像を作り直し、左に 3D（地面・コーン・影・太陽の向きの矢印・軌跡・ローバーの箱）、右に正しい向きのカメラ画像（赤画素を強調、赤%・coneX・状態・aec の文字）を並べて `VideoWriter('MPEG-4')`、10 fps（実時間の 4 倍）。
- [ ] **Step 1: テストを書く** `test_stage4_run.m`
  - `smallMapRuns` (V24)：`run_stage4_map([2 4], [0 180], [9 16])` が回り、`M` の大きさが 2×2×2、値が有限。
  - `smallQ2Runs` (V24)：段階③の結果から 1 本だけで `run_stage4('q2', 1)` が回り、記録の項目がそろう。
  - `videoWritten` (V24)：その 1 本で `out/stage4_test.mp4` ができ、`VideoReader` でフレーム数 > 0。
- [ ] **Step 2: 失敗を確認** → FAIL。
- [ ] **Step 3: 実装 → `run_stage3()` を回し直して `endState` を保存（約 21 分）→ 本番の掃引（map / q1 / q2 / compare）を回す → 代表の動画を 3 本（順光で成功、逆光で時間がかかる／失敗、`coneXMode=2`）作る**。
- [ ] **Step 4: 結果を設計書末尾に書く**：表（Q1 の地図の要約、Q2 の成功率・時間、比較）、分かったこと、再現できない所。
- [ ] **Step 5: 通ることを確認** `rt('tests')` → 全部 PASS。
