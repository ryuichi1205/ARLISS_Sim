# 段階① 走行の骨格 実装計画

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 本番1回目のCanSatが、ESCAPEからGNSS_RUNを経てGOAL_APPROACHへ移るまでの走行を、ARS-mainと同じ制御則で再現するSimulinkモデルを作る。

**Architecture:** ロジックはすべて codegen 対応の MATLAB 関数（`src/`）に書き、単体テストで本番ログと照合する。Simulinkモデルは `scripts/build_arliss_sim.m` でプログラム的に組み立て、MATLAB Function ブロックからその関数を呼ぶ。こうすると、関数の単体テストと閉ループのシミュレーションで同じコードを使える。状態機械は Stateflow を使わず、状態を構造体として入力・出力でやりとりする関数で書く。

**Tech Stack:** MATLAB / Simulink R2026b、matlab.unittest。Stateflow・Navigation・Simscape は使わない。

**Spec:** `%USERPROFILE%\Documents\MATLAB\share\ARLISS_Sim\docs\2026-12-02-stage1-driving-design.md`

## Global Constraints

- ルート: `%USERPROFILE%\Documents\MATLAB\share\ARLISS_Sim\`。以下のパスはすべてここからの相対パス。
- 既存の `CanSat_Control_Model25b_Old.slx` は変更しない。
- 本番1回目の版の定数（config.h `7c5332c` ＋本番ゴール座標）:
  `GOAL_LAT=40.8830334`, `GOAL_LNG=-119.14747835`, `HEADING_TOL_DEG=9.0`, `HEADING_BIAS_CORRECTION_DEG=14.0`, `GOAL_SWITCH_DIST_M=3.0`, `GOAL_NEAR_CONFIRM_MS=3000`, `ESCAPE_RUN_MS=10000`。
  PWM（左, 右）: FWD (255,255), BWD (−255,−255), LEFT (200,255), RIGHT (255,200), STOP (0,0)。
- 列挙の数値は本番と同じ: MotorCmd `STOP=0, FORWARD=1, BACKWARD=2, LEFT=3, RIGHT=4`。PhaseId `ESCAPE=3, GNSS_RUN=4, GOAL_APPROACH=5`。
- 制御周期 `Ts_ctrl=0.011` s、GNSS更新 1 Hz、バッテリ 12.0 V 一定、偏角 12.85°（東偏。磁北方位 = 真方位 − 12.85）。
- 座標: 平面の `x`=東[m]、`y`=北[m]（ゴール基準）。向き `psi` はコンパス方位（北=0、時計回り正）[deg]。角速度 `r` は右回りが負、を本番の gyroZ の符号に合わせる（ログ上 RIGHT 指令で gyroZ 中央値 −38°/s）。
- lat/lng と時刻はすべて double で扱う（single 禁止）。時刻はシミュレーション時間 [s] を `tMs = floor(t*1000)` の double で渡す。
- 物理パラメータの初期値: タイヤ半径 `r_w=0.070` m、トレッド `W=0.20` m、走行時質量 `m=0.90` kg（打上げ時 1050 g からパラシュート等を除いた仮置き）。
- モータ Pololu #3230: 減速比 74.83、12 V、無負荷 100 rpm・80 mA、ストール 1.8 A・8.5 kgf·cm。
- この作業フォルダは git 管理外。各タスクの最後は「テストを流して全部通る」で区切り、コミットはしない。
- テストの実行: MATLAB で `cd ARLISS_Sim; startup; runtests('tests')`（個別は `runtests('tests/test_xxx.m')`）。

## Review Focus

1. heading の再生で 359°→1° をまたぐ補間 → 180° 付近を経由せず、角度として正しくつながること（Task 5 にテスト）。
2. lat/lng が single に落ちる → 1e-6° の差（約0.1 m）が消えてゴール3m判定が壊れる。Bus と MATLAB Function の入出力が double であること（Task 6 にテスト）。
3. GNSS のサンプル＆ホールド → 1秒間同じ値が続くこと。3秒連続判定が「GNSS 3回」ではなく「時刻 3000 ms」で数えられること（Task 3 にテスト）。
4. フェーズ遷移の瞬間 → その周期のモータ指令が STOP になること（本番の enterPhase と同じ）（Task 3 にテスト）。
5. 3時間ぶんのシミュレーション → 実時間で数分程度で終わること。終わらなければ固定ステップ幅を見直す（Task 6 の検証ステップ）。

---

### Task 1: フォルダ・パラメータ・本番ログの切り出し

**Files:**
- Create: `startup.m`（`src`, `params`, `scripts` をパスに追加）
- Create: `params/arliss_params.m`
- Create: `scripts/extract_flight1.m`
- Create: `data/flight1_run.mat`（スクリプトが生成）
- Test: `tests/test_params.m`

**Interfaces:**
- Produces: `P = arliss_params()` は struct を返す。フィールド名は `P.GOAL_LAT, P.GOAL_LNG, P.HEADING_TOL_DEG, P.HEADING_BIAS_CORRECTION_DEG, P.GOAL_SWITCH_DIST_M, P.GOAL_NEAR_CONFIRM_MS, P.ESCAPE_RUN_MS, P.PWM` （5×2 double。行番号 = MotorCmd+1、列 = [左 右]）, `P.Ts_ctrl, P.Vbatt, P.declination_deg, P.r_w, P.W, P.m, P.motor`（struct: `gear, V_rated, rpm_noload, I_noload, I_stall, T_stall_Nm`）, `P.k_v, P.k_yaw`（Task 4 で合わせ込む。初期値 1.0）, `P.gnss`（struct: `sigma_m, tau_s`。Task 5 で合わせ込む。初期値 1.5, 30）。
- Produces: `data/flight1_run.mat` の中の table `L`（列: `timeMs, phase, lat, lng, heading, gyroZ, motorCmd`。phase≥3 の行だけ）と、struct `init`（`lat0, lng0, psi0_deg, t0Ms`）。

- [ ] **Step 1: テストを書く** — `test_params.m`: `P.PWM(4,:)` が `[200 255]`、`P.PWM(5,:)` が `[255 200]`。`P.GOAL_LAT == 40.8830334`。`P.motor.T_stall_Nm` が 8.5×0.0980665 に 1e-9 以内で一致。`flight1_run.mat` を読み込み、`L.phase` の最小値が 3、最初の行の `phase==3`。`init` の開始点からゴールまでの `distanceM` が 4112 ± 5 m（Task 2 の関数を使うので、このアサーションは Task 2 の後で通る。今は `assumeTrue(exist('arliss_distanceM','file')==2)` で飛ばす）。
- [ ] **Step 2: 実行して失敗を確認** — `runtests('tests/test_params.m')` → 関数が無いため FAIL。
- [ ] **Step 3: 実装** — `arliss_params.m` は Global Constraints の値をそのまま入れる。`extract_flight1.m` は `%USERPROFILE%\Downloads\1回目本番.CSV` を `readtable`（`SelectedVariableNames` で7列だけ）で読み、phase≥3 を残して保存する。`init.psi0_deg` は、ESCAPE 区間（phase==3）の最初と最後の GNSS 位置から求めた進行方位（真方位）。
- [ ] **Step 4: 実行して通ることを確認** — `runtests('tests/test_params.m')` → PASS（距離のアサーションは Incomplete）。

---

### Task 2: navigation（本番 navigation.cpp の写し）

**Files:**
- Create: `src/fsw/arliss_distanceM.m`, `src/fsw/arliss_bearingDeg.m`, `src/fsw/arliss_wrap180.m`, `src/fsw/arliss_navSteerCmd.m`
- Test: `tests/test_navigation.m`

**Interfaces:**
- Produces: `d = arliss_distanceM(lat1,lng1,lat2,lng2)`（double [m]、平面近似。R=6371000）、`b = arliss_bearingDeg(lat1,lng1,lat2,lng2)`（[0,360)）、`a = arliss_wrap180(a)`、`[cmd, diff] = arliss_navSteerCmd(lat,lng,gpsValid,heading,goalLat,goalLng,P)`（cmd は 0〜4 の double、diff [deg]）。すべて `%#codegen`。

- [ ] **Step 1: テストを書く** — 
  - `arliss_wrap180(190) == -170`、`arliss_wrap180(-190) == 170`、`arliss_wrap180(180) == 180`（本番の `while (a > 180)` なので 180 はそのまま）。
  - 真北に1e-4°離れた点: `arliss_bearingDeg(40,−119,40.0001,−119)` が 0 に 1e-6 以内、距離が 11.12 ± 0.01 m。
  - 判定の順序と境界: `gpsValid=false` なら diff が 50 でも cmd=0。diff がちょうど +9 → FORWARD(1)、+9.01 → RIGHT(4)、−9.01 → LEFT(3)。テストでは heading = target − bias − diff となるように組み立てる。
- [ ] **Step 2: 実行して失敗を確認** → FAIL。
- [ ] **Step 3: 実装** — 本番 `navigation.cpp` の式・判定順をそのまま写す（`heading_corrected = heading + HEADING_BIAS_CORRECTION_DEG`、`diff = wrap180(target − heading_corrected)`、`gpsValid==false → STOP` を最初に判定）。
- [ ] **Step 4: 実行して通ることを確認** — `runtests('tests/test_navigation.m')` と `test_params.m`（距離 4112±5 m が通る）→ PASS。

---

### Task 3: フライトソフトの1周期（フェーズ遷移＋GNSS_RUN＋モータ表）と検証V1

**Files:**
- Create: `src/fsw/arliss_fsw_init.m`, `src/fsw/arliss_fsw_step.m`
- Test: `tests/test_fsw_step.m`, `tests/test_v1_replay.m`

**Interfaces:**
- Consumes: Task 2 の関数、`P`。
- Produces: `st = arliss_fsw_init(tMs)`（struct: `phase=3, phaseStartMs=tMs, nearActive=false, nearStartMs=0`）。`[st, out] = arliss_fsw_step(st, sens, tMs, P)`。`sens` は struct（`lat, lng, gpsValid, heading, gyroZ`）。`out` は struct（`motorCmd, pwmL, pwmR, phase, headingDiff, distToGoal`）。

- [ ] **Step 1: テストを書く**（`test_fsw_step.m`）
  - ESCAPE: tMs=0 で開始し、9989 ms までは motorCmd=1（FORWARD）、10000 ms の周期で phase=4 に遷移し、その周期の motorCmd=0（遷移時 STOP）。次の周期から navSteerCmd の値。
  - 3秒判定（時刻基準）: ゴールから 2 m の位置を、GNSS ホールドを模して 1 秒ごとにしか変えない入力で与え、11 ms 刻みで回す。進入から 2999 ms では phase=4、3000 ms 以上で phase=5。途中で 1 周期だけ 4 m に出すと計時がリセットされる。
  - `gpsValid=false` の間は near にならない（計時リセット）。
  - phase=5 では motorCmd=0 を出し続ける（段階①のスタブ）。
- [ ] **Step 2: 実行して失敗を確認** → FAIL。
- [ ] **Step 3: 実装** — `auto.cpp` の switch（run → isDone → enterPhase）と `phase_gnss_run.cpp`（7c5332c 版：較正シーケンスなし）、`phase_escape.cpp`、`motor.cpp` の表を写す。isDone が true の周期は、その周期の run の指令を STOP で上書きする（enterPhase が motorDrive(STOP) を呼ぶのと同じ）。
- [ ] **Step 4: 実行して通ることを確認** → PASS。
- [ ] **Step 5: 検証V1のテストを書く**（`test_v1_replay.m`）— `flight1_run.mat` の phase==4 の行について、ログの `lat, lng, heading`（gpsValid は `lat~=0`）を `arliss_navSteerCmd` に入れ、出力 cmd とログの `motorCmd` の一致率が **0.99 以上**。一致率も `fprintf` で表示する。
- [ ] **Step 6: 実行して通ることを確認** — `runtests('tests/test_v1_replay.m')` → PASS（一致率を報告に書く）。0.99 未満なら、不一致の行を10件表示して、境界（ちょうど ±9）か heading の丸めかを調べる。定数は変えない。

---

### Task 4: モータと車体（プラント）＋検証V2

**Files:**
- Create: `src/plant/arliss_motor_consts.m`, `src/plant/arliss_plant_deriv.m`
- Create: `scripts/analyze_flight1_turns.m`（ログから目標値を出す）
- Create: `scripts/fit_plant.m`（`P.k_v`, `P.k_yaw` を決めて表示。値は `arliss_params.m` に手で書き戻す）
- Test: `tests/test_plant.m`, `tests/test_v2_plant.m`

**Interfaces:**
- Produces: `M = arliss_motor_consts(P.motor)`（struct: `R` [Ω], `Ke` [V·s/rad, モータ軸], `Kt` [N·m/A], `T_fric` [N·m]）。`dx = arliss_plant_deriv(x, pwmL, pwmR, P, M)`、状態 `x = [x_m; y_m; psi_deg; wL; wR]`（wL, wR は出力軸の角速度 [rad/s]）。出力として使う量: 車速 `v = P.k_v * P.r_w*(wL+wR)/2`、角速度 `r_dps = -P.k_yaw * rad2deg(P.r_w*(wL−wR)/P.W)`（右回りが負。psi の微分は −r_dps）。

- [ ] **Step 1: テストを書く**（`test_plant.m`）
  - モータ定数: 12 V・無負荷で出力軸 100 rpm（±1%）、ストール時トルク 8.5 kgf·cm（±1%）、ストール電流 1.8 A。
  - pwm=(255,255) で 20 秒積分すると、psi が変わらず（|Δpsi|<0.1°）、北向き（psi=0）なら y だけ増える。
  - pwm=(255,200)（RIGHT）で r_dps < 0、psi が増える。pwm=(200,255) で逆。
  - pwm=(0,0) で速度が 0 に減衰する。
- [ ] **Step 2: 実行して失敗を確認** → FAIL。
- [ ] **Step 3: 実装** — 1輪あたり: 電流 `i = (V − Ke·ω·gear)/R`（V = pwm/255·Vbatt）、出力軸トルク `T = gear·(Kt·i − T_fric)`、`J_eq·dω/dt = T − T_roll`。`J_eq = (m/2)·r_w²`、`T_roll` は転がり抵抗（係数 0.05 の仮置き × m·g/2 × r_w）。インダクタンスは無視。`R = V_rated/I_stall`、`Ke`・`T_fric` は無負荷条件、`Kt` はストールトルクから求める。
- [ ] **Step 4: 実行して通ることを確認** → PASS。
- [ ] **Step 5: ログの目標値を出す** — `analyze_flight1_turns.m`: phase==4 で、同じ指令が 2 秒以上続いた区間の中央 1 秒だけを使い、指令ごとの GNSS 速度の中央値と gyroZ の中央値を表示する。期待値の目安: FORWARD 0.80 m/s、LEFT 0.75、RIGHT 0.72、RIGHT の gyroZ −38°/s。**LEFT の gyroZ の目標値は、RIGHT の絶対値と同じ +|RIGHT| とする**（左右の PWM が対称なため。ログの非対称は heading 振動による指令の切り替わりの影響とみて、段階②で扱う）。この判断と、分析で出た LEFT の値を設計書の 7章に追記する。
- [ ] **Step 6: 検証V2のテストを書く**（`test_v2_plant.m`）— 各指令の PWM で 20 秒積分した定常値が、Step 5 の目標値に ±10% 以内: FORWARD・LEFT・RIGHT の速度、RIGHT の r_dps、LEFT の r_dps。
- [ ] **Step 7: 合わせ込み** — `fit_plant.m` で `k_v`（FORWARD 速度に合わせる）と `k_yaw`（RIGHT の角速度に合わせる）を決め、`arliss_params.m` に書く。
- [ ] **Step 8: 実行して通ることを確認** — `runtests('tests')` → 全部 PASS。

---

### Task 5: センサ（GNSS 1 Hz ＋誤差、heading 理想/ログ再生）

**Files:**
- Create: `src/sensors/arliss_xy2latlng.m`, `src/sensors/arliss_gnss_step.m`, `src/sensors/arliss_heading_ideal.m`, `src/sensors/arliss_heading_replay.m`
- Create: `scripts/fit_gnss_noise.m`（`ARS-main/gnss_field_data_recovered/*.csv` の `east_m, north_m` から求める）
- Test: `tests/test_sensors.m`

**Interfaces:**
- Produces: `[lat,lng] = arliss_xy2latlng(x,y,P)`（ゴール基準の平面 → 緯度経度。`arliss_distanceM` と往復で 0.01 m 以内に戻る式にする）。`[gs, meas] = arliss_gnss_step(gs, x, y, tMs, P, randn2)`（gs は内部状態 struct: `lastFixMs, ex, ey, lat, lng`。1000 ms ごとに誤差を1次マルコフで更新して測位を出し、それ以外は前回値を保持。`meas` は `lat, lng, gpsValid=true`。乱数は呼び出し側から 2 要素で渡す）。`h = arliss_heading_ideal(psi_deg, P)`（磁北方位 = mod(psi − declination, 360)）。`h = arliss_heading_replay(tMs, Lt, Lh)`（ログの時刻と heading の表から引く。角度として補間）。

- [ ] **Step 1: テストを書く**
  - `xy2latlng` の往復: ゴールから東 1000 m・北 −500 m の点を変換し、`arliss_distanceM` でゴールとの距離を計算すると 1118.03 ± 0.05 m。
  - GNSS: 2.5 秒間 11 ms 刻みで呼ぶと、測位の更新は 0, 1000, 2000 ms の 3 回だけで、その間は値が完全に同じ。σ=0 のとき測位は真値と 1e-9° 以内で一致。
  - GNSS 誤差の統計: σ=1.5, τ=30 で 10 万秒ぶん回すと、東・北の誤差の標準偏差がそれぞれ 1.5 ± 0.15 m。
  - heading 理想: psi=0 → 347.15、psi=12.85 → 0。
  - heading 再生の折り返し: ログ (t=0, 359°), (t=100, 1°) の中間 t=50 → 0（または 360）に 1e-6 以内。180 にならない。
- [ ] **Step 2: 実行して失敗を確認** → FAIL。
- [ ] **Step 3: 実装** — 1次マルコフ: `e_k = a·e_{k−1} + σ·sqrt(1−a²)·n`、`a = exp(−1/τ)`。heading 再生は sin/cos を線形補間して atan2 で戻す。
- [ ] **Step 4: 実行して通ることを確認** → PASS。
- [ ] **Step 5: 誤差を合わせ込む** — `fit_gnss_noise.m` で 4 ファイルの `east_m, north_m` から平均を引いた σ（東西・南北の平均）と、自己相関が 1/e になる時間 τ を求めて表示し、`arliss_params.m` の `P.gnss` に書く。`runtests('tests')` → 全部 PASS。

---

### Task 6: Simulinkモデルの組み立て

**Files:**
- Create: `scripts/build_arliss_sim.m`（`ARLISS_Sim.slx` を毎回作り直す）
- Create: `ARLISS_Sim.slx`（生成物）
- Test: `tests/test_model.m`

**Interfaces:**
- Consumes: Task 2〜5 の関数、`P`、`flight1_run.mat`。
- Produces: モデル `ARLISS_Sim`。トップに 4 つのサブシステム `FlightSoftware`, `Sensors`, `Plant`, `Logger`。ワークスペース変数 `P`, `init`, `L` を使う。モデル引数（`Simulink.SimulationInput` の変数で切り替える）: `headingMode`（1=理想, 2=ログ再生）、`gnssSeed`。ログ出力は `out.simlog`（To Workspace。列は `timeMs, phase, lat, lng, heading, gyroZ, motorCmd, x, y, psi`）。phase が 5 になったら Stop Simulation で止まる。
- 構成: ソルバは固定ステップ ode3、基本ステップ 0.001 s。`FlightSoftware` は MATLAB Function（`arliss_fsw_step` を persistent の st で呼ぶ）を 0.011 s で実行。`Sensors` は MATLAB Function（GNSS は 0.011 s で呼び、内部で 1 Hz に間引く。乱数は Random Number ブロックではなく、`gnssSeed` で初期化した MATLAB 側の乱数状態から作る）。`Plant` は MATLAB Function（`arliss_plant_deriv`）＋ Integrator（初期値 `[x0; y0; init.psi0_deg; 0; 0]`。x0, y0 は init の lat/lng をゴール基準の平面に直したもの）。レート間は Rate Transition。lat/lng/時刻の信号はすべて double。

- [ ] **Step 1: テストを書く**（`test_model.m`）
  - `build_arliss_sim` 後にモデルが更新（コンパイル）できる。
  - lat, lng の信号のデータ型が double（`CompiledPortDataTypes` で確認）。
  - 60 秒シミュレーション（headingMode=1）: 最初の 10 秒は phase=3 で motorCmd=1、10.0〜10.011 s で phase=4。60 秒時点で、初期位置からの移動距離が 40〜50 m（0.8 m/s 前後）。
- [ ] **Step 2: 実行して失敗を確認** → FAIL。
- [ ] **Step 3: 実装** — 上の構成で組む。配置はブロックが重ならない程度でよい（後で整理する）。
- [ ] **Step 4: 実行して通ることを確認** — `runtests('tests/test_model.m')` → PASS。
- [ ] **Step 5: 計算時間を確認** — headingMode=1、StopTime=3600 s で `tic/toc`。10分を超えたら、まず SimulationMode を accelerator に、それでも遅ければ基本ステップを 0.005 s に上げ、Task 6 のテストが通ることを再確認する。かかった時間を記録する。

---

### Task 7: 閉ループ検証V3・V4と作図

**Files:**
- Create: `scripts/run_stage1.m`（V3・V4 を回し、図を `out/` に保存）
- Create: `scripts/plot_vs_log.m`
- Test: `tests/test_v3_v4.m`

**Interfaces:**
- Consumes: Task 6 のモデル、`L`, `init`。
- Produces: `plot_vs_log(simlog, L, P)` は figure ハンドルを返す。図は (1) 軌跡（ゴール基準の東・北 [m]。シミュレーション・本番ログ・ゴール・開始点）、(2) ゴール距離の時間変化、(3) 指令の割合の棒グラフ（シミュレーション vs ログ）。

- [ ] **Step 1: テストを書く**（`test_v3_v4.m`。時間がかかるので `TestTags={'slow'}` を付ける）
  - V3（headingMode=1、StopTime=3 h）: phase=5 に到達する。到達時刻が 4112/0.80 s の 0.8〜1.5 倍。到達時の GNSS 距離が 3 m 以下。
  - V4（headingMode=2、StopTime=ログの GNSS_RUN の長さ）: phase=5 に到達しない。終了時の位置が、開始点より西へ 500 m 以上（本番ログも西へ約 1 km 進んでいる）。
- [ ] **Step 2: 実行して失敗を確認** → FAIL（スクリプトが無い）。
- [ ] **Step 3: 実装** — `run_stage1.m` は `Simulink.SimulationInput` で 2 本回し、`plot_vs_log` で図を作って `out/stage1_v3.png`, `out/stage1_v4.png` に保存する。
- [ ] **Step 4: 実行して通ることを確認** — `runtests('tests','Tag','slow')` と `runtests('tests')` → 全部 PASS。図を開いて、V4 の軌跡が本番ログと同じ方向に逸れていることを目で確認し、結果（一致率・合わせ込んだ値・到達時間・計算時間）を設計書の末尾に「段階①の結果」として追記する。
