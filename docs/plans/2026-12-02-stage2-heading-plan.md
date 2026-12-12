# 段階② BNO055 heading モデルと定期較正シーケンス Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** ARLISS_Sim に「初期ずれ＋坂＋跳び」の heading モデルと 9/16 以降の定期較正シーケンスを入れ、較正あり／なし × 跳び 本番並み／デバッグ並み を比べられるようにする。

**Architecture:** 段階①と同じく、codegen 対応の MATLAB 関数（`src/`）を MATLAB Function ブロックから呼ぶ。条件の切替（較正の組・heading の組）は Constant ブロック経由の整数 ID で関数に渡し、関数内で `arliss_params_set` が P を書き換える。FSW の `reinitPulse` を Unit Delay 経由で Sensors に戻す。

**Tech Stack:** MATLAB / Simulink（R2025b）、matlab.unittest。ツールボックス追加なし（Statistics Toolbox 無し：`corr` は使えない。`prctile`/`iqr` は動作確認済み）。

**Spec:** `docs/2026-12-02-stage2-heading-design.md`（段階①は `docs/2026-12-02-stage1-driving-design.md`）

## Global Constraints

- 元モデル `CanSat_Control_Model25b_Old.slx` は触らない。
- 段階①のテスト（`rt('tests')` → 33 passed）は全タスクの後でも全部通る。`calibSet=0`（off）では FSW の出力が段階①と同一。
- MotorCmd：STOP=0, FORWARD=1, BACKWARD=2, LEFT=3, RIGHT=4, PIVOT=5, PIVOT_LEFT=9。PIVOT の PWM は [255 −255]、PIVOT_LEFT は [−255 255]。6〜8 は 0/0。
- 較正 config 値（config.h）：DRIVE 10000 ms, REINIT 有効, GYRO 30000 ms, TURN_COUNT 16, TURN_DEG 90, TURN_TIMEOUT 20000 ms, BACK 3000 ms。debug600 は DRIVE のみ 600000 ms。REINIT の停止 3400 ms。
- heading の組：debug＝b0max 15, d 0.03〜0.15 °/s, λ 5 回/分, τJ 0.11 s ／ flight1＝λ 105 回/分（他は同じ）。跳び幅 |A| は一様 [60, 180]°。
- その場旋回のヨー角速度の目標：415 °/s（±10%）。
- 制御周期 Ts = 0.011 s。乱数は Random Number / Uniform Random Number ブロック（シード指定）から入力で渡す。MATLAB Function 内で rand/randn を呼ばない。
- 表示・コメントは日本語。git 管理外なのでコミットはしない。進捗は `docs/plans/progress-stage2.md` に記録する。

## Review Focus

1. DRIVING→REINIT は**同じループ内**で REINIT 処理に落ちる（実機の if 連鎖どおり）。GYRO→TURNING の切替ステップは STOP。
2. `reinitPulse` は REINIT に入ったステップだけ 1。REINIT 中ずっと 1 にしない（heading モデルの引き直しは 1 回だけ）。
3. TURNING で回れない（gyroZ≈0）ときは 20 s で DRIVING に戻る（無限 PIVOT にならない）。
4. heading 出力は常に [0, 360)。坂が何周しても wrap される。
5. λ=0 なら跳びは一度も起きない。λ>0 でも偽状態中に正常→偽の判定をしない。

---

### Task 1: パラメータの組とその場旋回の合わせ込み

**Files:**
- Modify: `params/arliss_params.m`（PWM を 10 行に、`k_pivot`, `P.calib`, `P.hdg` を追加）
- Create: `params/arliss_params_set.m`
- Modify: `src/plant/arliss_plant_outputs.m`（左右逆回転のときヨーに `k_pivot` を掛ける）
- Test: `tests/test_stage2_params.m`

**Interfaces:**
- Produces: `P = arliss_params_set(P, calibId, hdgId)`。calibId 0=off, 1=config, 2=debug600。hdgId 1=debug, 2=flight1。
  `P.calib` のフィールド：`ENABLED`(logical), `REINIT_ENABLED`, `DRIVE_MS`, `REINIT_MS`(3400), `GYRO_MS`, `TURN_COUNT`, `TURN_DEG`, `TURN_TIMEOUT_MS`, `BACK_MS`。
  `P.hdg` のフィールド：`b0max`, `dmin`, `dmax`, `lambda_pm`, `tauJ`, `Amin`(60), `Amax`(180)。
  `arliss_params()` の既定は calib=off, hdg=debug。全フィールドはどの ID でも同じ形（codegen）。
- `P.k_pivot`：その場旋回のヨー係数。

- [ ] **Step 1: テストを書く** `test_stage2_params.m`
  - `pwmRowsForPivot`: `P.PWM(6,:) == [255 -255]`, `P.PWM(10,:) == [-255 255]`, `P.PWM(7:9,:) == 0`, 行 1〜5 は段階①と同じ。
  - `calibSets`: id 0 → `ENABLED=false`; id 1 → DRIVE 10000, GYRO 30000, TURN_COUNT 16, TURN_DEG 90, TURN_TIMEOUT 20000, BACK 3000, REINIT_MS 3400; id 2 → DRIVE 600000、他は id 1 と同じ。
  - `hdgSets`: id 1 → lambda_pm 5; id 2 → lambda_pm 105; どちらも b0max 15, dmin 0.03, dmax 0.15, tauJ 0.11, Amin 60, Amax 180。
  - `pivotYawRateMatchesLog` (V8): `arliss_plant_deriv` を 1 ms Euler で 3 s、PWM [255 −255] → `arliss_plant_outputs` の r_dps が −415 ±10%。[−255 255] で +415 ±10%。
  - `differentialTurnUnchanged`: PWM [255 200] の定常 r_dps が段階①の値（−60.8 ±10%）のまま。
- [ ] **Step 2: 実行して失敗を確認** `rt('tests/test_stage2_params.m')` → FAIL（`arliss_params_set` 未定義、PWM 行数不足）。
- [ ] **Step 3: 実装**。`k_pivot` は 415 / （係数 1 のときの値 528.8）≒ 0.785 を初期値とし、テストで確認。`arliss_plant_outputs` では `wL*wR < 0` のときだけ r に `k_pivot` を掛ける。
- [ ] **Step 4: 実行して通ることを確認** `rt('tests')` → 全部 PASS（段階①の 33 本含む）。

### Task 2: heading モデル

**Files:**
- Create: `src/sensors/arliss_hdg_init.m`, `src/sensors/arliss_hdg_step.m`
- Test: `tests/test_hdg_model.m`

**Interfaces:**
- Consumes: `P.hdg`（Task 1）。
- Produces:
  - `hs = arliss_hdg_init()` → `drawn=false, b0=0, d=0, tSince=0, jumpOn=false, A=0`。
  - `[hs, err] = arliss_hdg_step(hs, reinit, u, Ts, H)`。`u` は [0,1) の一様乱数 5 個（列）。`err` [deg] は真の磁方位に足す量。
    - `~hs.drawn || reinit` なら引き直す：`b0 = H.b0max*(2*u(1)-1)`、`|d| = H.dmin + (H.dmax-H.dmin)*u(2)`、符号 `u(3)<0.5 → −`、`tSince=0`、`jumpOn=false`、`drawn=true`。その後このステップの err を計算する。
    - 跳び：`jumpOn` が false なら `u(4) < H.lambda_pm/60*Ts` で true にし、`A = s*(H.Amin + (H.Amax-H.Amin)*m)`（`s = u(5)<0.5 → −1 else +1`、`m = mod(2*u(5),1)`）。true なら `u(4) < Ts/H.tauJ` で false。引き直したステップは跳び判定をしない。
    - `err = b0 + d*tSince + (jumpOn)*A`。最後に `tSince += Ts`。
  - Sensors での使い方（Task 4）：`heading = mod(arliss_heading_ideal(psi,P) + err, 360)`。

- [ ] **Step 1: テストを書く** `test_hdg_model.m`（乱数は `rng(1); u = rand(5,N)` で作って渡す）
  - `rampWithinRanges` (V5): λ=0 にした H で 600 s 回す。`err(1)` が ±15 以内、`(err(end)-err(1))/600` の絶対値が [0.03, 0.15]。
  - `reinitRedraws` (V5): 300 s で reinit=1 を 1 ステップだけ立てる。その直後の err が ±15 以内に戻る。引き直し前後で b0 か d が変わる。reinit 以外のステップでは b0・d が変わらない。
  - `signVariesAcrossDraws`: 異なる u で 200 回 init→1 ステップ。d の正負がどちらも 30% 以上出る。
  - `noJumpsWhenLambdaZero` (Review 5): λ=0 で 10000 ステップ、jumpOn が一度も true にならない。
  - `jumpRateAndDwell` (V6): flight1 の H、坂を 0 にして（dmin=dmax=0, b0max=0）3600 s。正常→偽の回数/分 が 105 ±20%、偽の平均滞在が 0.11 s ±20%、|A| が全部 [60,180]。
- [ ] **Step 2: 失敗を確認** `rt('tests/test_hdg_model.m')` → FAIL（関数未定義）。
- [ ] **Step 3: 実装**（上の Interfaces どおり。`%#codegen`）。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。

### Task 3: 較正シーケンス（FSW）

**Files:**
- Modify: `src/fsw/arliss_fsw_init.m`（較正用フィールドを追加）
- Modify: `src/fsw/arliss_fsw_step.m`（GNSS_RUN に較正を追加、out に `reinitPulse`, `calibState`）
- Test: `tests/test_calib_seq.m`

**Interfaces:**
- Consumes: `P.calib`, `P.PWM`（Task 1）。
- Produces:
  - `st` に `calibState`（0 DRIVING,1 REINIT,2 GYRO,3 TURNING,4 BACKING）, `calibStateMs`, `turnDir`(0右/1左), `turnDoneCount`, `turnAccumDeg`, `turnLastMs`, `turnStartMs` を追加。GNSS_RUN の onEnter で DRIVING・`calibStateMs=tMs`・旋回状態を初期化。
  - `out.reinitPulse`（REINIT に入ったステップだけ 1）、`out.calibState`。
  - ロジックは `ARS-main/src/system/phase_gnss_run.cpp` の `run()` をそのまま写す。違いは REINIT だけ：実機はブロッキングするので、sim では REINIT に `REINIT_MS` 留まって STOP、満了で GYRO（`calibStateMs = 満了時刻`）。
  - `P.calib.ENABLED=false` のとき、出力は段階①と同一。

- [ ] **Step 1: テストを書く** `test_calib_seq.m`。FSW を 11 ms 刻みで直接回す小さな駆動関数をテスト内に書く（sens はゴールから遠い固定位置、gyroZ はテストが与える：PIVOT 中 ∓415、それ以外 0）。calibId=1。
  - `sequenceOrderAndDurations` (V7): GNSS_RUN 開始から DRIVING が 10 s → REINIT 3.4 s（cmd 0）→ GYRO 30 s（cmd 0）→ TURNING（右 PIVOT=5 が 16 回 → 左 PIVOT_LEFT=9 が 16 回、各回の切れ目で cmd 0 が 1 ステップ）→ BACKING 3 s（cmd 2）→ DRIVING。各時間は ±1 ステップ。
  - `reinitPulseOnce` (Review 2): 1 サイクルで reinitPulse=1 のステップがちょうど 1 個で、REINIT に入ったステップ。
  - `drivingToReinitSameStep` (Review 1): DRIVING 満了のステップで calibState=1 かつ cmd=0。
  - `turnTimeout` (Review 3): TURNING 中 gyroZ=0 にすると 20 s 後に DRIVING、その間 cmd=5。
  - `goalDuringCalib`: GYRO 中に位置をゴール 3 m 以内に置くと 3 s 後に phase 5。
  - `offEqualsStage1` (V9): calibId=0 で段階①と同じ入力列を与え、motorCmd 列が段階①の arliss_fsw_step の結果（テストで固定値として持つか、`test_fsw_step` のケースを再利用）と一致。加えて `rt('tests/test_v1_replay.m')` が通る。
- [ ] **Step 2: 失敗を確認** → FAIL（フィールド未定義）。
- [ ] **Step 3: 実装**。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。

### Task 4: Simulink への組み込み

**Files:**
- Modify: `scripts/build_arliss_sim.m`, `scripts/arliss_sim_setup_ws.m`, `scripts/arliss_sim_input.m`, `scripts/arliss_postsim.m`
- Modify: `tests/test_model.m`（列名変更に追従するだけ。判定は変えない）
- Test: `tests/test_model_stage2.m`

**Interfaces:**
- Consumes: Task 1〜3 の関数。
- Produces:
  - FSW 出力 9 要素 `[motorCmd pwmL pwmR phase headingDiff distToGoal tMs reinitPulse calibState]`。`fsw_step(sens, t, calibId)`。
  - Sensors：`sensors_step(x, t, nz, mode, hdgLog, reinit, u, hdgId)`。mode 3 で heading モデル。Uniform Random Number（5 要素, [0,1), Seed `hdgSeed+(0:4)*7`）。reinit は FSW 出力 8 を Unit Delay（初期値 0, Ts 0.011）経由。
  - ワークスペース変数 `calibSet`(既定 0), `hdgSet`(既定 1), `hdgSeed`(既定 1)。
  - `in = arliss_sim_input(headingMode, gnssSeed, calibSet, hdgSet, hdgSeed)`（後ろ 3 つは省略可、既定は上）。
  - simlog の列：`timeMs, phase, lat, lng, heading, gyroZ, motorCmd, calibState, hdgErr, x, y, psi`（hdgErr = heading − 理想 heading を ±180 に wrap）。
- [ ] **Step 1: テストを書く** `test_model_stage2.m`：`arliss_sim_input(3,1,1,1,1)`、StopTime 120 s。
  - `calibSequenceRunsInModel`: calibState が 0→1→2 の順に現れ、1 に入る時刻が GNSS_RUN 開始 +10 s（±0.2 s）。
  - `headingErrorResetsAtReinit`: REINIT 前後で hdgErr の坂の傾きが変わる（引き直し）ことを、REINIT 直後の |hdgErr| ≤ 15+(跳び無しのサンプル) で確認。跳びは hdgSet=1 で少ないので、跳びサンプルは |hdgErr| > 45 を除外して判定。
  - `stage1Unchanged` (V9): `rt('tests')` 全体で段階①の 33 本が通る（このファイルではなく Step 4 で確認）。
- [ ] **Step 2: 失敗を確認** → FAIL。
- [ ] **Step 3: 実装**。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。3 h（calibSet=1, mode 3）を 1 本回して計算時間を記録。

### Task 5: 比較の実行と結果

**Files:**
- Create: `scripts/run_stage2.m`, `scripts/plot_stage2.m`
- Test: `tests/test_stage2_compare.m`（`TestTags={'slow'}`）
- Modify: `docs/2026-12-02-stage2-heading-design.md`（末尾に「段階②の結果」）

**Interfaces:**
- Produces: `S = run_stage2(N, stopTimes)`。条件 4 つ：{calib off, hdg debug}, {off, flight1}, {config, debug}, {config, flight1}。各 N 本（hdgSeed=1..N, gnssSeed=hdgSeed）。`S(k).cond`, `S(k).reached`(1×N logical), `S(k).tReach`(NaN 可), `S(k).finalXY`(N×2), `S(k).wall`。StopTime 既定 11098 s（本番1回目の ESCAPE+GNSS_RUN）。
  `plot_stage2(S)` → 図 2 枚：(1) 条件ごとの最終位置散布（ゴール・開始点・本番1回目の終点を重ねる）、(2) 到達率と到達時間の棒。`out/stage2_final.png`, `out/stage2_rate.png`。

- [ ] **Step 1: テストを書く** `test_stage2_compare.m`（V10）：`S = run_stage2(2, 600)`。4 条件すべてに 2 本ずつ結果があり、`finalXY` が有限、図ファイルが 2 枚できる。
- [ ] **Step 2: 失敗を確認** → FAIL（関数未定義）。
- [ ] **Step 3: 実装**。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。
- [ ] **Step 5: 本番の比較を回す** `S = run_stage2(10)`（20〜30 分。バックグラウンドではなく MATLAB で実行）。図を見て、到達率・到達時間・本番1回目の終点との位置関係・計算時間を設計書末尾に「段階②の結果」として追記する。G4（本番条件で未到達が多数派か）の答えを一文で書く。
