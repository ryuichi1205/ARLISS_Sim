# 段階③ 風による着地点のばらつき Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 打ち上げ時刻と乱数から風→着地点→着地時の向きを決め、段階②の走行をその開始点から回して、到達率・到達時間を打ち上げ時刻ごとに比べる。

**Architecture:** 着地モデルは Simulink の外の MATLAB 関数（`src/landing/`）。開始点は `arliss_sim_input` の追加引数 `start` で渡し、`X0` を `setVariable` で差し替える。Simulink モデル本体は変えない。

**Tech Stack:** MATLAB / Simulink R2025b、matlab.unittest（Statistics Toolbox 無し）。

**Spec:** `docs/2026-12-03-stage3-landing-design.md`

## Global Constraints

- 射場 (40.875445, −119.123453)、本番1回目の着地点 (40.889813, −119.099471)、降下時間 463 s、基準の風下方位 52°。
- vBase：07:00 → 2.0、11:03（= 11.05 h）→ 5.6、15:00 → 14.0 m/s の区分線形、範囲外は端の値。
- 既定 gustFrac 0.2、dirSpread 30°。着地時の向きは一様 [0, 360)（真方位）。
- 走行の既定：headingMode 3、calibSet 2（600 s ごと）、hdgSet 1。StopTime 14400 s。
- 地球半径 6371000 m、平面換算は段階①の `arliss_xy2latlng` / `arliss_sim_setup_ws` と同じ式（中間緯度の cos）。
- 段階①②のテスト（`rt('tests')` → 54 passed）が全タスク後も全部通る。
- git 管理外。進捗は `docs/plans/progress-stage3.md`。表示・コメントは日本語。

## Review Focus

1. 11:03 ちょうど・乱れ 0 で本番1回目の着地点に戻る（射場・方位・距離の換算式が一致しているか）。
2. 時刻が範囲外（6:00、16:00）でも風速が端の値で止まる（外挿しない）。
3. `start` を省略したときに段階②の結果が 1 ビットも変わらない（X0 の作り方を共通化しても同じ値）。
4. 同じシードで同じ着地点、違うシードで違う着地点（乱数を関数の外から渡す）。
5. 4 h で着かない走行も最終位置・距離が正しく記録される（到達扱いにしない）。

---

### Task 1: 着地モデル

**Files:**
- Create: `src/landing/arliss_landing_params.m`, `src/landing/arliss_wind_base.m`, `src/landing/arliss_landing_point.m`, `src/landing/arliss_landing_draw.m`
- Modify: `startup.m`（`src/landing` をパスに追加）
- Test: `tests/test_landing.m`

**Interfaces:**
- Produces:
  - `LP = arliss_landing_params()`：`siteLat, siteLng, tDescent(463), windToDeg0(52), hourKnots([7 11.05 15]), speedKnots([2 5.6 14]), gustFrac(0.2), dirSpread(30)`。
  - `v = arliss_wind_base(hourLocal, LP)`：区分線形、範囲外は端の値。
  - `L = arliss_landing_point(hourLocal, u, LP)`：`u` は [0,1) の 3 個（1: 乱れ, 2: 風向, 3: 着地の向き）。`gust = gustFrac*(2u1−1)`、`dDir = dirSpread*(2u2−1)`、`psi0 = 360*u3`。返り値 `L.lat, L.lng, L.psi0, L.windSpeed, L.windToDeg, L.driftM`。u = [0.5 0.5 x] で乱れ・風向ずれ 0。
  - `L = arliss_landing_draw(hourLocal, seed, LP)`：`RandStream('twister','Seed',seed)` で u を作って `arliss_landing_point` を呼ぶ。
- [ ] **Step 1: テストを書く** `test_landing.m`
  - `flight1LandingReproduced` (V11)：`arliss_landing_point(11.05, [0.5 0.5 0], LP)` が本番1回目の着地点から 100 m 以内（`arliss_distanceM`）。
  - `distanceToGoalAtEnds` (V12)：同じく 7.0 h → ゴールまで 2.8 km、15.0 h → 7.8 km（±0.2 km）。
  - `windBaseClampsOutside` (Review 2)：6.0 h → 2.0、16.0 h → 14.0、11.05 h → 5.6。
  - `randomRanges` (V13)：シード 1〜200 で windSpeed/vBase ∈ [0.8, 1.2]、windToDeg ∈ [22, 82]、psi0 ∈ [0, 360)。
  - `seedReproducible` (V13, Review 4)：同じシードで同じ lat/lng/psi0、シード 1 と 2 で異なる。
- [ ] **Step 2: 失敗を確認** `rt('tests/test_landing.m')` → FAIL（関数未定義）。
- [ ] **Step 3: 実装**。方位 β の向きに `d` [m] 進めた点は `dn = d cosβ, de = d sinβ`、`lat = siteLat + dn/R·180/π`、`lng = siteLng + de/(R cos(siteLat))·180/π`。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。

### Task 2: 開始点を走行に渡す

**Files:**
- Create: `scripts/arliss_start_X0.m`
- Modify: `scripts/arliss_sim_setup_ws.m`（X0 計算を `arliss_start_X0` に置き換え）、`scripts/arliss_sim_input.m`（6 番目の引数 `start`）
- Test: `tests/test_start_override.m`

**Interfaces:**
- Consumes: Task 1 の `L`（lat, lng, psi0）を `start` として使える。
- Produces:
  - `X0 = arliss_start_X0(lat, lng, psi0, P)` → `[x0; y0; psi0; 0; 0]`（今の setup_ws と同じ式）。
  - `in = arliss_sim_input(headingMode, gnssSeed, calibSet, hdgSet, hdgSeed, start)`：`start` があれば `setVariable('X0', arliss_start_X0(start.lat, start.lng, start.psi0, P))`。無ければ何もしない（setup_ws の X0 を使う）。
- [ ] **Step 1: テストを書く** `test_start_override.m`
  - `omittedStartUnchanged` (V14, Review 3)：`arliss_sim_input(3,1,2,1,1)` と、本番1回目の init（lat0, lng0, psi0_deg）を start に渡したもの、StopTime 120 s の simlog が完全一致。
  - `startMovesInitialPosition`：start を (着地モデル 15:00 の点, psi0=90) にすると、simlog の最初の x, y が `arliss_start_X0` の値（±1 m）で、ESCAPE 中の psi が 90 付近（±5°）。
- [ ] **Step 2: 失敗を確認** → FAIL（引数が多すぎる）。
- [ ] **Step 3: 実装**。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。

### Task 3: 打ち上げ時刻の掃引と結果

**Files:**
- Create: `scripts/run_stage3.m`, `scripts/plot_stage3.m`
- Test: `tests/test_stage3_run.m`（`TestTags={'slow'}`）
- Modify: `docs/2026-12-03-stage3-landing-design.md`（末尾に「段階③の結果」）

**Interfaces:**
- Produces:
  - `R = run_stage3(hours, N, stopTime, calibSet)`。既定 hours=7:15、N=5、stopTime=14400、calibSet=2。
    各 (時刻 i, シード n) で `L = arliss_landing_draw(hours(i), n, LP)`、`arliss_sim_input(3, n, calibSet, 1, n, L)`。
    `R.hours`、`R.land(i,n)`（L の構造体配列）、`R.dist0(i,n)` [m]（着地点→ゴール）、`R.reached(i,n)`、`R.tReach(i,n)`（未到達 NaN）[s]、`R.distEnd(i,n)` [m]、`R.wall(i,n)`。最後に `plot_stage3(R)`。
  - `plot_stage3(R)` → `out/stage3_map.png`（射場・ゴール・本番1回目の着地点・各着地点を時刻で色分け、未到達は ×）、`out/stage3_rate.png`（時刻ごとの到達率・到達時間・着地距離）。
- [ ] **Step 1: テストを書く** `test_stage3_run.m`（V15）：`R = run_stage3([7 15], 1, 300)`。`size(R.reached) == [2 1]`、`R.dist0` が有限で 15 時 > 7 時、`R.distEnd` が有限、図 2 枚ができる。
- [ ] **Step 2: 失敗を確認** → FAIL。
- [ ] **Step 3: 実装**。
- [ ] **Step 4: 通ることを確認** `rt('tests')` → 全部 PASS。
- [ ] **Step 5: 本番の掃引** `R = run_stage3()`（45 本、30〜40 分。MATLAB ツールの時間制限を超える場合は時刻ごとに分けて回し、まとめて `plot_stage3`）。`out/stage3_R.mat` に保存。図を見て、時刻ごとの到達率・到達時間・着地距離と計算時間を設計書末尾に「段階③の結果」として追記する。
