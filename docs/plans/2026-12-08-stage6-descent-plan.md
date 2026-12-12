# 段階⑥ 降下・着地 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 放出（頂点のあと GNSS が戻った最初の点）から、降下 → 着地 → WAIT/DESCENT/DEPLOY → 走行 → ゴール接触までを、ARLISS_Sim の 1 回の実行で通す。

**Architecture:** Plant に高さ `h` の積分器を 1 つ足す。`h > 0` の間は「落ちる速さ（空気の濃さ）＋高さごとの風」で動き、`h ≤ 0` で今の走行の式に切り替わる。フライトソフトに phase 0・1・2（タイマーだけ）を足す。既定（`flightMode = 0`、`H0 = 0`、`startPhase = 3`）では今までと同じ式だけが呼ばれる。

**Tech Stack:** MATLAB / Simulink（固定刻み ode3、1 ms）、Simulink 3D Animation（sim3d）。テストは `rt('tests')`。

**Spec:** `docs/2026-12-08-stage6-descent-design.md`

## Global Constraints

- 既定の設定で、今ある 111 本のテストがそのまま通る。走行の結果（simlog の今ある 17 列）が 1 行も変わらない。
- git は無い（段階①〜⑤と同じ）。コミットの代わりに、タスクごとに `rt('tests')` の結果を `docs/plans/progress-stage6.md` に 1 行書く。
- 原因が分からないものを合わせ込むための仕組みは足さない。2 回目の速さの変化は「再現できない・原因不明」と記録する。
- MATLAB Function ブロックから呼ぶ関数はコード生成できること（`%#codegen`、mat ファイルを読まない、定数は関数の中に書く）。
- コメント・文書は日本語。WiFi の SSID・パスワードはどこにも写さない。
- 元のログは `%USERPROFILE%\Downloads\本番ログ-20261207T154459Z-1-001\本番ログ\`。Downloads は消えることがあるので、取り出した結果は `data/` に残す。
- 高さは気圧高度（ログの `altitude` − 着地後の平均）。地面の標高は 1190 m（GNSS 高度）。

## Review Focus

- 着地の瞬間（`h` が 0 をまたぐ 1 刻み）：位置が飛ばない、車輪が回り出さない、`h` の出力が負にならない。
- `flightMode = 1`（短縮）で、WAIT が終わる時刻（520 秒）にまだ `h > 0` の場合：警告が出る。止まらない。
- `flightMode = 0` で `H0` や `fswT0Ms` に前の実行の値が残っている場合：`arliss_sim_setup_ws` を呼べば既定に戻る。
- 風の表の範囲外（開始点より高い・0 より低い高さ）：端の値を使い、NaN にならない。
- `vizMode = 1` かつ `flightMode ≥ 1` で、遅れ 0（`vizNDelay = 0`、`vizTPre = 0`）でもモデルが動く。

---

### Task 0: 変える前の記録を取る

**Files:**
- Create: `tests/data/stage6_baseline.mat`、`tests/test_stage6_baseline.m`

**Interfaces:**
- Produces: `stage6_baseline.mat` の変数 `B`（struct 配列。`B(k).name`、`B(k).vars`（setVariable する名前と値の cell）、`B(k).stopTime`、`B(k).simlog`）

- [ ] **Step 1:** 今のモデル（変更前）で 3 本動かして保存する。①既定（goalMode 0、StopTime 120）②`calibSet = 2, headingMode = 3`（StopTime 120）③`run_viz('goal')` と同じ変数で vizMode 0（goalMode 1、startPhase 5、ゴールの 3 m 手前、StopTime 60）。
- [ ] **Step 2:** `test_stage6_baseline.m` を書く。

```matlab
function testDefaultRunsUnchanged(tc)
% 降下を足しても、既定の設定の走行の記録（今ある 17 列）は 1 行も変わらない
S = load(fullfile(arliss_root, 'tests', 'data', 'stage6_baseline.mat'));
for k = 1:numel(S.B)
    out = runCase(S.B(k));                       % arliss_sim_setup_ws → setVariable → sim
    verifyEqual(tc, out.simlog{:, S.B(k).simlog.Properties.VariableNames}, S.B(k).simlog{:,:}, S.B(k).name);
end
end
```

- [ ] **Step 3:** 走らせて通ることを確かめる（まだ何も変えていないので通るのが正しい。これは守りのテスト）。`rt('tests')` → 112 passed。progress に書く。

### Task 1: ログから降下の区間を取り出す

**Files:**
- Create: `scripts/extract_descent.m`、`data/descent_logs.mat`、`tests/test_descent_data.m`

**Interfaces:**
- Produces: `data/descent_logs.mat` の `D`（1×2 struct。打ち上げ 1・2）。
  - `D(k).t`（開始点からの秒、1 Hz）、`.h`（地面からの気圧高度 [m]）、`.hGnss`、`.lat`、`.lng`
  - `D(k).t0s`（開始点の時刻。電源投入からの秒）、`.tLand`（開始点から着地までの秒）、`.lat0 .lng0 .h0`、`.latLand .lngLand`
  - `D(k).tPhase`（phase 1・2・3 に入った時刻 [s]）、`.tNichrome`（[1 本目 ON, 1 本目 OFF＝2 本目 ON, 2 本目 OFF] [s]）、`.bootS`（最初の行の時刻）
- 開始点の決め方：頂点のあと、`satellites > 0` かつ GNSS 高度と気圧高度の差が 150 m 以内になった最初の行。着地：気圧高度が地面から 1 m 未満になった最初の行。

- [ ] **Step 1:** テストを書く。

```matlab
function testFlight1Numbers(tc)
D = load(fullfile(arliss_root, 'data', 'descent_logs.mat')).D;
verifyEqual(tc, D(1).t0s, 4092, 'AbsTol', 1);
verifyEqual(tc, D(1).h0, 2365, 'AbsTol', 5);
verifyEqual(tc, D(1).tLand, 445, 'AbsTol', 2);
verifyEqual(tc, [D(1).lat0 D(1).lng0], [40.878896 -119.110856], 'AbsTol', 2e-5);
verifyEqual(tc, [D(1).latLand D(1).lngLand], [40.889803 -119.099476], 'AbsTol', 2e-5);
verifyEqual(tc, D(1).tPhase, [8403.7 9003.7 9012.7], 'AbsTol', 0.2);
verifyEqual(tc, D(1).tNichrome, [9006.7 9009.7 9012.7], 'AbsTol', 0.2);
end
function testFlight2Numbers(tc)   % 同じ形：t0s 3940、h0 2586、tLand 425、開始点 (40.873688, -119.120559)、着地 (40.891844, -119.106845)
```

- [ ] **Step 2:** 走らせて失敗を見る（mat が無い）。
- [ ] **Step 3:** `extract_descent(logDir)` を書く。CSV は 360 MB と 220 MB なので、`readtable` で全部読まず、行を順に読んで 1 Hz に間引く。
- [ ] **Step 4:** 取り出して、テストが通ることを見る。`rt('tests')` を回して progress に書く。

### Task 2: 降下の式と定数

**Files:**
- Create: `src/descent/arliss_descent_params.m`、`src/descent/arliss_descent_set.m`、`src/descent/arliss_descent_deriv.m`、`src/descent/arliss_air_density.m`、`scripts/fit_descent.m`、`tests/test_descent.m`
- Modify: `startup.m`（`src/descent` をパスに足す）

**Interfaces:**
- Consumes: Task 1 の `D`、段階③の `arliss_wind_base(hourLocal, LP)`・`arliss_landing_params()`
- Produces:
  - `r = arliss_air_density(altMSL_m)`：標準大気の空気の濃さ（海面を 1 とした比）。`(1 − 2.25577e-5·alt)^4.25588`
  - `DP = arliss_descent_params()`：`DP.groundAlt = 1190`、`DP.drop(k)`（`lat0 lng0 h0 v0 t0s bootMs todH`）、`DP.wind(k)`（`h`（昇順の列）、`vE`、`vN`）。k = 1, 2。値は `fit_descent` が出したものを書き写す。
  - `Ds = arliss_descent_set(dropSet, windSet, hourLocal)`：1 回ぶんの設定。`Ds.lat0 .lng0 .h0 .v0 .t0s .bootMs .groundAlt .windH .windE .windN`。windSet 3 は高さによらず一定（`arliss_wind_base` の風速、向き `LP.windToDeg0`）。表の長さは 3 通りで同じにそろえる（コード生成のため）。
  - `d = arliss_descent_deriv(h, Ds)`：`[d東/dt; d北/dt; dh/dt]`。`dh/dt = −v0·sqrt(ρ(地面)/ρ(地面 + h))`。風は高さで線形補間、範囲外は端の値。`%#codegen`
- `fit_descent`：風の表は、ログの位置を高さ 100 m ごとの区間で差分して作る（区間に 5 点未満しか無ければ隣とまとめる）。`v0` は「開始点 → 着地」の時間が合うように二分法で決める。結果を画面に出す（書き写す用）。

- [ ] **Step 1:** テストを書く。

```matlab
function testDensityRatio(tc)          % 海面 1、1190 m で 0.890±0.005、高いほど小さい
function testFallsFasterWhenHigh(tc)   % dh/dt：h=0 で −v0、h=2365 で −v0 より 10〜16 % 速い
function testFlight1TimeAndAltitude(tc)
% 1 回目：着地までの時間がログと ±2 秒、途中の高度のずれが 25 m 以内
D = load(fullfile(arliss_root, 'data', 'descent_logs.mat')).D;
Ds = arliss_descent_set(1, 1, 11.05);
[t, y] = integrateDescent(Ds);         % テストの中の補助。0.05 秒刻みで arliss_descent_deriv を足し込む。y = [東 北 h]
verifyEqual(tc, t(end), D(1).tLand, 'AbsTol', 2);
verifyLessThan(tc, max(abs(interp1(t, y(:,3), D(1).t(D(1).t < D(1).tLand)) - D(1).h(D(1).t < D(1).tLand))), 25);
end
function testFlight2TimeMatches(tc)    % 2 回目：時間は ±2 秒（高度のずれは確かめない。合わないことは結果に書く）
function testWindReplayLandsAtLogPoint(tc)   % dropSet=windSet=1 と 2：着地点がログの着地点から 30 m 以内
function testUniformWind(tc)           % windSet 3：どの高さでも同じ速さ・向き 52°、速さは arliss_wind_base(hour)
function testWindOutsideTableIsFinite(tc)    % h = −1、h = 5000 でも NaN にならず、端の値
```

- [ ] **Step 2:** 走らせて失敗を見る（関数が無い）。
- [ ] **Step 3:** 関数を書く → `fit_descent` を回す → 値を `arliss_descent_params` に書き写す。
- [ ] **Step 4:** テストが通ることを見る。2 回目の高度の最大のずれを progress に数値で書く（設計メモでは 127 m）。`rt('tests')`。

### Task 3: 着地で走行の式に切り替える

**Files:**
- Create: `src/plant/arliss_flight_deriv.m`、`tests/test_flight_deriv.m`

**Interfaces:**
- Consumes: `arliss_descent_deriv`、`arliss_plant_deriv(x, pwmL, pwmR, P, M, goalMode)`（変えない）
- Produces: `[dx, dh] = arliss_flight_deriv(x, h, pwmL, pwmR, P, M, goalMode, Ds)`。`h > 0`：`dx = [風東; 風北; 0; 0; 0]`、`dh = 落ちる速さ`。`h ≤ 0`：`dx = arliss_plant_deriv(...)`、`dh = 0`。`%#codegen`

- [ ] **Step 1:** テストを書く。

```matlab
function testOnGroundIsExactlyOldPlant(tc)   % h = 0：dx が arliss_plant_deriv と isequal、dh == 0
function testInAirIgnoresMotors(tc)          % h = 100、pwm 255：車輪・向きの微分が 0、位置は風、dh < 0
function testBelowGroundStaysPut(tc)         % h = −0.004：dh == 0（沈み続けない）
```

- [ ] **Step 2〜4:** 失敗を見る → 書く → 通す。`rt('tests')`。

### Task 4: フライトソフトに WAIT・DESCENT・DEPLOY を足す

**Files:**
- Modify: `src/fsw/arliss_fsw_init.m`、`src/fsw/arliss_fsw_step.m`、`src/arliss_params.m`（置き場所は今の `arliss_params` に合わせる）
- Create: `src/arliss_params_flight.m`、`tests/test_fsw_flight.m`

**Interfaces:**
- 写す元：`ARS-main/src/system/phase_wait.cpp`、`phase_descent.cpp`、`phase_deploy.cpp`、`config.h`
- Produces:
  - `P.WAIT_FORCE_EXIT_MS = 8400000`、`P.LANDING_FORCE_TIMEOUT_MS = 600000`、`P.NICHROME_INTERVAL_MS = 3000`、`P.NICHROME_RUN_MS = 3000`
  - `P = arliss_params_flight(P, flightMode)`：1 のとき `WAIT_FORCE_EXIT_MS = 520000`、`LANDING_FORCE_TIMEOUT_MS = 10000`。0・2 は変えない。
  - `st = arliss_fsw_init(tMs, startPhase)`：`startPhase = 0` を許す。足す状態：`st.fireCount`、`st.lastFireMs`、`st.nichrome`（0 = どれも切、1 = 1 本目、2 = 2 本目）
  - `arliss_fsw_step`：phase 0・1 は `elapsed >= タイマー` で次へ。phase 2 は `phase_deploy.cpp` のとおり（入ってから 3 秒で 1 本目 ON、さらに 3 秒で 2 本目 ON（1 本目は切）、さらに 3 秒で全部切って phase 3 へ）。この 3 つの間 `cmd = 0`。
  - `out.nichrome1On`、`out.nichrome2On`（0/1）。今ある出力は変えない。

- [ ] **Step 1:** テストを書く。

```matlab
function testFlightTimersMatchLog(tc)
% 本番どおりの時計：WAIT に入ったのが 3.7 秒 → phase 1 が 8403.7、phase 2 が 9003.7、phase 3 が 9012.7 秒
P = arliss_params(); st = arliss_fsw_init(3700, 0);
[tPhase, tN] = stepThrough(st, P, 3700:11:9020000);   % 補助：フェーズとニクロムが変わった時刻を集める
verifyEqual(tc, tPhase, [8403700 9003700 9012700], 'AbsTol', 11);
verifyEqual(tc, tN, [9006700 9009700 9012700], 'AbsTol', 11);   % 1 本目 ON、1 本目 OFF＝2 本目 ON、2 本目 OFF
end
function testMotorsOffUntilEscape(tc)     % phase 0〜2 の間 motorCmd == 0、phase 3 に入った次のループから 1
function testShortModeTimers(tc)          % arliss_params_flight(P, 1)：phase 1 が 520 秒、phase 2 が 530 秒、phase 3 が 539 秒
function testStartPhase3StillDefault(tc)  % arliss_fsw_init(t) の st.phase == 3、nichrome 出力は 0
```

- [ ] **Step 2〜4:** 失敗を見る → 書く → 通す。`rt('tests')`（`test_fsw_step`・`test_v1_replay` が変わらず通ること）。

### Task 5: モデルに組み込む

**Files:**
- Modify: `scripts/build_arliss_sim.m`、`scripts/arliss_sim_setup_ws.m`、`scripts/arliss_postsim.m`
- Create: `scripts/arliss_flight_input.m`、`tests/test_model_flight.m`

**Interfaces:**
- Consumes: Task 2〜4 の関数
- Produces:
  - ワークスペース変数（既定）：`flightMode = 0`、`dropSet = 1`、`windSet = 1`、`H0 = 0`、`fswT0Ms = 0`、`fswWaitStartMs = 0`。`arliss_sim_setup_ws` は `H0`・`fswT0Ms`・`fswWaitStartMs` を毎回既定に戻す（`X0` と同じ扱い）。
  - Plant：`integH`（初期値 `H0`）を足す。`plant_deriv` は `arliss_flight_deriv` を呼ぶ（`Ds = arliss_descent_set(dropSet, windSet, todStartH)`）。出力 1 = `x`（今のまま 5 個）、出力 2 = `h`（`max(h, 0)`）。
  - FlightSoftware：`tMs = round(t*1000) + fswT0Ms`。`P = arliss_params_flight(..., flightMode)`。`startPhase == 0` のとき `st.phaseStartMs = fswWaitStartMs`。出力 2 = `[nichrome1On; nichrome2On]`。
  - 記録：`logMux` の 8 本目に `[h; nichrome1On; nichrome2On]`。`simlog` の列は今の 17 列のあとに `altitude`、`nichrome1On`、`nichrome2On`。
  - `in = arliss_flight_input(in, flightMode, dropSet, windSet, psi0)`：`X0`（開始点。向き `psi0`、既定は `init.psi0_deg`）、`H0`、`startPhase = 0`、`todStartH`、`fswT0Ms`・`fswWaitStartMs`（flightMode 1：0 と 0。2：`t0s·1000` と `bootMs`）を setVariable する。flightMode 1 で「落ちきる時間の見込み > 520 秒」なら警告 `arliss:flight:stillAirborne`。

- [ ] **Step 1:** テストを書く。

```matlab
function testShortFlightReachesDriving(tc)
% 短縮・1 回目：着地 445±2 秒、着地点がログから 30 m 以内、phase 1/2/3 が 520/530/539 秒、そのあと走り出す
out = runFlight(1, 1, 1, 560);                      % 補助：arliss_flight_input → sim。StopTime 560
T = out.simlog; t = T.timeMs/1000;
iL = find(T.altitude <= 0, 1);
verifyEqual(tc, t(iL), 445, 'AbsTol', 2);
verifyLessThan(tc, distM(T.x(iL), T.y(iL), 1), 30); % ログの着地点までの距離
verifyEqual(tc, [t(find(T.phase>=1,1)) t(find(T.phase>=2,1)) t(find(T.phase>=3,1))], [520 530 539], 'AbsTol', 0.2);
end
function testNoJumpAtLanding(tc)          % 着地の前後 1 秒：位置の変化が 1 コマあたり 1 m 未満。altitude は負にならない
function testStandsStillUntilEscape(tc)   % 着地から phase 3 まで：x, y, psi が動かない（1 mm、0.01°）
function testNichromeColumns(tc)          % nichrome1On が 533〜536 秒、nichrome2On が 536〜539 秒だけ 1
function testFlightClockMode2(tc)         % flightMode 2：最初の timeMs が t0s·1000。StopTime 5 で phase 0 のまま
function testStillAirborneWarns(tc)       % H0 を 5000 m にして flightMode 1 → 警告 arliss:flight:stillAirborne
function testSetupResetsFlightVars(tc)    % base の H0 = 100, fswT0Ms = 5 にしてから arliss_sim_setup_ws → 0 に戻る
```

- [ ] **Step 2:** 失敗を見る。
- [ ] **Step 3:** `build_arliss_sim` などを直して作り直す。`simlog` の列数（17）を決め打ちしている所を `grep` で探して直す。
- [ ] **Step 4:** `test_model_flight` と `test_stage6_baseline`（Task 0）が通ることを見る。`rt('tests')` を全部。

### Task 6: 3D と窓

**Files:**
- Modify: `scripts/add_arliss_viz.m`、`src/viz/arliss_viz_step.m`、`src/viz/arliss_viz_pose.m`、`src/viz/arliss_viz_hud.m`、`src/viz/arliss_viz_params.m`、`scripts/run_viz.m`、`tests/test_viz.m`

**Interfaces:**
- Consumes: Plant 出力 2（`h`）、FlightSoftware 出力 2（ニクロム）、`flightMode`
- Produces:
  - Viz の 5 本目の入力 `flt = [h; nichrome1On; nichrome2On]`。`viz_step(tv, d, x0, tod, fm)`、`d` は 16 個。`fm = flightMode`。
  - `u = arliss_viz_step(tv, xd, x0, phase, goalState, camLog, todStartH, gnss, flt, flightMode)`（`flt`・`flightMode` は省略可。省略時は今の演出）
  - `[o, S] = arliss_viz_pose(tv, xd, x0, S, A, V, F)`：`F = struct('h', 'n1', 'n2', 'phase')` を渡すと計算どおりに描く。`S.tLand`（`h` が初めて 0 になった時刻）、`S.tSep`（`n1` が初めて 1 になった時刻）を持つ。降下：`o.rover.T(3) = h + 0.10`、位置 `xd(1:2)`。着地：`tLand` から `V.tLand` 秒で立つ。分離：`tSep` から `V.tSep` 秒。スタビライザ：分離のあと `V.tStab` 秒。`o.sim = true`（降下中も）。`o.phaseName` は本物のフェーズ名。
  - 窓：高さの行（`高さ 1234 m`）。flightMode 1 のとき「待ち時間を短くした設定」と出す。地図は `o.sim` が真なら降下中も軌跡を足す。
  - `run_viz('flight')`（短縮）、`run_viz('flight', 2)`（本番どおり）。base の `vizNDelay = 0`、`vizTPre = 0` にしてから動かし、終わったら戻す。
  - 降下中の視点：`V.descCam` を使う。地面が見えない高さでも機体とパラシュートが入ること。

- [ ] **Step 1:** テストを書く。

```matlab
function testFlightPoseUsesHeight(tc)        % F.h = 1500：rover.T = [xd(1) xd(2) 1500.10]、o.sim 真、phaseName に 'WAIT'
function testSeparationStartsAtNichrome1(tc) % n1 が 0 の間は env.S == [1 1 1]。1 になって V.tSep 秒後に外れた形（今の演出の最後と同じ）
function testStabiAfterSeparation(tc)        % 分離が終わる前は stabi.S(1) ≈ 0.05、終わって V.tStab 秒後に 1
function testLandedBeforeNichromeKeepsEnvelope(tc)   % 着地後 ニクロム前：機体は立っている、エンベロープは付いたまま
function testOldShowUnchangedWithoutF(tc)    % F を渡さなければ、今の演出の出力と isequal（3 つの時刻で）
function testStepLayoutWithFlight(tc)        % arliss_viz_step(..., flt, 1) の出力が 1×51 で有限
```

- [ ] **Step 2〜4:** 失敗を見る → 書く → 通す。`add_arliss_viz` で作り直す。
- [ ] **Step 5:** 3D つきで実際に動かして画面を撮る（一時的な撮影カメラはモデルに保存しない）。降下中・着地直後・分離中・走り出しの 4 枚と、窓 1 枚を `docs/figs/stage6_*.png` に残す。`rt('tests')`。

### Task 7: 通しで動かして、結果を書く

**Files:**
- Create: `scripts/run_stage6.m`、`scripts/plot_stage6.m`、`out/stage6_*.mat`、`docs/figs/stage6_altitude.png`、`docs/figs/stage6_track.png`
- Modify: `docs/2026-12-08-stage6-descent-design.md`（「作ったもの・使い方・確かめたこと・確かめていないこと」を足す）、メモリ `flight-logs-with-descent.md`（「あとで」を外す）

- [ ] **Step 1:** 3D なしで、短縮・1 回目を放出からゴール接触まで通す（`goalMode 1`）。届いたか、着地時刻、着地点のずれ、走行にかかった時間を記録する。
- [ ] **Step 2:** 同じく 2 回目（dropSet 2、windSet 2）と、windSet 3 を 1 本ずつ、着地まで。
- [ ] **Step 3:** `plot_stage6`：高度と時間（計算とログ、2 本とも）、地図の上の軌跡（計算とログ）。2 回目の高度のずれが見える図にする。
- [ ] **Step 4:** 3D つき・短縮で通しを 1 回（`run_viz('flight')`）。かかった実時間を記録する。エラーが無いことだけを確かめ、画面を見ていない区間は「見ていない」と書く。
- [ ] **Step 5:** `flightMode 2`（本番どおり）は、3D なしで着地後 60 秒まで動かして時計と phase を確かめる。通し（約 160 分ぶん）は回さず、回していないと書く。
- [ ] **Step 6:** 設計メモに結果を書く。`rt('tests')` の最終結果を progress に書く。
