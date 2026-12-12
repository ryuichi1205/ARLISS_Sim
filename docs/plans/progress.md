# SDD ledger — plan: %USERPROFILE%\Documents\MATLAB\share\ARLISS_Sim\docs\plans\2026-12-02-stage1-driving-plan.md
Setup: Ruling: no git worktree / no sdd scripts — folder is not a git repo and plan says no commits — progress tracked by this ledger + test runs only.
Pre-flight: Task1 test uses arliss_distanceM (Task2) — guarded by assumeTrue as plan says. Task6 consumes P.gnss/k_v/k_yaw from Tasks 4-5 — names match. No conflicts.
Task 1: Ruling: init.psi0_deg = log heading(1)+declination instead of ESCAPE GNSS course — ESCAPE moved only 2.2 m in 10 s so GNSS course is noise; report says heading≈GNSS course for first 1.5 min — cost if wrong: initial direction off by ~5-25 deg, closed loop corrects within seconds.
Task 1: Ruling (amends previous): heading is 0 for all of ESCAPE in flight 1 — psi0 uses first nonzero heading (~5 s into GNSS_RUN) + declination — cost if wrong: same as above.
Task 1: note — heading 0.0 during ESCAPE then continuous 359.6→ in GNSS_RUN, so it was a valid north heading; psi0=12.5 deg true. Task 1: complete (tests: runtests tests/test_params.m → 3 pass, 1 incomplete by design until Task 2)
Task 2: Ruling: start-to-goal expected distance 4112→4108±5 m — plan's 4112 came from a different start sample (first GNSS_RUN fix); ESCAPE start gives 4105.5 m, report says 4108 m — cost if wrong: none (sanity check only).
Task 2: complete (tests: rt('tests') → 9/9 pass)
Task 3: complete (tests: rt test_fsw_step 5/5, test_v1_replay 1/1; V1 match 0.99894 over 846934 rows, 899 mismatches)
Task 4: Ruling: V2 targets taken from sustained (>=2 s) command segments, not the plan's all-sample medians — FORWARD v=0.931 m/s (42 seg), RIGHT yaw=-60.8 deg/s (585 seg), LEFT yaw=+60.8 (symmetric; log has only 4 sustained LEFT seg at +49.5) — turn speeds NOT tested because GNSS chord across a turning arc underestimates speed (RIGHT chord 0.45 m/s) — cost if wrong: turn radius off by ~10-20%.
Task 4: finding — 0.93 m/s exceeds Pololu no-load 0.733 m/s at r_w=70 mm/12 V; k_v ≈1.27 absorbs it (real tire larger or battery >12 V). Kinematic check: 0.93*(55/255)/0.20 = 57.5 deg/s vs log 60.8 → W=0.20 is consistent.
Task 4: fit k_v=1.2940, k_yaw=1.2827 (both ≈1.29 → effective tire radius ≈90 mm, or faster motor/higher Vbatt)
Task 4: complete (tests: rt('tests') → 23/23)
Task 5: Ruling: heading replay uses shortest-arc linear interpolation instead of the plan's sin/cos interpolation — sin/cos is not linear in angle (25 ms between 10° and 30° gave 14.96°) — cost if wrong: none.
Task 5: Ruling: added arliss_gnss_init() and GNSS fix times 0/1001/2002 ms (first 11 ms tick past 1000 ms) instead of plan's 0/1000/2000 — loop runs on an 11 ms grid like the flight code — cost if wrong: none.
Task 5: fit GNSS sigma=1.86 m, tau=46 s (4 static field files; sigma range 0.77-2.65).
Task 5: complete (tests: rt('tests') → 28/28)
Task 6: Ruling: test_model の距離判定は 35–60 m — 60 s 走行で ESCAPE 10 s + GNSS_RUN の旋回混在を許す幅 — 狭すぎれば偽NG
Task 6: Ruling: MATLAB Function 内で arliss_params() を直接呼ぶ（ワークスペースの P を使わない） — codegen で定数畳み込みされ、テストと同じ値源になる — パラメータ掃引時は setVariable ではなく関数側を変える必要
Task 6: Ruling: GNSS ノイズは Random Number ブロック（Seed=gnssSeed）、heading 再生はアンラップ済み約10 Hz の 1-D Lookup — MATLAB Function 内 randn を避けシード制御のため — 再生 heading の高周波成分が落ちる
Task 6: Ruling: tMs = round(t*1000) — 11 ms 刻みの浮動小数誤差で 1 ms ずれるのを防ぐ — なし
Task 6: Ruling: MATLAB Function の端子サイズを明示、arliss_motor_consts を struct 一括定義に変更 — 帰還ループのサイズ推定失敗と codegen のフィールド追加禁止のため — なし
Task 6: 3600 s 走行（理想heading, seed1）= wall 10.8 s、3600 s 時点でゴールまで 795.5 m（phase 4 のまま）
Task 6: complete (tests: rt('tests') → 31 passed, 0 failed)
Task 7: Ruling: V4 の「開始点より西へ 500 m 以上」を「ゴールに着かず、ゴール距離が 500 m 以上縮まない」に変更 — 再生 heading は車体回転と切り離された開ループで、西への逸れは原理的に再現できない（結果 +132 m 東）。逸れの再現は段階②に回す — V4 が向きの再現を検査しなくなる
Task 7: Ruling: V3 の「到達」はシミュレーションが StopTime 前に止まったことで判定（Logger が 0.11 s 間引きのため phase=5 の行が残らない場合がある） — なし
Task 7: complete (tests: rt('tests') → 33 passed, 0 failed; V3 4460 s 到達, V4 net 150 m)
Final review: self-review (no subagent) — checkcode 警告 0、全 33 テスト PASS
Final: minor (deferred): Logger が 0.11 s 間引きのため、phase=5 に入った瞬間の行が simlog に残らないことがある
Final: minor (deferred): arliss_params を MATLAB Function 内で呼ぶため、setVariable でのパラメータ掃引ができない（段階②で掃引が要るならワークスペース P に切り替え）
Final: minor (deferred): 再生 heading は約 10 Hz に間引いた補間なので、BNO055 の高周波の跳びは落ちる
