# SDD ledger — plan: docs/plans/2026-12-03-stage3-landing-plan.md
Setup: Ruling: no git / no sdd scripts (same as stage 1, 2) — progress tracked by this ledger + test runs — none
Pre-flight: Task1 L(lat,lng,psi0) -> Task2 start; Task2 arliss_sim_input(...,start) -> Task3 run_stage3. No conflicts.
Task 1: complete (tests: rt('tests') → 59 passed, 0 failed)
Task 2: complete (tests: rt('tests') → 61 passed, 0 failed)
Task 3: Ruling: 本番の掃引は時刻ごとに 3 回に分けて回し（7-8 / 9-12 / 13-15 時）、まとめて plot_stage3 — MATLAB ツールの時間制限のため — なし
Task 3: 結果：45/45 到達。到達時間 60〜220 分、着地距離 2.4〜9.0 km
Task 3: complete (tests: rt('tests') → 63 passed, 0 failed)
Final review: self-review (no subagent) — checkcode 警告 0、全 63 テスト PASS
Final: minor (deferred): 遅いテスト（test_stage2_compare, test_stage3_run）を回すと out/ の図が小さい試行で上書きされる。本番の図は out/stage2_S.mat・stage3_R.mat から plot_stage2/plot_stage3 で再生成
Final: minor (deferred): 「較正なし」の掃引は回していない（run_stage3 の第4引数 calibSet=0 で回せる）
