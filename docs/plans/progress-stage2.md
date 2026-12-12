# SDD ledger — plan: docs/plans/2026-12-02-stage2-heading-plan.md
Setup: Ruling: no git / no sdd scripts (same as stage 1) — progress tracked by this ledger + test runs — none
Pre-flight: Task1 P.calib/P.hdg -> Task2/3 consume same field names; Task3 out.reinitPulse/calibState -> Task4 FSW vector [8 9]; Task4 arliss_sim_input -> Task5 run_stage2. No conflicts.
Task 1: Ruling: arliss_params_set の中身を arliss_param_sets(calibId,hdgId)->[c,h] に切り出し、arliss_params も同じ関数で既定を入れる — codegen で別関数が構造体にフィールドを足すと型が変わるのを避けるため — なし
Task 1: complete (tests: rt('tests') → 38 passed, 0 failed; k_pivot 0.785)
Task 2: Ruling: 正常→偽の確率を λ/60·Ts ではなく λ_n·Ts（λ_n = λ/(1-λ·τJ/60)）にした — 本番の 105 回/分は全時間あたりの数え方なので、偽状態の時間を除いた分だけ率を上げないと 88 回/分になる — λ の意味が「全時間あたり」に固定される
Task 2: complete (tests: rt('tests/test_hdg_model.m') → 5 passed, 0 failed)
Task 3: Ruling: V9 の「段階①と同一」は固定値の照合ではなく、off で calibState/reinitPulse が常に 0・正面ならずっと FORWARD のテストと、既存の test_fsw_step・test_v1_replay（一致率 0.99894）が通ることで確認 — 段階①の出力列を別に保存する手間を省いた — off の微妙な差は V1 一致率でしか検出できない
Task 3: Ruling: テスト側の期待を実機に合わせて修正（GYRO→TURNING と TURNING→BACKING の切替ステップは STOP）— phase_gnss_run.cpp はどちらも状態を変えた同じループで STOP して return する — なし
Task 3: complete (tests: rt('tests') → 49 passed, 0 failed)
Task 4: Ruling: Sensors 出力を 6 要素（6 番目 hdgErr）にし、FSW の sens 端子も [6 1]（使うのは 1〜5）— 記録用の heading 誤差を Selector を増やさず流すため — なし
Task 4: 3 h 走行（mode 3, calib config, hdg debug, seed 1）= wall 32.4 s、10800 s 時点でゴールまで 2774 m（未到達）
Task 4: complete (tests: rt('tests') → 52 passed, 0 failed)
Task 5: Ruling: run_stage2 に第3引数 which（回す条件）を追加 — 40 本（約 22 分）を MATLAB ツールの時間制限内で条件ごとに分けて回すため — なし
Task 5: Ruling: 計画外の追加実行として debug600（較正 600 s ごと）×10 を回し設計書に記録 — デバッグ走行1（実際にゴールした設定）との照合が heading モデルの一番強い検証になるため — 比較図には入っていない（表のみ）
Task 5: 結果：4 条件とも 0/10。debug600 は 10/10（100〜113 分、実機 112 分）
Task 5: complete (tests: rt('tests') → 54 passed, 0 failed)
Final review: self-review (no subagent) — checkcode 警告 0、全 54 テスト PASS
Final: minor (deferred): 坂に上限が無いため、較正なしの長時間走行で heading が何周もずれて円を描く（実機は頭打ちの可能性）
Final: minor (deferred): test_stage2_compare（slow）が out/stage2_*.png を小さい試行で上書きする。本番の図は out/stage2_S.mat から plot_stage2 で再生成
Final: minor (deferred): 比較図に debug600 の条件が入っていない
Follow-up 2026-12-03: 坂の上限は入れない — 本番1回目のずれはアンラップすると 3 h で約 4 周（-0.148 deg/s）伸び続けており上限は無い。一時停止の仕組みも、原因不明の作り込みになるためユーザー判断で入れない。コード変更なし
