# SDD ledger — plan: docs/plans/2026-12-05-stage4-goal-approach-plan.md
Setup: Ruling: no git / no sdd scripts (same as stages 1-3) — progress tracked by this ledger + test runs — none
Pre-flight: T1 C/sun -> T2 render/detect; T2 -> T3 calib (writes C values); T2,T1 -> T4 cam_step/goal_approach; T4 -> T5 model; T5 -> T6 runs. Shared C struct fields fixed in T1. No conflicts.
Task 1: Ruling: NOAA spreadsheet not reachable offline — reference = (a) solar-noon geometry (az 180, el = 90-lat+decl) and (b) independent Michalsky (1988) algorithm written in the test — both within 0.5° — cost if wrong: sun off by <1°, negligible vs fitted unknown camera heading
Task 1: complete (tests: rt('tests') → 67 passed, 0 failed)
Task 2: Ruling: V19 'Python labels' are on contact-sheet images (not machine-readable) — instead check isred on hand-derived C++ edge vectors + RGB565 quantization, and 4x decimation vs full-res on 3 real photos (≤0.3 pt) — cost if wrong: small hue-edge mismatch undetected
Task 2: Ruling: backlightLowersRed (V20) fails with provisional brightness/flare (front 1.06% = back 1.06%: exposure sweep compensates darkness, flare 40 too weak to desaturate) — moved to Task 3 (test_cam_calib) to run on photo-calibrated values; brightness NOT tuned to make it pass — cost if wrong: if calibrated model still shows no backlight loss, report as finding (not reproduced)
Task 2: complete (tests: rt('tests') → 77 passed, 0 failed)
Task 3: Ruling: FOV from 3 m photos — desert 3 m shot (091202) cone body ≈160 px tall in 640-px upright frame; with user's 3 m and 0.50 m cone → f ≈ 960 px (VGA) → upright hfov 28.1°, vfov 36.9° (not the 66° diagonal guess). Base-drop/cone-height ratio 0.24 matches cam height 0.125 / 0.5, so geometry consistent, but FOV scales with the assumed 3 m — cost if wrong: if real distance was 2 m, FOV ≈ 55° and far-range detection is underestimated
Task 3: Ruling: photo cones assumed same size as production (0.50/0.30) — user said production is red solid 50/30; desert photo cone is red solid (with pole) — cost if wrong: FOV error as above
Task 3: Observation: photo mean brightness vs aec (1→12) rises ×3.5 → gamma ≈ 2; aec 1–29 never whites out the frame at 3 m (white% 0); whiteout only at aec ≥ 124 (091340)
Task 3: Ruling: test_cam_render leftRightSign/rawModeIsVertical used psi ±15°, outside the calibrated half-FOV 14° (cone leaves frame) — changed to ±8° — cost if wrong: none (sign check unchanged)
Task 3: Ruling: calibration started from current arliss_cam_params values → rerun after writing values converged elsewhere (k 0.119 → 0.093) — fixed initial θ in the script so result is deterministic — cost if wrong: local optimum; RMSE reported
Note 2026-12-05 01:46: project folder moved by OneDrive (Documents → OneDrive/ドキュメント); work continues there
Task 3: Ruling: V20 backlight — with photo-calibrated values the 3 m sweep max is 2.54% both front- and back-lit (sun in frame too); photo 013912 (sun in frame, 3 m) also stays 3.3–3.9% → no loss at 3 m in model or photo. Photo 013651 (sun in frame, cone farther) loses red as aec rises (1.1→0.2%) — NOT reproduced by the model (cause unknown; flare is a uniform veil only). backlightLowersRed replaced by backlitFaceDarker (geometry check); finding to go in results; no mechanism added — cost if wrong: model may underestimate far-range backlight loss
Task 3: complete (tests: rt('tests') → 80 passed, 0 failed)
Task 4: Ruling: test_stage2_params/pwmRowsForPivot pinned P.PWM as 10×2 with rows 7–9 zero; plan fills rows for cmd 6–8 and adds 10,11 → test updated to 12×2 (rows used by stages 1–3: 0–5, 9 unchanged) — cost if wrong: none for stages 1–3 (those cmds never issued)
Task 4: Ruling: P.goalMode not put in arliss_params (plan Files line) — goalMode is a sim-input/workspace switch in Task 5 like calibSet — cost if wrong: none
Task 4: Ruling: ESP32 sweep frames assumed 400 ms each (6 frames = 2.4 s) and boot sweep starts at phase-5 entry with no extra boot delay — firmware capture timing during selectBestExposure not measured — cost if wrong: sweep length ±1–2 s; with sweepMode 1 the Pico waits 10 s regardless
Task 4: Ruling: stuck detection not ported — stuck.cpp detectStuck() is a stub returning false — cost if wrong: none
Task 4: Ruling: RED line rounding (%.1f ratio, %.2f coneX) applied in cam_step, as the Pico sees the printed values — cost if wrong: none
Task 4: complete (tests: rt('tests') → 88 passed, 0 failed)
Task 5: Ruling: contact model — removing only the inward velocity let the rover slide around the cone and drive past it during CHARGE (x offset 0.02 m) → when the front is inside the base radius and pushing inward, translation is stopped entirely (rotation free). Cone is treated as fixed (not pushed/toppled) — cost if wrong: a real cone may be pushed or the rover may deflect; contact timing slightly optimistic
Task 5: Ruling: endToEndContact scenario changed from "cone 20° left" to 10° left — 20° is outside the calibrated half-FOV (14°), so the cone is not visible at start — cost if wrong: none
Task 5: Observation: first ROTATE is GNSS-bearing biased; at 2 m with σ≈1.9 m GNSS noise the target angle is effectively random; PIVOT coasts 40–80° after stop in the plant (stage-2 calibrated), so rotations overshoot 45° — firmware behavior as ported, not changed
Task 5: complete (tests: rt('tests') → 92 passed, 0 failed)
Task 6: STOP before sweeps — plant one-wheel turn (LEFT_ONLY/RIGHT_ONLY, PWM 0/200, 0.5 s) gives 129° heading change (peak 204°/s) in the stage-1 plant (never calibrated for one-wheel drive); the only clean field sample (telemetry_20260908_125520, LEFT_ONLY 474 ms) shows 18° (gyro peak 62°/s). Other logs have non-monotonic timeMs (merged sessions) — not usable without cleanup. Adding a correction factor = new mechanism → user decision (memory: no unexplained tweaks). Asked user.
Task 6: Ruling (user chose "ログに合わせる" 2026-12-05): P.k_onewheel = 0.146 applied to yaw when one wheel spins and the other is < 25% of it (wheel-state test in arliss_plant_outputs) — LEFT_ONLY 474 ms → 18.2° (log 18°). Gyro peak 30°/s vs log 62°/s not matched (one factor; total angle prioritized). Forward speed in one-wheel drive unchanged (no data). test_onewheel added; stage 1–3 results unchanged (stage3Unchanged passes) — cost if wrong: based on 1 sample; steering per pulse could be off by ±several degrees
Task 6: tests after k_onewheel: rt('tests') → 95 passed, 0 failed
Ruling (halo): ユーザーの指示（「輪を入れる」2026-12-05）で太陽の輪を追加 — render の最後に Gs·θ^(−n)·tint を全画素に足す（レンズのにじみ）。写真 ARLISS_0914 の aec 1〜12 の輪% に calib_stage4_halo で合わせた（n 1.767, tint [1 .535 .549], Gs 10.68）。aec 18 以上の輪% はコーンの近くの組でコーンの画素が混ざるため目標に使わない。3 m 較正の赤% RMSE 0.93 → 0.97 — 誤っていた場合：画面の外の太陽のにじみ・高い露光での輪は写真で確かめていない。輪が実機より強い/弱いと誤検知の頻度がずれる
Ruling: 段階④の掃引（run4）は輪を入れる前に止めた（途中結果は使わない）。輪を入れてから回し直す
Ruling: q1 に 18 時を足した（14 時打上げの組が 17:55〜18:45 に近づき始め、太陽 3〜13° で画面に入るため） — 本数 24 → 32 — 誤っていた場合：時間が少し延びるだけ
Ruling: calib_stage4_photos は輪を切って（halo.Gs=0）合わせる — 輪は calib_stage4_halo で較正済みの上に別に合わせたため。較正値は前と同じ（k 0.1069 … RMSE 0.93）。rt('tests') → 99/100（calibratedParamsUsed）→ 修正後 test_cam_calib 3/3 — 誤っていた場合：輪と明るさを同時に合わせた方が少し良い値になるかもしれない
Ruling: 動画の 3D の広さを「その時刻までの軌跡」に合わせた（走り去る組で全体 1 km に合わせるとローバーが見えないため） — 誤っていた場合：見た目だけ
Ruling: sim の輪は地平線のすぐ下の地面にも赤い弧を作る（ピンクの光が黄土色の地面に足されるため）。写真の地面側で同じことが起きるかは確かめていない — 誤っていた場合：低い太陽での輪の赤% が多すぎ、14 時の失敗が実機より出やすい
Task 6: complete（q1 32/32、q2 42/45、compare 89/90 確定；図 stage4_map_q1・runs_q1/q2/compare、動画 3 本；tests: rt('tests') → 100/100（輪の追加後、calib 修正後））
Final review: self-review (no subagent) — 下の Final 行
Final: minor (deferred): run_stage4_map の既定の距離は 6 m までで、白線（0.1%）が図に出ない
Final: minor (deferred): 日没後（15 時打上げ）は暗さがモデルに無い
