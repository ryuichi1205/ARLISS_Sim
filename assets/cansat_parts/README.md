# 機体の部品データ

出どころ：PM の CanSat 組立ビューア（https://ysntera.github.io/cansat-assembly-viewer/）。2026-12-08 に取得。

- `*.stl`：部品 15 個
- `placements.json`：各部品の置き方（回転・移動、単位 mm）
- `parts.json`：部品の名前・色など
- `mission.json`：ミッションの場面の説明（降下の速さ・パラシュートの寸法はここから）

3D 表示用の形は `arliss_viz_assets(true)` でここから作り直せる（結果は `assets/viz/`）。
部品座標は x = 車軸、前 = −y、上 = +z。
