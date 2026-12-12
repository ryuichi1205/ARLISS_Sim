# ARLISS_Sim — ARLISS 2026 CanSat 本番再現シミュレーション

放出 → 降下 → 着地 → 展開 → GNSS 走行 → ゴールのコーンに触れるまでを、**1 回の実行**で動かす Simulink シミュレーションです。
判断の部分は本番のファームウェア（Pico・ESP32）を MATLAB に移したもので、本番 2 回のログに合わせてあります。

![3D 画面の流れ](docs/usage_guide/figures/seq6.png)

詳しい使い方は PDF の資料にまとめてあります → **[使い方ガイド（PDF）](docs/usage_guide/report.pdf)**

---

## 必要なもの

| もの | 備考 |
|---|---|
| MATLAB R2026b ＋ Simulink | R2026b で作成・確認。それより古い版では開けない場合があります |
| Simulink 3D Animation | 3D 画面を出すときだけ（`run_viz`）。無くても 3D なしの計算はできます |
| Windows | 3D 画面（Unreal Engine）は Windows で確認 |

## 5 分で動かす

```matlab
cd ARLISS_Sim             % このリポジトリのフォルダ
startup                   % パスを通す（MATLAB を開くたびに 1 回）
out = run_viz('goal');    % ゴール 3 m 手前から 3D つきで動かす（2〜3 分）
T = out.simlog;           % 結果の表
```

3D 画面と、地図の窓が開きます。

| コマンド | 動く範囲 | 実時間の目安 |
|---|---|---|
| `run_viz('goal')` | ゴール 3 m 手前 → 接触（動作確認用） | 2〜3 分 |
| `run_viz('full')` | 着地点 → 接触。**降下は演出** | 約 26 分 |
| `run_viz('flight')` | 放出 → 接触。**降下も計算**（着地後の待ちは短縮） | 約 38 分 |
| `run_viz('flight', 2)` | 同じ。待ち時間も本番どおり | 測っていない（sim で約 160 分） |
| `R = run_stage6;` | 3D なしで降下つきを 4 通り | 1 本目は約 2 分 |

実時間は作者の PC での値です。

## 3D の視点を選ぶ

`run_viz` の**前に** `vizCamMode` を決めます。

```matlab
vizCamMode = 2; out = run_viz('goal');   % ゴールのそばから、マウスとキーで自由に動かす
vizCamMode = 0;                          % 追いかける視点に戻す（既定）
```

| 値 | 視点 |
|---|---|
| 0 | 機体を追いかける（既定） |
| 1 | 自由。開始点のそばから始まる |
| 2 | 自由。ゴールのコーンのそばから始まる |

自由のときの操作は 3D 画面の標準のもの（W・A・S・D で移動、マウスで向き）です。自由な視点は機体を追わないので、走行中は機体が画面から出ていきます。

## 地図の窓

![地図の窓（ゴール前）](docs/usage_guide/figures/hud_2.png)

GNSS の軌跡（誤差入り）を描きます。ゴール前（phase 5）に入ると、カメラ画像（緑 = ファームウェアが赤と判定した所）が出て、地図はゴールのまわりに拡大されます。

## 降下の条件を変える

```matlab
out = run_viz('flight', flightMode, dropSet, windSet);
out = run_viz('flight', 1, 2, 2);    % 例：本番 2 回目の開始点と風
```

| 変数 | 値 | 意味 |
|---|---|---|
| `flightMode` | 1 | 短縮（着地後の待ちを短くする。本番の設定ではない） |
| | 2 | 本番どおりの時計とタイマー |
| `dropSet` | 1・2 | 開始点と落ちる速さ（本番 1 回目・2 回目のログから） |
| `windSet` | 1・2 | その回のログの風を再生（予測ではない） |
| | 3 | 段階③の風（速さは時刻で決まり、高さによらず一定） |

![上から見た動き](docs/usage_guide/figures/full_track.png)

## 3D なしで動かす

**Simulink の実行ボタン**（着地点から始まる。降下は入らない）

```matlab
open_system('ARLISS_Sim')
goalMode = 1;                       % コーンに触れるまで（既定の 0 は phase 5 で止まる）
% 実行ボタンを押す
T = arliss_postsim(out).simlog;
```

> 注意：実行ボタンでは、開始位置 `X0` は押すたびに既定の着地点に戻ります。開始位置を変えるときは `arliss_sim_input` を使います（PDF の 5.2 節）。

**まとめて回すスクリプト**

| コマンド | 何を回すか |
|---|---|
| `run_stage1()` | 走行だけ。理想の heading と本番の heading |
| `run_stage2(N)` | 定期較正あり・なし × heading の跳び |
| `run_stage3(hours, N)` | 打上げ時刻ごとの着地点から走る |
| `run_stage4('q1')` / `('q2')` | ゴール前（カメラでコーンへ） |
| `run_stage6; plot_stage6` | 降下つき |

## 結果の見方

結果 `T`（`simlog`）は、本番の SD ログと同じ列名の表です（11 ms ごと）。

```matlab
any(T.contact > 0)                         % 1 ならコーンに触れた
T.timeMs(find(T.altitude <= 0, 1))/1000    % 着地した時刻 [s]
plot(T.x, T.y); axis equal                 % 上から見た軌跡（ゴールが原点、東・北 [m]）
```

## フォルダ

| 場所 | 中身 |
|---|---|
| `ARLISS_Sim.slx` | モデル（`scripts/build_arliss_sim.m` → `add_arliss_viz` で作り直せる） |
| `scripts/` | 動かすもの・図を作るもの |
| `src/` | 計算の中身（`fsw` ファーム、`plant` 車体と降下、`sensors`、`camera`、`descent`、`viz` 3D） |
| `params/` | ファームの定数・車体の値 |
| `data/` | 本番ログから取り出したデータ |
| `assets/` | 3D の部品（機体の STL など） |
| `docs/` | 段階ごとの設計メモ、図、使い方ガイド |
| `tests/` | テスト |
| `out/` | 実行の結果が出る場所（リポジトリには入れていない） |

## テスト

```matlab
rt('tests')    % 全部（較正も回すので時間がかかる）
```

ゴール前の写真（ARS-main のフォルダ）を使うテストは、写真が無い PC では「飛ばした（incomplete）」になります。

## 知っておいてほしいこと

- **本物と演出**：位置・高さ・phase・ニクロム線の時刻・走行・カメラの判定は計算です。エンベロープが外れる動き、スタビライザ、パラシュートの揺れ、地面の起伏は見た目だけです。
- **入っていないもの**：地面は平ら（石・段差なし）。日没後の暗さ。降下中の揺れ・回転。
- **分かっていないこと**：本番 2 回目は落ちる速さが途中で変わっていて、原因は分かっていません（着地点のずれ 149 m）。実機でエンベロープが外れるのにかかる時間も分かっていません。
- **ログを取り込み直すスクリプト**（`extract_flight1`・`extract_descent`・`fit_gnss_noise`・`calib_stage4_photos`）は、元のログや写真のフォルダを引数で渡してください（既定はユーザーフォルダの下の決まった場所）。

## 出どころ

- 機体の部品（`assets/cansat_parts/`）：PM の CanSat 組立ビューア（https://ysntera.github.io/cansat-assembly-viewer/）
- 3D 画面の操作：MathWorks「Navigate in Unreal Engine Environment」
