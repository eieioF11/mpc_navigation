# TerrainMap25D・フットプリント設計書

## 1. 概要

`mpc_nav_core::TerrainMap25D` は、静的マップ点群（`/map_builder/global_map` 等）およびライブ 3D スキャン点群（`/scan_matcher/out_points` 等）を統合し、以下をリアルタイムに算出する **Pure C++（ROS 非依存）2.5D 標高・走行可能性マップ構築エンジン** である。

- 実装ファイル:
  - [`mpc_navigation/include/mpc_navigation/core/terrain/terrain_map_25d.hpp`](../mpc_navigation/include/mpc_navigation/core/terrain/terrain_map_25d.hpp)
  - [`mpc_navigation/include/mpc_navigation/core/terrain/footprint.hpp`](../mpc_navigation/include/mpc_navigation/core/terrain/footprint.hpp)
  - ROS アダプタ: [`terrain_ros_adapter.hpp`](../mpc_navigation/include/mpc_navigation/ros/terrain_ros_adapter.hpp), [`footprint_ros_param.hpp`](../mpc_navigation/include/mpc_navigation/ros/footprint_ros_param.hpp)

---

## 2. 動作モード

単一の `TerrainMap25D` クラスが 3 つの動作モードをサポートする。

| モード | 設定フラグ | 想定プラットフォーム / センサ | 標高・障害物判定ロジック |
| --- | --- | --- | --- |
| **地上 2.5D モード（デフォルト）** | `aerial_mode=false`, `planar_mode=false` | UGV・Ackermann・四脚ロボット + 3D LiDAR | 地表標高推定 → 天井除外 → 3x3 メディアン → 3D 障害物（頭上クリアランス）→ 最小二乗平面傾斜・段差 → 孤立ノイズ除去 → Chamfer インフレーション |
| **空中 / 水中モード** | `aerial_mode=true` | ドローン（UAV）・水中 ROV + 3D LiDAR | 地表の傾斜・段差を無視し、飛行/潜航高度スライス $[z_c - c_{\text{below}},\, z_c + c_{\text{above}}]$ 内の点群のみを障害物化 |
| **2D 平面モード** | `planar_mode=true` | 2D LiDAR（`map_tools::ScanToPointCloud` 等で変換した点群） | 床点群を必要とせず、Z ウィンドウ $[z_c - w_{\text{below}},\, z_c + w_{\text{above}}]$ 内の全点を直接障害物として Chamfer インフレーション。標高は $z_c$ 固定 |

---

## 3. 処理パイプライン（地上 2.5D モード）

`build_from_point_sets(map_points, scan_points, center_x, center_y, center_z, center_yaw)` は以下のステージを順番に実行する。

### Stage 0: グリッド範囲決定・自己点群除外

- **グリッドサイズ決定**: `width > 0 && height > 0` の場合はロボット中心 `(center_x, center_y)` 周囲の固定ウィンドウを解像度グリッドにスナップして生成する。`<= 0` の場合は点群のバウンディングボックスから自動計算し、`max_grid_dim`（デフォルト 800 セル）で上限を制限する。
- **Z ウィンドウフィルタ**: `[center_z - z_window_below, center_z + z_window_above]` 範囲外の点を除外する。
- **ロボット自己点群除外（`FootprintConfig`）**:
  - ライブスキャン点群（`scan_points`）に対してのみ適用する（静的マップ点群には適用しない）。
  - 点をロボットローカル座標 $(l_x, l_y)$ に逆回転し、O(1) の AABB 棄却後に **円（Circle）** または **レイキャスティング法による多角形（Polygon）** の内外判定を行う。

### Stage 1: フラット CSR（Compressed Sparse Row）配列による Z バケッティング

セルごとに `std::vector<float>` を動的確保する代わりに、以下の 2 パス CSR 構築を行うことでヒープ断片化とキャッシュミスを抑えている。

1. 各点 `(cell_idx, z)` を `valid_pts` に収集し `cell_counts[cidx]++` を集計。
2. 累積和 `offsets[0..n_cells]` を計算し、連続メモリ配列 `flat_z` へ配置。

### Stage 2A: セル地表標高推定

各セルの `flat_z[beg..end]` を昇順ソートし、最低点 $z_{\min}$ から `ground_clearance` 以内の下層クラスタの中央値をセルの地面候補標高 $z_g$ とする。これにより、わずかな床ノイズや草・小石の影響を抑えながら地表高さを得る。

### Stage 2B: 天井・アーチ・トンネル屋根の自動除外（分離可能 1D フィルタ）

ロボットがトンネルやアーチ下を通過する際、床が観測されず天井点のみが入ったセルが「高い障害物」と誤認される問題を防ぐため、半径 $r_{\text{ceil}} = \text{clamp}(\lceil \max(0.55, 4 \cdot \text{res}) / \text{res} \rceil, 3, 6)$ セルの正方形ウィンドウで最小標高 $z_{\text{win\_min}}$ を **横 1D → 縦 1D の分離可能パス（$O(N \cdot r)$）** で計算する。

$$z_g - z_{\text{win\_min}} > H_{\text{robot}} \quad \text{（周囲に観測セルが無い場合は } z_g - z_c > H_{\text{robot}}\text{）}$$

を満たすセルは「天井のみのセル」として標高を `NaN`、コストを `unknown_cost` に戻す。

### Stage 2B.5: 3×3 空間メディアンフィルタ

二重床や LiDAR の単セル Z 外れ値による斑点ノイズを抑えるため、有効標高を持つ近傍最大 9 セルの中央値（`std::nth_element`）で標高マップを平滑化する。

### Stage 2C: 3D 障害物判定（頭上クリアランス帯）

平滑化済み地面標高 $z_g$ に対して、以下の高さ帯の点群を検査する。

- `base_obs_clearance = max(ground_clearance, max_step_height)`
- `strict_clearance = min(base_obs_clearance + 0.08, max(base_obs_clearance, robot_height - 0.02))`
- 検査上限: $z_g + H_{\text{robot}}$（$H_{\text{robot}}$ より高い天井は無視）

以下のいずれかを満たす場合に 3D 障害物（`obstacle_mask = 1`, `cost = 1.0`）とする：
- `strict_obs_lo` 超の点が 1 点以上（2 点以上なら `strong_3d_obs = 1` として後段の孤立点除去から保護）
- または `[z_g + base_obs_clearance, z_g + robot_height]` 内の点が 3 点以上、あるいは 2 点以上かつ Z スパン $\ge 0.05\text{ m}$

### Stage 3: 最小二乗平面フィットによる傾斜・段差判定

半径 $r_{\text{check}} = \text{clamp}(\lceil \max(0.45, 3 \cdot \text{res}) / \text{res} \rceil, 2, 5)$ セル内の非障害物近傍点に対し、2 次元線形回帰 $z(x,y) \approx a x + b y + c$ の共分散行列（$c_{xx}, c_{xy}, c_{yy}, c_{xz}, c_{yz}$）を閉形式で解き、局所勾配の大きさ $\tan\theta = \sqrt{a^2 + b^2}$ を推定する（行列式 $\det > 10^{-4}$ かつ $\det > 0.02 \cdot \text{trace}^2$ で条件数チェック）。

- **突出障害物**: 周囲より `max(max_step, dh * tan(max_slope) + 0.5 * max_step)` 以上高く、かつ `robot_height` 以下のセルが 2 方向以上 → 障害物
- **段差・急傾斜**: 8 近傍で `|dz| > max_step` が 2 セル以上、または `max_dz_adj > 1.5 * max_step`、または $\tan\theta > \tan(\theta_{\max})$ → 障害物
- **走行可能斜面コスト**: 許容範囲内の斜面には以下を付与する（上限 0.9）：

$$c_{\text{slope}} = w_{\text{slope}} \left(\frac{\theta}{\theta_{\max}}\right)^2$$

### Stage 3.5: 孤立障害物セル（ごまノイズ）除去

平坦面に点群ノイズや疎なスキャンリング境界で生じる 1〜2 セルの孤立障害物を除去するため、8 近傍の障害物数に基づく 2 パスフィルタを適用する（`strong_3d_obs == 1` の明確な 3D 障害物は保護）：
1. Pass 1: 8 近傍の障害物セルが 2 未満なら除去
2. Pass 2: Pass 1 後に孤立（8 近傍 0）になった残存セルを除去

### Stage 4: 2 パス Chamfer 距離変換による滑らかな障害物インフレーション

8 近傍重み（直交 $1.0$、斜め $\sqrt{2}$）の順方向・逆方向 2 パス Chamfer 距離変換で最近接障害物距離 $d_m\text{ [m]}$ を $O(W \cdot H)$ で算出し、$d_m < R_{\text{inf}}$ のセルに対して 2 次減衰コストを書き込む：

$$c_{\text{inf}} = \left(1 - \frac{d_m}{R_{\text{inf}}}\right)^2, \qquad c \leftarrow \max(c, c_{\text{inf}})$$

---

## 4. クエリ API と変換

| メソッド | 説明 |
| --- | --- |
| `get_elevation(x, y, z_out)` | 周囲 4 セルの双線形補間による連続標高クエリ |
| `get_gradient(x, y, dz_dx, dz_dy)` | 中央差分による地形勾配 $(\partial z/\partial x, \partial z/\partial y)$ |
| `can_step(gx1, gy1, gx2, gy2, dist_3d, slope)` | `TerrainAStar` 向けの隣接セル遷移可否・3D 距離・傾斜角判定 |
| `to_grid_map()` | コスト配列 `[0, 1]` を `[0, 100]` の Pure C++ `ext::GridMap`（`common_utils`）へ変換 |
| `mpc_terrain::to_occupancy_grid(...)` | ROS `nav_msgs/OccupancyGrid` へ変換（可視化および `SubGoalGenerator` 用） |

---

## 5. 主要パラメータ一覧

| パラメータ名 | デフォルト値（Global / Local） | 単位 | 説明 |
| --- | --- | --- | --- |
| `terrain.resolution` | `0.15` / `0.1` | m/cell | グリッド解像度 |
| `terrain.width`, `height` | `0.0`（自動） / `15.0` | m | マップ幅・高さ（`<= 0` で点群範囲自動計算） |
| `terrain.robot_height` | `0.8` | m | 頭上クリアランス（これより上の天井を無視） |
| `terrain.ground_clearance` | `0.12` | m | 地面クラスタ判定幅・障害物判定下限 |
| `terrain.max_step_height` | `0.15` | m | 乗り越え可能な最大段差 |
| `terrain.max_slope_deg` | `25.0` | deg | 登坂可能な最大傾斜角 |
| `terrain.inflation_radius` | `0.35` / `0.38` | m | 障害物インフレーション半径 |
| `terrain.slope_cost_weight` | `0.15` | - | 走行可能斜面のコスト重み |
| `terrain.unknown_cost` | `0.0` | - | 未観測セルのコスト（`0.0`=通行可, `1.0`=障害物） |
| `terrain.z_window_below`, `above` | `2.0`, `2.5` / `1.5`, `2.0` | m | 点群取り込み Z ウィンドウ |
| `terrain.aerial_mode` | `false` | bool | ドローン・水中 ROV 用高度スライス障害物モード |
| `terrain.planar_mode` | `false` | bool | 2D LiDAR 変換点群向け平面障害物モード |
| `robot_footprint.*` | Polygon `±0.45×±0.38` | m | 自己点群除外用フットプリント（`shape`: `polygon`/`circle`, `radius`, `points`） |
