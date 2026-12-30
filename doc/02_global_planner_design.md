# Global Path Planner 設計書

## 1. 概要

グローバル経路計画モジュールは、静的/SLAM 点群およびライブスキャン点群から構築した `TerrainMap25D` 上で、3D 標高・傾斜・障害物コストを考慮した大域経路を生成する。  
経路の頻繁な切り替え（フリッピング）を防ぐための **経路有効性評価 + ヒステリシス再計画** を備える。

- Pure C++ コア:
  - [`mpc_navigation/include/mpc_navigation/core/global_planner/global_planner_core.hpp`](../mpc_navigation/include/mpc_navigation/core/global_planner/global_planner_core.hpp)
  - [`mpc_navigation/include/mpc_navigation/core/global_planner/terrain_a_star.hpp`](../mpc_navigation/include/mpc_navigation/core/global_planner/terrain_a_star.hpp)
- ROS 2 コンポーネント:
  - [`global_path_planner/include/global_path_planner/global_path_planner_component.hpp`](../global_path_planner/include/global_path_planner/global_path_planner_component.hpp)

---

## 2. アルゴリズム詳細

### 2.1 `TerrainAStar` 探索アルゴリズム

8 近傍グリッド上の A\* 探索を実行する。

#### スタート・ゴールの前処理
1. **マップ外ゴールのクランプ**: ゴールが `TerrainMap25D` の外にある場合、スタートからゴールへの線分とマップ境界の交点へクランプして探索し、探索成功後に元の最終ゴール座標を末尾へ追加する。
2. **障害物セルからの脱出（`find_nearest_free_cell`）**: スタートまたはゴールが障害物セル上にある場合、チェビシェフ距離半径 1〜6 セルのリング探索で最近接の自由セルへスナップする。

#### 辺コストとヒューリスティック
隣接セル $(g_{x1}, g_{y1}) \to (g_{x2}, g_{y2})$ の遷移可否は `TerrainMap25D::can_step()` で判定し、通行可能な場合の遷移コストは次式で定義する：

$$\Delta g = d_{\text{3D}} \cdot \left(1 + w_{\text{cost}} \cdot c(n) + w_{\text{slope}} \cdot \left(\frac{\theta_{\text{step}}}{\theta_{\max}}\right)^2\right)$$

- $d_{\text{3D}} = \sqrt{\Delta h^2 + \Delta z^2}$（`aerial_mode` / `planar_mode` では $d_{\text{3D}} = \Delta h$, $\theta_{\text{step}} = 0$）
- ヒューリスティック $h(g_x, g_y)$ はゴールセルまでの 3D ユークリッド距離 $\sqrt{\Delta h^2 + (z_{\text{goal}} - z(g_x, g_y))^2}$（フラットモードでは 2D 距離）であり、許容的（admissible）である。
- 1024 展開ごとに `timer_()` を確認し、`time_out_sec` 超過時は即座に打ち切る。

#### 3D Z 座標の復元
- **地上 2.5D モード**: 各セルの `elevation_at(gx, gy)` を採用（欠損時は直前セルの Z を維持）。
- **`aerial_mode`**: スタート高度からゴール高度へ経路インデックス比 $\alpha \in [0, 1]$ で線形補間。
- **`planar_mode`**: `start.z()` を維持。

#### 障害物認識型パス平滑化（`smooth_in_place`）
`smooth_path=true` かつ経路点数 $\ge 4$ の場合、始点・終点を固定して 4 反復の移動平均フィルタ $(0.25, 0.50, 0.25)$ を適用する。各移動候補点について以下を満たさない場合は移動を棄却し、障害物への食い込みを防止する：
- マップ範囲内かつ非障害物セルであること
- 移動後コスト $c_{\text{new}} \le \max(0.35,\, c_{\text{orig}} + 0.08)$ であること
- 地上 2.5D モードでは移動先 $(s_x, s_y)$ の連続標高 `get_elevation()` を再投影する。

---

### 2.2 再計画ヒステリシスと経路有効性評価（`GlobalPlannerCore`）

毎周期の無条件な再計画による経路の左右振動を防ぐため、以下の状態管理を行う：

1. **既存経路の評価（`evaluate_path`）**:
   - ロボット現在位置から既存経路上の最近接点 `near_idx` を求め、XY 逸脱距離が `path_deviation_thresh`（デフォルト 0.8 m）を超えたら無効。
   - `near_idx` から終点までの全線分を `0.75 * res` 間隔でサンプリングし、障害物セル・高コストセル（`cost >= 0.85`）・`can_step` 違反があれば即座に無効。
   - 有効であれば残余経路コスト $C_{\text{active}}$ を算出する。
2. **再計画トリガと採用判定**:
   - `goal_changed_`（目標が `goal_change_thresh` 以上変化）または `!active_valid` の場合は即座に再計画して採用。
   - 既存経路が有効な場合は `replan_period` ごとに候補経路を探索し、コストがヒステリシス比以上改善した場合のみ切り替える：
     $$C_{\text{cand}} < C_{\text{active}} \cdot (1 - r_{\text{hyst}})$$
3. **定期再配信（`republish_period`）**:
   - 経路更新がなくても `republish_period`（デフォルト 1.0 s）ごとに既存経路を再配信し、後段ノード（`SubGoalGenerator` / `WebViewer`）の再起動や遅延接続に追従する。

---

## 3. ROS 2 コンポーネント（`GlobalPathPlanning`）設計

- **点群の二重キャッシュとスロットリング**:
  - 静的マップ点群（`/map_builder/global_map`, `transient_local().reliable()`, IntraProcess 無効）とライブスキャン点群（`/scan_matcher/out_points`, `best_effort(5)`）を `cloud_mutex_` で保護して独立キャッシュする。
  - `terrain_update_period` 間隔で `TerrainMap25D` を再構築し、`/global_path_planning/terrain_cost_map`（`transient_local().reliable()`, IntraProcess 無効）を配信する。
- **TF 非ブロッキング処理**:
  - メインタイマーでは `tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0), tf2::durationFromSec(0.0))` を使用し、TF 未到着時もスレッドをブロックしない。
- **タイムスタンプ整合**:
  - `make_path_3d()` のヘッダには `this->now()` を付与し、`use_sim_time` 環境でも整合する。
- **3D 姿勢付与**:
  - `GlobalPlannerCore::compute_waypoints_3d()` により各ウェイポイントの接線方向から `yaw`・`pitch` を算出し、`nav_msgs/Path` のクォータニオンへ設定する。

---

## 4. 主要パラメータ一覧

設定ファイル: [`mpc_navigation/config/global_path_planner_param.yaml`](../mpc_navigation/config/global_path_planner_param.yaml)

| パラメータ名 | デフォルト値 | 説明 |
| --- | --- | --- |
| `global_path_planner.planning_period` | `1.0` [s] | グローバル計画タイマー周期 |
| `global_path_planner.time_out` | `2.0` [s] | A\* 探索タイムアウト |
| `global_path_planner.replan_period` | `1.5` [s] | 既存経路有効時の定期再計画間隔 |
| `global_path_planner.replan_hysteresis_ratio` | `0.15` | 候補経路採用に必要なコスト改善率（15%） |
| `global_path_planner.path_deviation_thresh` | `0.8` [m] | 既存経路からの許容逸脱距離 |
| `global_path_planner.smooth_path` | `true` | 障害物認識型パス平滑化の有効化 |
| `global_path_planner.terrain.cost_weight` | `5.0` | A\* における地形コスト重み $w_{\text{cost}}$ |
| `global_path_planner.terrain.slope_weight` | `0.5` | A\* における傾斜コスト重み $w_{\text{slope}}$ |
| `global_path_planner.terrain.update_period` | `0.5` [s] | 地形マップ再構築の最小周期 |
| `global_path_planner.terrain.aerial_mode` | `false` | ドローン・水中 ROV モード |
| `global_path_planner.terrain.planar_mode` | `false` | 2D LiDAR 変換点群モード |
