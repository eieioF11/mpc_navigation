# Sub-Goal Generator 設計書

## 1. 概要

`SubGoalGenerator` は、グローバル経路（`/global_path_planning/path`）とロボット現在位置から、局所 MPC プランナ（`MPCPathPlanning`）が追従すべき **滑らかで曲率適応型の局所目標（`/mpc_nav/sub_goal`）** を生成するモジュールである。  
前方カーブの急さに応じて注視距離（lookahead distance）を自動的に縮め、かつ指数移動平均フィルタ（LPF）でグローバル経路の再計画ジャンプを吸収する。

- Pure C++ コア: [`mpc_navigation/include/mpc_navigation/core/sub_goal/sub_goal_generator_core.hpp`](../mpc_navigation/include/mpc_navigation/core/sub_goal/sub_goal_generator_core.hpp)
- ROS 2 コンポーネント: [`sub_goal_generator/include/sub_goal_generator/sub_goal_generator_component.hpp`](../sub_goal_generator/include/sub_goal_generator/sub_goal_generator_component.hpp)

---

## 2. アルゴリズム詳細（`SubGoalGeneratorCore`）

`compute(robot_pos, dt)` はグローバル経路が未到着（または点数 $\le 2$）の場合、最終目標 `target_` を直接フォールバック出力する。有効な経路がある場合は以下の 4 ステップを実行する。

### Step 1: 最近接点の探索

`use_3d=true` の場合は 3D ユークリッド距離（立体的スロープや多層構造での誤ジャンプ防止）、`false` の場合は 2D XY 距離で最近接インデックス `near_index` を求める。

### Step 2: 弧長リサンプリングによる前方曲率推定と適応注視距離

`adaptive_enable=true` の場合、`near_index` から前方 `eval_len = max(curvature_lookahead, max_target_distance)` の区間を一定弧長間隔 $\Delta s$（`curvature_sample_step`, デフォルト 0.30 m）でリサンプリングし、連続する 3 サンプル点から離散曲率 $\kappa_j$ を算出する：

$$\kappa_j = \frac{\Delta\theta_j}{\frac{1}{2}(\|\mathbf{a}_j\| + \|\mathbf{b}_j\|)}, \qquad \Delta\theta_j = \operatorname{atan2}(|\mathbf{a}_j \times \mathbf{b}_j|,\, \mathbf{a}_j \cdot \mathbf{b}_j)$$

遠方の曲率が急激に影響しないよう、$0.6 \cdot L_{\text{eval}}$ 以降を線形減衰重み $w(s) \in [0, 1]$ で重み付けした最大値 $\kappa_{\text{eff}} = \max_j (w(s_j) \kappa_j)$ を用いて目標注視距離を算出する：

$$d_{\text{raw}} = \operatorname{clamp}\!\left(d_{\min} + \frac{d_{\max} - d_{\min}}{1 + k_\kappa \cdot \kappa_{\text{eff}}},\; d_{\min},\; d_{\max}\right)$$

- 直線（$\kappa_{\text{eff}} \approx 0$）では $d_{\max}$ に近づき高速・滑らかに走行。
- 急カーブ・角（$\kappa_{\text{eff}}$ 大）では $d_{\min}$ に近づき内回り・壁接触を防止。
- さらに時定数 $\tau_d$（`distance_smoothing_tau`）の 1 次指数 LPF で注視距離の急変を緩和する：
  $$\alpha_d = \operatorname{clamp}\!\left(\frac{\Delta t}{\Delta t + \tau_d},\; 0.05,\; 1.0\right)$$

### Step 3: 連続線形補間と障害物セルスキップ

`near_index` から順にロボットからの距離 $d_i$ を走査し、最初に $d_i \ge d_{\text{eff}}$ となるセグメント $[p_{i-1}, p_i]$ 上を線形補間して候補位置 $\mathbf{p}_{\text{cand}}$ を求める（グリッド解像度に依存しない連続移動）。

- コストマップ（`/global_path_planning/terrain_cost_map`）が利用可能な場合、候補位置のセルが壁または `cost >= obstacle_cost_thresh`（デフォルト 85）であればそのセルをスキップし、さらに先にある自由セルを選択する。
- 姿勢角 `yaw` は次点への接線方向 $\operatorname{atan2}(\Delta y, \Delta x)$ を設定し、終端到達時は最終目標の `yaw` を採用する。

### Step 4: サブゴール姿勢の指数 LPF

グローバル経路の再計画時にサブゴールが瞬間ジャンプして MPC が乱れるのを防ぐため、位置 $(x, y, z)$ および角度ラップ処理済みの `yaw` に時定数 $\tau$（`smoothing_tau`, デフォルト 0.20 s）の指数 LPF を適用する：

$$\mathbf{p} \leftarrow \mathbf{p}_{\text{prev}} + \alpha (\mathbf{p}_{\text{new}} - \mathbf{p}_{\text{prev}}), \qquad \psi \leftarrow \operatorname{wrap}\!\left(\psi_{\text{prev}} + \alpha \cdot \operatorname{wrap}(\psi_{\text{new}} - \psi_{\text{prev}})\right)$$

- 新しい最終目標が `goal_reset_threshold`（0.10 m）以上変化した時は、LPF の内部状態をリセットして即座に新目標へ応答する。

---

## 3. ROS 2 コンポーネント（`SubGoalGenerator`）設計

- **QoS 整合（Transient Local）**:
  - `/global_path_planning/terrain_cost_map` の購読には `rclcpp::QoS(1).transient_local().reliable()` + `IntraProcessSetting::Disable` を使用し、`GlobalPathPlanning` の配信 QoS と完全に一致させている。
- **TF 非ブロッキング処理**:
  - `tf_buffer_.canTransform(..., tf2::durationFromSec(0.0))` により非ブロッキングで TF を確認し、未到着時は `RCLCPP_WARN_THROTTLE(..., 5000, ...)` でログ抑制する。
- **終了サービス**:
  - `/mpc_nav/sub_goal_generator/end`（`Trigger`）を受信すると `core_.reset()` で経路・目標・LPF 状態をクリアする。

---

## 4. 主要パラメータ一覧

設定ファイル: [`mpc_navigation/config/sub_goal_generator_param.yaml`](../mpc_navigation/config/sub_goal_generator_param.yaml)

| パラメータ名 | デフォルト値 | 説明 |
| --- | --- | --- |
| `sub_goal_generator.planning_period` | `0.1` [s] | サブゴール更新周期（10 Hz） |
| `sub_goal_generator.use_3d` | `true` | 3D 距離による最近接探索と Z 座標保持の有効化 |
| `sub_goal_generator.target_distance` | `1.2` [m] | 固定注視距離（`adaptive_enable=false` 時） |
| `sub_goal_generator.smoothing_tau` | `0.20` [s] | サブゴール位置・姿勢の LPF 時定数 |
| `sub_goal_generator.adaptive_lookahead.enable` | `true` | 曲率適応型注視距離の有効化 |
| `sub_goal_generator.adaptive_lookahead.min_distance` | `0.6` [m] | 急カーブ時の最小注視距離 $d_{\min}$ |
| `sub_goal_generator.adaptive_lookahead.max_distance` | `1.8` [m] | 直線時の最大注視距離 $d_{\max}$ |
| `sub_goal_generator.adaptive_lookahead.curvature_gain` | `1.5` | 曲率に対する短縮ゲイン $k_\kappa$ |
| `sub_goal_generator.adaptive_lookahead.curvature_lookahead` | `2.0` [m] | 曲率評価を行う前方弧長 |
| `sub_goal_generator.adaptive_lookahead.curvature_sample_step` | `0.30` [m] | 弧長リサンプリング間隔 $\Delta s$ |
| `sub_goal_generator.adaptive_lookahead.distance_smoothing_tau` | `0.30` [s] | 注視距離変化の LPF 時定数 $\tau_d$ |
