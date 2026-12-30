# MPC Path Planner 設計書

## 1. 概要

`MPCPathPlanning` は、ロボットの現在状態（TF 姿勢・`/odom` 速度）、局所 `TerrainMap25D` から生成したコストマップ、および目標姿勢（`/mpc_nav/sub_goal` または `/goal_pose`）を入力として、有限ホライズン $T$ の最適速度制御列 $u_{0 \dots T-1}$ をリアルタイムに算出する局所経路計画モジュールである。

**iLQR（勾配法・高速/決定論的）** と **MPPI（サンプリング法・非凸回避に強い）** の 2 つのソルバを同一インタフェース（`BasePathPlanner`）で抽象化しており、ROS 2 動的パラメータによる **実行時切替** に対応する。

- Pure C++ コア:
  - [`mpc_planner_core.hpp`](../mpc_navigation/include/mpc_navigation/core/local_planner/mpc_planner_core.hpp)（コーディネータ）
  - [`motion_model.hpp`](../mpc_navigation/include/mpc_navigation/core/local_planner/motion_model.hpp)（統一運動学モデル + 解析ヤコビアン）
  - [`ilqr.hpp`](../mpc_navigation/include/mpc_navigation/core/local_planner/ilqr.hpp)（Box-iLQR + ESDF バリア）
  - [`mppi.hpp`](../mpc_navigation/include/mpc_navigation/core/local_planner/mppi.hpp)（並列 MPPI + ESDF バリア）
  - [`base_path_planner.hpp`](../mpc_navigation/include/mpc_navigation/core/local_planner/base_path_planner.hpp), [`planner_factory.hpp`](../mpc_navigation/include/mpc_navigation/core/local_planner/planner_factory.hpp), [`param.hpp`](../mpc_navigation/include/mpc_navigation/core/local_planner/param.hpp)
- ROS 2 コンポーネント:
  - [`mpc_path_planner/include/mpc_path_planner/mpc_path_planner_component.hpp`](../mpc_path_planner/include/mpc_path_planner/mpc_path_planner_component.hpp)

---

## 2. 統一 6 状態 / 3 入力 運動学モデル（`KinematicModel`）

全プラットフォームを共通の状態ベクトル $\mathbf{x} \in \mathbb{R}^6$、制御入力 $\mathbf{u} \in \mathbb{R}^3$ で表現する。

| モデル (`motion_model`) | 状態ベクトル $\mathbf{x} = [x_0, x_1, x_2, x, y, \psi]^T$ | 制御入力 $\mathbf{u} = [u_0, u_1, u_2]^T$ | Twist 変換 `[vx, vy, wz]` |
| --- | --- | --- | --- |
| **`diff_drive`** | $[v_x, 0, \omega, x, y, \psi]^T$ | $[v_x, 0, \omega]^T$ | $[u_0, 0, u_2]^T$ |
| **`holonomic`** | $[v_x, v_y, \omega, x, y, \psi]^T$ | $[v_x, v_y, \omega]^T$ | $[u_0, u_1, u_2]^T$ |
| **`ackermann`** | $[v, 0, \delta, x, y, \psi]^T$（後輪軸基準） | $[v, 0, \delta]^T$（$\delta$: 前輪操舵角） | $[u_0, 0, \frac{u_0}{L}\tan\delta]^T$ |

### 2.1 離散ダイナミクスと斜面投影

アクチュエータの一次遅れ（時定数 $\tau_{xy}, \tau_\theta$、LPF ゲイン $a_v = \frac{\Delta t}{\Delta t + \tau_{xy}}$, $a_\theta = \frac{\Delta t}{\Delta t + \tau_\theta}$）および 3D 斜面での水平射影 $\Delta t_h = \Delta t \cdot \text{clamp}(\cos\theta_{\text{pitch}}, 0.3, 1.0)$（`planar_mode` 時は $1.0$ 固定）を組み込む：

- **DiffDrive / Holonomic**:
  $$x_{k+1} = x_k + \Delta t_h (\cos\psi_k u_0 - \sin\psi_k u_1), \quad y_{k+1} = y_k + \Delta t_h (\sin\psi_k u_0 + \cos\psi_k u_1), \quad \psi_{k+1} = \psi_k + \Delta t \cdot u_2$$
- **Ackermann（後輪軸バイシクルモデル）**:
  $$v_{k+1} = (1 - a_v) v_k + a_v u_0, \qquad \delta_{k+1} = \operatorname{clamp}((1 - a_\theta) \delta_k + a_\theta u_2,\, -\delta_{\max},\, \delta_{\max})$$
  $$x_{k+1} = x_k + \Delta t_h \cos\psi_k v_{k+1}, \quad y_{k+1} = y_k + \Delta t_h \sin\psi_k v_{k+1}, \quad \psi_{k+1} = \psi_k + \Delta t \frac{v_{k+1}}{L}\tan(\delta_{k+1})$$
- **解析ヤコビアン（`jacobian()`）**:
  - 数値微分に代えて厳密な解析ヤコビアン $F_x = \partial f/\partial x \in \mathbb{R}^{6\times 6}$, $F_u = \partial f/\partial u \in \mathbb{R}^{6\times 3}$ を iLQR へ供給し、計算高速化と数値安定性を両立している。
  - Ackermann モデルの現在操舵角はオドメトリ $(v_x, \omega_z)$ から $\hat{\delta} = \operatorname{atan}(L \omega_z / v_x)$ で推定し、低速時（$|v_x| \le 0.05\text{ m/s}$）は前回指令角 `last_steer_angle_` へフォールバックする。

---

## 3. ソルバ詳細

### 3.1 `iLQRPathPlanner`（Box-iLQR + ESDF バリア）

1. **コスト関数**:
   $$J = (\mathbf{x}_T - \mathbf{x}_{\text{tar}})^T Q_T (\mathbf{x}_T - \mathbf{x}_{\text{tar}}) + \sum_{k=0}^{T-1} \left[(\mathbf{x}_k - \mathbf{x}_{\text{tar}})^T Q (\mathbf{x}_k - \mathbf{x}_{\text{tar}}) + \mathbf{u}_k^T R \mathbf{u}_k + w_{\Delta u} \|\mathbf{u}_k - \mathbf{u}_{k-1}\|^2 + c_{\text{obs}}(\mathbf{x}_k)\right]$$
   - 対角重み行列検出（`is_Q_diag_`, `is_R_diag_`, `is_QT_diag_`）により、対角時はベクトル積で高速評価する。
   - 障害物コストは 101 要素 LUT（`obs_level_lut_`）と **2 パス Chamfer ESDF（符号付き距離場）** による連続勾配・ヘッシアン評価を組み合わせ、Ackermann 車両では後輪・前輪の 2 点チェックを行う。
2. **最適化アルゴリズム**:
   - ウォームスタート（前回解のシフト）＋障害物回避マルチシード初期軌道候補の評価。
   - **Backward Pass**: Levenberg-Marquardt 正則化（`reg_init`, `reg_factor`, `[reg_min, reg_max]`）付きで $Q_{uu}$ を正定値化し、制御上下限（Box 制約）を考慮したフィードバックゲイン $K_k$・フィードフォワード $\mathbf{k}_k$ を算出。
   - **Forward Pass**: バックトラッキング・ラインサーチによりコスト減少が確認された軌道を採用し、`cost_tol` 以下または `max_iter` で終了。
3. **非ホロノミック車両の目標到達制御**:
   - **DiffDrive**: `terminal_distance` 圏内へ入るとヒステリシス付き到達圏モード（`in_terminal_zone_`）へ移行し、位置固定でその場旋回 P 制御により最終方位角 $\psi_{\text{tar}}$ を `yaw_stop_tol` 以内に収束させる。
   - **Ackermann**: 最小旋回半径 $R_{\min} = L / \tan\delta_{\max}$ に基づく遠距離見越し方位設定と、ゴールが後方にある場合の **切り返し後退モード（`reverse_mode_`）** ヒステリシスを備える。

### 3.2 `MPPIPathPlanner`（並列 Model Predictive Path Integral）

1. **サンプル生成（OpenMP 並列 + スレッド独立 RNG）**:
   - `K` 本のロールアウト（デフォルト 500）を OpenMP で並列展開。データ競合・偽共有を防ぐためスレッドごとに独立した `std::mt19937_64`（`thread_rngs_`）を保持する。
   - 制御上下限に基づく有効標準偏差クランプ（`eff_std_nom_` / `eff_std_exp_`）と時間相関ノイズ（AR(1)）を用いて滑らかな探索軌道を生成。
2. **コスト評価と ESDF**:
   - `set_map()` 時に 2 パス Chamfer 距離変換で外側距離 $d_{\text{out}}$ と内側距離 $d_{\text{in}}$ から符号付き距離場（ESDF `sdf_`）を構築し、ロールアウト中の各ステップで $O(1)$ の安全距離バリア評価を行う。
3. **重み更新と適応温度チューニング**:
   - Softmax 重み $w_m \propto \exp\!\left(-\frac{S_m - S_{\min}}{\lambda}\right)$ で摂動を重み付き平均し、移動平均窓（`window_size`）で平滑化。
   - `lambda_auto_tuning=true` 時は有効サンプル数（ESS）に基づき温度パラメータ $\lambda$ を自動調整する。

---

## 4. ROS 2 コンポーネント（`MPCPathPlanning`）設計とスレッド安全性

- **排他制御（`component_container_mt` 対応）**:
  - `cloud_mutex_`: `cached_map_points_`, `cached_scan_points_`, `last_terrain_build_` を保護。
  - `state_mutex_`: `odom_vel_`, `control_params_`, `last_robot_{x,y,z,yaw}_` を保護。
  - `MpcPlannerCore::mutex_`: 動的パラメータ変更による `switch_planner()`、マップ更新、計画タイマーの `solve()` をスレッドセーフに調停。
- **時刻同期**:
  - `publish_clock("/mpc_nav/control_clock", 1ms)` と `cmd.header.stamp = this->now()` により、`Control` 側とのクロック一貫性を実機・`use_sim_time` 双方で保証する。
- **安全なシャットダウン**:
  - `stop_cmd()` および `clear_samples_marker()` は `if (!rclcpp::ok() || !pub) return;` でガードし、終了時のデストラクタ例外を防止する。
- **実行時プランナ切替**:
  - `add_on_set_parameters_callback` により `mpc_path_planner.planner_type`（`"ilqr"` / `"mppi"`）を実行時に変更可能。切替時に旧サンプルマーカーを `DELETEALL` で消去する。

---

## 5. 主要パラメータ一覧

設定ファイル: [`mpc_navigation/config/mpc_path_planner_param.yaml`](../mpc_navigation/config/mpc_path_planner_param.yaml)

| パラメータ名 | デフォルト値 | 説明 |
| --- | --- | --- |
| `mpc_path_planner.planner_type` | `"mppi"`（`sim_3d` では `"ilqr"`） | 使用ソルバ（`"ilqr"` / `"mppi"`、実行時切替可） |
| `mpc_path_planner.motion_model` | `""`（`holonomic` フラグで自動決定） | `"diff_drive"` / `"holonomic"` / `"ackermann"` |
| `mpc_path_planner.planning_period` | `0.1` [s] | 局所 MPC 計画周期（10 Hz） |
| `mpc_path_planner.mpc.T`, `dt` | `40`, `0.01`（構成により `0.1`） | 予測ホライズンステップ数・刻み幅 |
| `mpc_path_planner.mpc.weight.state` | `[10, 0, 1, 800, 800, 0]` | 状態重み行列 $Q$ 対角成分 `[vx, vy, w, x, y, yaw]` |
| `mpc_path_planner.mpc.weight.control` | `[2, 0, 5]` | 制御重み行列 $R$ 対角成分 `[u0, u1, u2]` |
| `mpc_path_planner.mpc.weight.terminal` | `[0, 0, 0, 1200, 1200, 1]` | 終端重み行列 $Q_T$ 対角成分 |
| `mpc_path_planner.mpc.obstacle_cost` | `2000.0` | 障害物ペナルティ係数 |
| `mpc_path_planner.min_vel`, `max_vel` | `[-0.3, 0, -1.0]`, `[0.3, 0, 1.0]` | 速度上下限 `[vx, vy, w]`（Ackermann 時は `u2` を `±max_steer_angle` に自動設定） |
| `mpc_path_planner.ackermann.wheelbase`, `max_steer_angle` | `0.54` [m], `0.58` [rad] | アッカーマン車両のホイールベースと最大操舵角 |
| `mpc_path_planner.ilqr.max_iter`, `u_diff_weight`, `yaw_stop_tol` | `15`, `20.0`, `0.05` | iLQR 最大反復数・制御変化率重み・最終方位停止許容角 |
| `mpc_path_planner.mppi.K`, `lambda`, `alpha`, `sigma` | `500`, `1.0`, `0.2`, `[0.5, 1e-4, 2.5]` | MPPI サンプル数・温度・相関係数・ノイズ分散 |
