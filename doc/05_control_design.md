# Control・TwistSwitcher 設計書

## 1. 概要

制御層は、低周期（例: 10 Hz）で生成される MPC の最適ホライズン速度列（`/mpc_nav/control_command`）を高周期（デフォルト 50 Hz）で時間補間して `/auto/cmd_vel` へ出力する **`Control` ノード** と、自動/手動指令の切替および非常停止（E-STOP）ゲートを担う **`TwistSwitcher`（`twist_bridge_node`）** の 2 段構成からなる。

- Pure C++ コア: [`mpc_navigation/include/mpc_navigation/core/control/control_core.hpp`](../mpc_navigation/include/mpc_navigation/core/control/control_core.hpp)
- ROS 2 コンポーネント: [`control/include/control/control_component.hpp`](../control/include/control/control_component.hpp)

---

## 2. ホライズン追従・目標収束・高度制御（`ControlCore`）

`ControlCore::step(robot, now_sec)` は制御タイマー周期ごとに以下を実行する。

### 2.1 時刻同期に基づく線形補間

MPC から受信した `ControlHorizon` に対し、同期クロックからの経過時間を算出する：

$$t_{\text{ctrl}} = \max\!\left(0,\; t_{\text{now}} - t_{\text{stamp}}\right), \qquad n_0 = \left\lfloor \frac{t_{\text{ctrl}}}{\Delta t} \right\rfloor, \qquad \beta = \frac{t_{\text{ctrl}} - n_0 \Delta t}{\Delta t} \in [0, 1)$$

$n_0 < N_{\text{twists}}$ のとき、隣接 2 ステップ間を線形補間した制御入力を出力する：

$$\mathbf{u}(t) = \mathbf{v}_{n_0} + \beta (\mathbf{v}_{\min(n_0 + 1, N-1)} - \mathbf{v}_{n_0})$$

- $n_0 \ge N_{\text{twists}}$（ホライズン期限切れ）の場合は `sequence_expired=true` を返し、古い指令の継続出力を防止する。

### 2.2 目標到達判定（Goal Convergence）

次の 4 条件をすべて満たしたとき `goal_reached=true` とし、ホライズンを破棄して停止指令（高度制御有効時はホバリング維持）を出力する：

1. **位置誤差**:
   $$d_{\text{tar}} = \begin{cases} \sqrt{\Delta x^2 + \Delta y^2 + \Delta z^2} & (\text{use\_3d = true}) \\ \sqrt{\Delta x^2 + \Delta y^2} & (\text{use\_3d = false}) \end{cases} < r_{\text{pos}}$$
2. **方位誤差**: $|\operatorname{wrap}(\psi_{\text{tar}} - \psi)| < \theta_{\text{tol}}$
3. **並進速度**: $\sqrt{v_x^2 + v_y^2} \le v_{\min}$
4. **角速度**: $|\omega_z| \le \omega_{\min}$

到達時、`Control` コンポーネントは `/planner/end`（`std_srvs/Trigger`）を非同期呼び出しし、`MPCPathPlanning` → `SubGoalGenerator` → `GlobalPathPlanning` の全パイプラインをクリーンに停止させる。

### 2.3 ドローン / 水中 ROV 向け高度 PD 制御

`enable_altitude_control=true` のとき、目標高度 $z_{\text{tar}}$ を $[z_{\min}, z_{\max}]$ にクランプし、以下の PD 制御で鉛直速度 $v_z$ を生成する：

$$v_z = \operatorname{clamp}\!\left(K_p (z_{\text{tar}} - z) - K_d \dot{z},\; -v_{z,\max},\; v_{z,\max}\right)$$

- 待機時・停止時・目標到達後も最後の目標高度 `hover_altitude_` を記憶し、ホバリング（定点高度維持）を継続する。

---

## 3. ROS 2 コンポーネント（`Control`）設計と安全性

- **クロック同期**:
  - `subscribe_clock("/mpc_nav/control_clock", rclcpp::QoS(10).reliable())` で `MPCPathPlanning` のクロックを受信し、`this->get_now().seconds()` を `ControlCore::step()` へ渡す。
- **排他制御（`component_container_mt` 対応）**:
  - `state_mutex_` により `odom_vel_` と `core_`（`cmd_sub_` コールバックからの `set_command()` と `timer_` コールバックからの `step()`）の同時アクセスを保護する。
- **終了時安全停止**:
  - デストラクタ `~Control()` では `if (rclcpp::ok() && cmd_vel_pub_)` を確認した上でゼロ `Twist` を配信する。

---

## 4. `TwistSwitcher` との安全連携

`Control` の出力は直接ロボットには送られず、`twist_switcher`（`twist_bridge_node`）を経由する。

| 項目 | トピック / サービス | 役割 |
| --- | --- | --- |
| 自動入力 | `/auto/cmd_vel` (`Twist`) | `Control` が出力する自律走行指令 |
| 手動入力 | `/manual/cmd_vel` (`Twist`) | ゲームパッド / WebViewer ジョイスティック等からの手動指令 |
| モード切替 | `/twist_bridge/switch` (`String`) | 出力ソースを `"/auto/cmd_vel"` または `"/manual/cmd_vel"` に切替 |
| 非常停止 | `/twist_bridge/ems` (`SetBool`) | `true` で即座に `/cmd_vel` を 0 固定（全入力遮断） |
| 状態配信 | `/twist_bridge/ems_state` (`Bool`), `/twist_bridge/current_topic` (`String`) | WebViewer の状態表示および **モード不一致警告**（Manual 選択中に `/auto/cmd_vel` が出ている、または Auto 選択中に `/manual/cmd_vel` が出ている場合の警告表示）に利用 |

---

## 5. 主要パラメータ一覧

設定ファイル: [`mpc_navigation/config/control_param.yaml`](../mpc_navigation/config/control_param.yaml)

| パラメータ名 | デフォルト値 | 説明 |
| --- | --- | --- |
| `control.control_period` | `0.02` [s] | 制御出力周期（50 Hz） |
| `control.use_3d` | `true` | 3D 距離による目標到達判定 |
| `control.enable_altitude_control` | `false` | ドローン / ROV 向け Z 高度 PD 制御の有効化 |
| `control.default_altitude` | `1.2` [m] | 初期ホバリング目標高度 |
| `control.min_altitude`, `max_altitude` | `0.4`, `6.0` [m] | 許容高度下限・上限 |
| `control.altitude_kp`, `altitude_kd`, `max_vz` | `1.4`, `0.35`, `0.8` | 高度 PD ゲインおよび最大昇降速度 [m/s] |
| `control.goal_range.position` | `0.25` [m] | 目標到達とみなす位置誤差上限 |
| `control.goal_range.angle` | `5.0` [deg] | 目標到達とみなす方位誤差上限 |
| `control.goal_range.min_vel`, `min_angular` | `0.2` [m/s], `0.2` [rad/s] | 目標到達とみなす停止速度・角速度上限 |
