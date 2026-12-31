# mpc_navigation システム全体設計書

## 1. 概要

`mpc_navigation` は、ROS 2（Jazzy）上で動作する **2.5D 地形認識・3D 障害物対応の MPC（モデル予測制御）ナビゲーションスタック** である。  
すべての主要ナビゲーションノードは `rclcpp_components`（`component_container_mt`）によるコンポーザブルノードとして実装されており、同一プロセス内のゼロコピー通信（Intra-Process Comms）を活用しつつ、以下の特徴を備える。

- **Pure C++ コアと ROS 2 アダプタの明確な分離**:
  - 地形マップ構築（`TerrainMap25D`）、グローバル経路計画（`GlobalPlannerCore` / `TerrainAStar`）、サブゴール生成（`SubGoalGeneratorCore`）、局所 MPC（`MpcPlannerCore` / `iLQR` / `MPPI`）、ホライズン追従制御（`ControlCore`）のすべてを `mpc_navigation/include/mpc_navigation/core/` 配下に **ROS 2 非依存（Eigen + STL のみ）** で実装している。
  - 各 ROS パッケージ（`global_path_planner`, `sub_goal_generator`, `mpc_path_planner`, `control`）はパラメータ読込・TF 取得・トピック/サービス変換のみを担う薄いラッパーである。
  - これにより ROS 2 環境なしでの高速単体テスト（CTest）や他フレームワークへの移植が可能となっている。
- **3D/2.5D 統一アーキテクチャと 2D LiDAR 互換**:
  - 入力は `sensor_msgs/msg/PointCloud2` に統一されており、`TerrainMap25D` 上で地上走行（`normal`）、空中・水中（`aerial_mode`）、2D 平面 LiDAR（`planar_mode`、外部の `map_tools::ScanToPointCloud` 等で `/scan` → `/cloud` 変換）を単一パイプラインで扱う。
- **多様な移動プラットフォーム対応**:
  - 差動二輪 / スキッドステア（`diff_drive`）、ホロノミック四脚・オムニ（`holonomic`）、アッカーマンステアリング車両（`ackermann`）、ドローン / 水中 ROV（`holonomic` + `aerial_mode` + 高度 PD 制御）をサポートする。

---

## 2. 全体ノード構成・データフロー

PlantUML ソース: [`fig/mpc_navigation_architecture.puml`](fig/mpc_navigation_architecture.puml)

```plantuml
@startuml mpc_navigation_architecture
title mpc_navigation - Overall Node Architecture
skinparam componentStyle rectangle
skinparam shadowing false
left to right direction

package "Inputs (Sensors / SLAM / External)" {
  queue "/scan_matcher/out_points\n(PointCloud2, Live 3D)" as in_pc
  queue "/map_builder/global_map\n(PointCloud2, Static/SLAM)" as in_map_pc
  queue "/scan\n(LaserScan, Optional 2D)" as in_scan
  component "map_tools::ScanToPointCloud\n(Optional External Converter)" as s2p
  queue "/odom\n(Odometry)" as in_odom
  queue "/tf\n(map -> base_link)" as in_tf
  queue "/goal_pose\n(PoseStamped)" as in_goal
  queue "/manual/cmd_vel\n(Twist, External Teleop)" as in_manual
}

package "mpc_navigation_container (component_container_mt / Intra-Process)" {
  rectangle "Navigation Pipeline (mpc_navigation)" {
    component "GlobalPathPlanning\n(global_path_planner_node)\n2.5D TerrainAStar (+ planar_mode)\n+ Path Smoothing & Hysteresis" as gpp
    component "SubGoalGenerator\n(sub_goal_generator_node)\nAdaptive Lookahead\n+ Exponential Smoothing" as sgg
    component "MPCPathPlanning\n(mpc_path_planner_node)\niLQR / MPPI (Runtime Switch)\nTerrainMap25D + Diff/Holo/Ackermann" as mpc
    component "Control\n(control_node)\nHorizon Interpolation + Goal Check\n+ Drone Z-Altitude PD" as ctrl
  }

  rectangle "Safety & Twist Multiplexing (twist_switcher)" {
    component "TwistSwitcher\n(twist_bridge_node)\nAuto/Manual Switch\n+ E-STOP Gate" as sw
  }

  rectangle "Viewer (Optional / Standalone)" {
    component "WebViewer\n(web_viewer)\nHTTP/WS + 3D WebGL / 2D Grid\nGoal / E-STOP / Switch / Joystick\nLaunch / Rosbag / YAML / SysMon" as wview
  }
}

package "Support / Outputs" {
  component "data_logger\n(ros2_common_tools)" as dlog
  database "data_log/\n(CSV Logs)" as disk_log
  database "~/rosbag/\n& config/*.yaml" as disk_web
  actor "Robot / Gazebo Sim" as robot
  actor "Browser\n(PC / Smartphone)" as browser
  queue "/web_viewer/registry\n(Sibling Viewer Discovery)" as wreg
}

in_scan ..> s2p
s2p ..> in_pc : /cloud (planar_mode=true)

in_pc --> gpp
in_map_pc --> gpp
in_pc --> mpc
in_map_pc --> mpc
in_pc --> wview
in_map_pc --> wview
in_odom --> mpc
in_odom --> ctrl
in_odom --> wview
in_tf ..> gpp
in_tf ..> sgg
in_tf ..> mpc
in_tf ..> ctrl
in_tf ..> wview

in_goal --> gpp
in_goal --> sgg
in_goal --> wview

gpp --> sgg : /global_path_planning/path\n/global_path_planning/terrain_cost_map
gpp --> wview : /global_path_planning/path
sgg --> mpc : /mpc_nav/sub_goal
sgg --> wview : /mpc_nav/sub_goal

mpc --> ctrl : /mpc_nav/control_command\n/mpc_nav/control_clock
mpc --> wview : /mpc/opti_path, /mpc/sample_path\n/mpc_nav/nav_status, /mpc_nav/solve_time
mpc --> robot : /mpc_nav/steering_angle

ctrl ..> mpc : /planner/end (Trigger)
mpc ..> gpp : /mpc_nav/global_path_planning/end
mpc ..> sgg : /mpc_nav/sub_goal_generator/end

ctrl --> sw : /auto/cmd_vel
in_manual --> sw
wview --> sw : /manual/cmd_vel\n/twist_bridge/switch\n/twist_bridge/ems
sw --> wview : /twist_bridge/ems_state\n/twist_bridge/current_topic
sw --> robot : /cmd_vel

wview --> in_goal : /goal_pose
wview ..> mpc : /planner/end, /planner/reset\nset_parameters
wview <--> browser : HTTP + WebSocket (0.0.0.0:8081)
wview <--> wreg : simple_slam <-> mpc_navigation
wview --> disk_web : ros2 bag / YAML edit

mpc ..> dlog : data_logger topics
ctrl ..> dlog : data_logger topics
dlog --> disk_log
@enduml
```

---

## 3. エンドツーエンド処理シーケンス

PlantUML ソース: [`fig/mpc_navigation_sequence.puml`](fig/mpc_navigation_sequence.puml)

```plantuml
@startuml mpc_navigation_sequence
title mpc_navigation - End-to-End Navigation Sequence
skinparam shadowing false

actor "User / WebViewer" as USER
participant "GlobalPathPlanning\n(GlobalPlannerCore)" as GPP
participant "SubGoalGenerator\n(SubGoalGeneratorCore)" as SGG
participant "MPCPathPlanning\n(MpcPlannerCore)" as MPC
participant "Control\n(ControlCore)" as CTRL
participant "TwistSwitcher\n(twist_bridge_node)" as SW
participant "Robot / Sim" as ROBOT

== Navigation Start ==
USER -> GPP : /goal_pose (PoseStamped)
USER -> SGG : /goal_pose (PoseStamped)

loop Global Planning Cycle (default 1.0 Hz)
  GPP -> GPP : Rebuild TerrainMap25D\n(map_cloud + scan_cloud)
  GPP -> GPP : evaluate_path + hysteresis\nTerrainAStar + 4-iter smooth
  GPP -> SGG : /global_path_planning/path (Path)\n/global_path_planning/terrain_cost_map (OccupancyGrid)
end

loop Sub-Goal Cycle (default 10 Hz)
  SGG -> SGG : Nearest point + ahead curvature\nAdaptive lookahead + LPF\nObstacle-cell skip
  SGG -> MPC : /mpc_nav/sub_goal (PoseStamped)
end

loop Local MPC Cycle (default 10 Hz)
  MPC -> MPC : Update local TerrainMap25D -> GridMap + ESDF\nSolve iLQR or MPPI (6-state / 3-input)
  MPC -> CTRL : /mpc_nav/control_clock (1 kHz synced clock)\n/mpc_nav/control_command (ControlCommand)
  MPC -> USER : /mpc/opti_path, /mpc/sample_path\n/mpc_nav/solve_time, /mpc_nav/nav_status
end

loop Control Cycle (default 50 Hz)
  CTRL -> CTRL : ctrl_t = get_now() - cmd.stamp\nLinear interp optimal_twists\n+ Optional Drone Z PD
  CTRL -> SW : /auto/cmd_vel (Twist)
  SW -> ROBOT : /cmd_vel (Twist, if Auto & !EMS)
end

== Goal Reached ==
CTRL -> CTRL : pos, angle, speed, yaw_rate < threshold
CTRL -> SW : /auto/cmd_vel = 0 (or hover vz)
CTRL -> MPC : service /planner/end (Trigger)
MPC -> CTRL : control_enabled = false
MPC -> SGG : service /mpc_nav/sub_goal_generator/end
MPC -> GPP : service /mpc_nav/global_path_planning/end
@enduml
```

---

## 4. 座標系（TF ツリー）と時刻同期設計

### 4.1 座標系

| 親フレーム | 子フレーム | 提供元 | 参照ノード | 用途 |
| --- | --- | --- | --- | --- |
| `map` | `odom` | SLAM（例: `simple_slam`）または Gazebo GT | 全ノード（TF 経由） | 大域ドリフト補正 |
| `odom` | `base_link` | オドメトリ / LIO / シミュレータ | 全ノード（TF 経由） | ロボット現在位置・姿勢（`map -> base_link` を参照） |
| `base_link` | センサフレーム（`velodyne` 等） | URDF / `static_transform_publisher` | `GlobalPathPlanning`, `MPCPathPlanning`, `WebViewer` | `PointCloud2` の `map` 座標系への変換 |

- 全タイマーコールバックでの TF 存在確認は `tf_buffer_.canTransform(..., tf2::durationFromSec(0.0))` による **非ブロッキングチェック** を採用し、`component_container_mt` のスレッドプール枯渇を防止している。

### 4.2 時刻同期と `use_sim_time` 対応

- `MPCPathPlanning` は `extension_node::publish_clock("/mpc_nav/control_clock", 1ms)` で自身のノードクロック（`this->now()`）を配信し、同時に `ControlCommand.header.stamp` にも `this->now()` を付与する。
- `Control` は `subscribe_clock("/mpc_nav/control_clock")` で同期した時刻 `this->get_now()` を参照し、経過時間 $\Delta t = t_{\text{now}} - t_{\text{cmd}}$ によりホライズン制御列を線形補間する。
- 全ノードが `this->now()` を使用することで、実機（ウォールクロック）と Gazebo シミュレーション（`use_sim_time:=true`）の両方で時刻基準が完全に一致する。

---

## 5. ノード間主要トピック・サービス・カスタムメッセージ

### 5.1 トピック一覧

| 種別 | トピック名（デフォルト） | 型 | 送信元 | 受信先 | QoS / 備考 |
| --- | --- | --- | --- | --- | --- |
| Input | `/scan_matcher/out_points` | `sensor_msgs/PointCloud2` | LiDAR / SLAM | `GlobalPathPlanning`, `MPCPathPlanning`, `WebViewer` | `best_effort(5)`（ライブ点群） |
| Input | `/map_builder/global_map` | `sensor_msgs/PointCloud2` | SLAM / Map Loader | `GlobalPathPlanning`, `MPCPathPlanning`, `WebViewer` | `transient_local().reliable()(1)`, IntraProcess 無効 |
| Input | `/odom` | `nav_msgs/Odometry` | SLAM / Odometry | `MPCPathPlanning`, `Control`, `WebViewer` | `reliable(10)`（現在速度） |
| Input | `/goal_pose` | `geometry_msgs/PoseStamped` | `WebViewer` / RViz | `GlobalPathPlanning`, `SubGoalGenerator`, `WebViewer` | 最終目標姿勢 |
| Internal | `/global_path_planning/path` | `nav_msgs/Path` | `GlobalPathPlanning` | `SubGoalGenerator`, `WebViewer` | `reliable(10)`（3D 経路） |
| Internal | `/global_path_planning/terrain_cost_map` | `nav_msgs/OccupancyGrid` | `GlobalPathPlanning` | `SubGoalGenerator`, `WebViewer` | `transient_local().reliable()(1)`, IntraProcess 無効 |
| Internal | `/mpc_nav/sub_goal` | `geometry_msgs/PoseStamped` | `SubGoalGenerator` | `MPCPathPlanning`, `WebViewer` | `reliable(10)`（局所目標） |
| Internal | `/mpc_nav/control_clock` | `builtin_interfaces/Time` | `MPCPathPlanning` | `Control` | `reliable(10)`（1 kHz 時刻同期） |
| Internal | `/mpc_nav/control_command` | `mpc_msgs/ControlCommand` | `MPCPathPlanning` | `Control`, `WebViewer` | `reliable(10)`（最適速度列＋制御パラメータ） |
| Output | `/auto/cmd_vel` | `geometry_msgs/Twist` | `Control` | `TwistSwitcher`, `WebViewer` | `reliable(10)`（自動走行速度指令） |
| Output | `/cmd_vel` | `geometry_msgs/Twist` | `TwistSwitcher` | Robot / Gazebo | 最終出力速度指令 |
| Output | `/mpc_nav/steering_angle` | `std_msgs/Float32` | `MPCPathPlanning` | Robot（Ackermann） | 前輪操舵角 [rad] |
| Viz | `/mpc/opti_path`, `/mpc/sample_path` | `Path`, `MarkerArray` | `MPCPathPlanning` | `WebViewer`, RViz | 予測軌道・MPPI サンプル軌道 |
| Viz | `/mpc/terrain_cost_map` | `nav_msgs/OccupancyGrid` | `MPCPathPlanning` | RViz 等 | 購読者がいる時のみ配信 |
| Status | `/mpc_nav/nav_status`, `/mpc_nav/solve_time` | `String`, `Float32` | `MPCPathPlanning` | `WebViewer` | `"standby"/"running"/"reset"/"end"`, 計算時間 [s] |

### 5.2 サービス一覧

| サービス名 | 型 | サーバ | クライアント | 役割 |
| --- | --- | --- | --- | --- |
| `/planner/end` | `std_srvs/Trigger` | `MPCPathPlanning` | `Control`, `WebViewer` | 目標到達・ユーザー停止時に MPC と上流ノードを停止 |
| `/planner/reset` | `std_srvs/SetBool` | `MPCPathPlanning` | `WebViewer` | プランナ内部状態のリセットと停止 |
| `/mpc_nav/sub_goal_generator/end` | `std_srvs/Trigger` | `SubGoalGenerator` | `MPCPathPlanning` | サブゴール生成の停止・状態クリア |
| `/mpc_nav/global_path_planning/end` | `std_srvs/Trigger` | `GlobalPathPlanning` | `MPCPathPlanning` | グローバル経路計画の停止・状態クリア |
| `/mpc_path_planner_node/set_parameters` | `rcl_interfaces/SetParameters` | `MPCPathPlanning` | `WebViewer` | `ilqr` ⇔ `mppi` の動的切替 |
| `/twist_bridge/ems` | `std_srvs/SetBool` | `TwistSwitcher` | `WebViewer` | 非常停止（E-STOP）の有効化/解除 |

### 5.3 カスタムメッセージ（`mpc_msgs`）

- **`ControlParams.msg`**: `header`, `bool control_enabled`, `bool holonomic`, `float64 dt`, `geometry_msgs/Pose target_pose`
- **`TwistMultiArray.msg`**: `header`, `geometry_msgs/TwistStamped[] twists`
- **`ControlCommand.msg`**: `header`, `ControlParams control_params`, `TwistMultiArray optimal_twists`

---

## 6. 各モジュール詳細設計書

| モジュール | Pure C++ コアクラス | ROS 2 コンポーネント | 詳細設計書 |
| --- | --- | --- | --- |
| 2.5D 地形マップ・フットプリント | `TerrainMap25D`, `FootprintConfig` | `terrain_ros_adapter`, `footprint_ros_param` | [`01_terrain_map_design.md`](01_terrain_map_design.md) |
| グローバル経路計画 | `GlobalPlannerCore`, `TerrainAStar` | `GlobalPathPlanning` (`global_path_planner`) | [`02_global_planner_design.md`](02_global_planner_design.md) |
| サブゴール生成 | `SubGoalGeneratorCore` | `SubGoalGenerator` (`sub_goal_generator`) | [`03_sub_goal_generator_design.md`](03_sub_goal_generator_design.md) |
| 局所 MPC 経路計画 | `MpcPlannerCore`, `KinematicModel`, `iLQRPathPlanner`, `MPPIPathPlanner` | `MPCPathPlanning` (`mpc_path_planner`) | [`04_mpc_path_planner_design.md`](04_mpc_path_planner_design.md) |
| 追従制御・安全停止 | `ControlCore` | `Control` (`control`) + `TwistSwitcher` | [`05_control_design.md`](05_control_design.md) |
| Web 可視化・運用管理 | `WebViewerServer`, `ManagedProcess`, `SystemMonitor` | `WebViewer` (`mpc_navigation`) | [`06_web_viewer_design.md`](06_web_viewer_design.md) |

---

## 7. パッケージ・ディレクトリ構成

```text
mpc_navigation/
├── mpc_navigation/                    # 統合パッケージ・Pure C++ コア・WebViewer・Sim
│   ├── include/mpc_navigation/
│   │   ├── core/                      # ROS 2 非依存 Pure C++ コア (Eigen + STL)
│   │   │   ├── terrain/               # terrain_map_25d.hpp, footprint.hpp
│   │   │   ├── global_planner/        # global_planner_core.hpp, terrain_a_star.hpp
│   │   │   ├── sub_goal/              # sub_goal_generator_core.hpp
│   │   │   ├── local_planner/         # mpc_planner_core.hpp, motion_model.hpp, ilqr.hpp, mppi.hpp, ...
│   │   │   ├── control/               # control_core.hpp
│   │   │   └── types/                 # grid_map.hpp（数学ユーティリティは common_utils/utility/math_utils.hpp を共有）
│   │   ├── ros/                       # PointCloud2 / OccupancyGrid / Footprint パラメータ変換
│   │   └── viewer/                    # web_viewer_component.hpp, web_viewer_server.hpp, web_viewer_system.hpp
│   ├── test/                          # ROS 非依存 CTest 単体テスト (5 スイート)
│   ├── web/                           # オフライン WebGL 3D / 2D UI (index.html, style.css, app.js)
│   ├── config/                        # 全ノード YAML パラメータ設定
│   ├── launch/                        # mpc.launch.py, mpc_3d.launch.py, mpc_web.launch.py, sim_3d.launch.py 等
│   ├── worlds/ & scripts/             # Gazebo Harmonic 3D シミュレーション環境
├── global_path_planner/               # グローバル経路計画 ROS 2 コンポーネント
├── sub_goal_generator/                # サブゴール生成 ROS 2 コンポーネント
├── mpc_path_planner/                  # 局所 MPC 経路計画 ROS 2 コンポーネント
├── control/                           # 追従制御 ROS 2 コンポーネント
├── mpc_terrain/                       # 後方互換ヘッダ転送パッケージ (mpc_navigation/core へ委譲)
├── mpc_msgs/                          # カスタムメッセージ定義
└── doc/                               # 設計ドキュメント & PlantUML 図 (doc/fig/*.puml)
```
