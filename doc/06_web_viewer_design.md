# WebViewer 設計書

## 1. 概要

`mpc_navigation::WebViewer` は、外部 CDN や RViz に依存せず、LAN 内の PC・タブレット・スマートフォンブラウザから **ナビゲーション可視化・目標設定・手動操縦・非常停止・システム運用管理** を一括で行える内蔵 HTTP / WebSocket サーバコンポーネントである。

- 実装ファイル:
  - [`web_viewer_component.hpp`](../mpc_navigation/include/mpc_navigation/viewer/web_viewer_component.hpp)（ROS 2 コンポーネント・アクション・HTTP ルート）
  - [`web_viewer_server.hpp`](../mpc_navigation/include/mpc_navigation/viewer/web_viewer_server.hpp)（Boost.Beast HTTP + WebSocket サーバ・JSON/バイナリ配信）
  - [`web_viewer_system.hpp`](../mpc_navigation/include/mpc_navigation/viewer/web_viewer_system.hpp)（子プロセス管理・システムメトリクス・Rosbag/DataLog/YAML 管理）
  - [`mpc_navigation/web/`](../mpc_navigation/web/)（`index.html`, `style.css`, `app.js` — 依存ゼロのネイティブ WebGL + Canvas UI）

---

## 2. アーキテクチャ

```plantuml
@startuml web_viewer_architecture
title mpc_navigation WebViewer - Architecture
skinparam componentStyle rectangle
skinparam shadowing false
left to right direction

package "ROS 2 Topics / TF / Services" {
  queue "PointCloud2 (live & global_map)\nOccupancyGrid (terrain_cost_map)" as t_env
  queue "Paths & Markers\n(global_path, opti_path, sample_path)" as t_path
  queue "Goal / SubGoal / Odom / TF\nNavStatus / SolveTime / ControlCmd" as t_nav
  queue "TwistSwitcher\n(ems_state, current_topic, auto/manual cmd_vel)" as t_sw
  queue "/rosout & /web_viewer/registry" as t_sys
}

package "WebViewer (mpc_navigation::WebViewer)" {
  component "ROS 2 Subscribers / Publishers\n+ Reentrant E-STOP CallbackGroup\n+ Local TerrainMap25D Builder" as wv_ros
  component "WebViewerServer\n(Boost.Beast HTTP + WS\n0.0.0.0:8081)" as wv_srv
  component "ManagedProcess\n(Nav Launch / Rosbag\nstdin=/dev/null + PGID)" as wv_proc
  component "SystemMonitor & File Managers\n(/proc, /sys, Rosbag, DataLog CSV,\nYAML Editor, Shutdown)" as wv_sys
}

package "Browser Client (PC / Smartphone)" {
  component "3D WebGL Scene\n(PointCloud, Terrain Mesh, Paths,\nSamples, Footprint, Goal Drop-Line)" as ui_3d
  component "2D Grid Canvas +\nDrone Z Slider & Touch Joystick" as ui_ctrl
  component "Status / E-STOP / Mode-Mismatch Banner\n& Velocity Horizon Chart" as ui_safe
  component "Management Panels\n(Launch, Rosbag, DataLog Live CSV,\nYAML Params, SysMon, Sibling Links)" as ui_mgr
}

t_env --> wv_ros
t_path --> wv_ros
t_nav <--> wv_ros
t_sw <--> wv_ros
t_sys <--> wv_ros

wv_ros --> wv_srv : Binary (0x01..0x06)\n+ JSON Broadcasts
wv_srv <--> wv_proc : nav_start/stop, rosbag_start/stop
wv_srv <--> wv_sys : metrics, rosbag/datalog/config, shutdown

wv_srv <--> ui_3d : WS (/ws)
wv_srv <--> ui_ctrl : WS (/ws)
wv_srv <--> ui_safe : WS (/ws)
wv_srv <--> ui_mgr : HTTP (web/*, /api/data_log/csv) + WS
@enduml
```

---

## 3. 通信プロトコル

### 3.1 WebSocket バイナリフレーム（Server → Client, `/ws`）

点群・経路・地形メッシュは 4 バイト整列リトルエンディアンバイナリで送信し、ブラウザ側では `Float32Array` / `Int8Array` / `Uint8Array` でゼロコピー参照する。

| Byte 0 (`WebBinaryType`) | 名称 | ペイロード構造（Little-Endian） |
| --- | --- | --- |
| `0x01` | `POINT_CLOUD` | `[8B hdr (type, count)][N × 3 × float32 (x, y, z)]` |
| `0x02` | `GLOBAL_PATH` | `[8B hdr (type, count)][N × 3 × float32 (x, y, z)]` |
| `0x03` | `OPTI_PATH` | `[8B hdr (type, count)][N × 3 × float32 (x, y, z)]` |
| `0x04` | `GRID_MAP` | `[28B hdr (w, h, res, ox, oy, oz)][W × H × int8]` |
| `0x05` | `MPPI_SAMPLES` | `[8B hdr (type, vertex_count)][V × 7 × float32 (x, y, z, r, g, b, a)]`（`GL_LINES`） |
| `0x06` | `TERRAIN_MAP` | `[28B hdr (w, h, res, ox, oy, oz)][W × H × float32 elev][W × H × uint8 cost]` |

### 3.2 WebSocket JSON アクション（Client → Server, `type: "action"`）

| カテゴリ | アクション ID | 機能 |
| --- | --- | --- |
| **ナビゲーション制御** | `set_goal`, `stop_nav`, `reset_planner`, `switch_planner` | 3D/2D 目標設定（Z 指定可）、停止（`/planner/end`）、リセット（`/planner/reset`）、`iLQR` ⇔ `MPPI` 動的切替 |
| **安全・手動操縦** | `emergency_stop`, `twist_switch`, `manual_twist` | E-STOP（`/twist_bridge/ems`、専用 Reentrant CallbackGroup で即時応答）、Auto/Manual 切替、ジョイスティック手動指令（タイムアウト自動 0 停止付き） |
| **プロセス管理** | `nav_start`, `nav_stop`, `refresh_launch_files`, `viewer_reset` | Launch ファイルの動的検出・起動/停止、表示クリア |
| **Rosbag 管理** | `rosbag_start`, `rosbag_stop`, `rosbag_list`, `rosbag_delete`, `refresh_topics` | トピック選択記録、一覧・容量表示、安全削除 |
| **Data Logger 管理** | `data_log_list`, `data_log_delete`, `data_log_delete_file` | `data_log/` セッション・CSV 一覧、ディレクトリ/ファイル単位の安全削除 |
| **YAML パラメータ編集** | `config_list`, `config_read`, `config_save_params`, `config_save_raw` | `config/*.yaml` の構造化編集および生テキスト保存 |
| **システム管理** | `system_shutdown` | 稼働中 Rosbag・Nav プロセスを安全停止した上でホストをシャットダウン |

### 3.3 HTTP GET API（Data Logger CSV 閲覧・ライブ追従）

- **`GET /api/data_log/csv?dir=...&session=...&file=...&offset=<bytes>&download=0|1`**:
  - `offset` を指定した差分追記取得（Live リアルタイムプロット更新）に対応。レスポンスヘッダ `X-File-Size`, `X-File-Total-Size`, `X-More`, `X-Truncated` を返す。
  - `download=1` で CSV ダウンロード（最大 64 MB 制限、チャンク最大 8 MB）。パストラバーサル検証により指定ディレクトリ配下の CSV のみ許可する。

---

## 4. 安全機能・UX 設計

- **非常停止（E-STOP）専用コールバックグループ**:
  - `twist_ems_cli_` は独立した `rclcpp::CallbackGroupType::Reentrant`（`twist_cb_group_`）に割り当てており、点群処理や地形マップ再構築中でも低遅延で E-STOP サービスを呼び出せる。
- **モード不一致警告バナー**:
  - `Manual` モード選択中に `/auto/cmd_vel` が非ゼロ出力されている場合、または `Auto` モード選択中に `/manual/cmd_vel` が非ゼロ出力されている場合、E-STOP 同様の視認性の高い警告バナーを表示し、誤発進・モード切替忘れを防止する。
- **手動ジョイスティック・デッドマンタイムアウト**:
  - ブラウザからの `manual_twist` 更新が `manual_timeout_sec`（デフォルト 0.5 s）途絶えると自動でゼロ `Twist` を配信する。
- **姉妹ビューワ自動検出（`/web_viewer/registry`）**:
  - `simple_slam` の `WebViewer`（ポート 8080 等）とレジストリトピックで相互発見し、ヘッダのリンクからワンクリックで遷移できる。
- **子プロセス安全管理（`ManagedProcess`）**:
  - `fork` + `setpgid(0, 0)`・`stdin=/dev/null` で独立プロセスグループとして起動し、停止時は `SIGCONT` → `SIGINT` → `SIGTERM` → `SIGKILL` の順で安全終了する。

---

## 5. 主要パラメータ一覧

設定ファイル: [`mpc_navigation/config/web_viewer_param.yaml`](../mpc_navigation/config/web_viewer_param.yaml)

| パラメータ名 | デフォルト値 | 説明 |
| --- | --- | --- |
| `web_viewer.host`, `port` | `"0.0.0.0"`, `8081` | HTTP / WebSocket 待ち受けアドレスとポート |
| `web_viewer.pose_publish_rate` | `20.0` [Hz] | ロボット姿勢・状態 JSON 配信レート |
| `web_viewer.cloud_rate`, `terrain_rate`, `sample_path_rate` | `5.0`, `2.0`, `10.0` [Hz] | 点群・地形メッシュ・MPPI サンプル配信のレート上限 |
| `web_viewer.max_cloud_points`, `max_sample_paths` | `100000`, `250` | ブラウザ転送時の間引き上限 |
| `web_viewer.terrain.enable` | `true` | ビューワ内 `TerrainMap25D` 3D メッシュ生成の有効化 |
| `web_viewer.manual_control.max_vx`, `max_vy`, `max_vz`, `max_w` | `0.6`, `0.4`, `0.6`, `1.2` | ジョイスティック手動操縦の最大速度 |
| `web_viewer.manual_control.timeout_sec` | `0.5` [s] | 手動操縦デッドマンタイムアウト |
| `web_viewer.default_rosbag_dir`, `default_data_log_dir` | `"~/rosbag"`, 自動検出 | Rosbag および Data Logger の管理ルートディレクトリ |
