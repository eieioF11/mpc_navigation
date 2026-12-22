# mpc_path_planning

## launch
### 2D モード
```bash
ros2 launch mpc_path_planning mpc.launch.py
```

プランナーを引数で指定して起動する場合（`mppi` / `ilqr`）：
```bash
ros2 launch mpc_path_planning mpc.launch.py planner_type:=mppi
ros2 launch mpc_path_planning mpc.launch.py planner_type:=ilqr
```

### 3D (2.5D 地形・3D障害物) モード
現在スキャン点群 (`pointcloud_topic`) に加えてマップ点群 (`map_pointcloud_topic`、既定 `/map_builder/global_map`) を統合し、ロボットから見えない死角の障害物も考慮して全パイプラインを起動します：
```bash
ros2 launch mpc_path_planning mpc_3d.launch.py pointcloud_topic:=/scan_matcher/out_points map_pointcloud_topic:=/map_builder/global_map
```
マップ点群を無効化して現在スキャンのみで動かす場合：
```bash
ros2 launch mpc_path_planning mpc_3d.launch.py map_pointcloud_topic:=""
```

### 実行中のプランナー切り替え
```bash
ros2 param set /mpc_path_planning_node mpc_path_planning.planner_type mppi
ros2 param set /mpc_path_planning_node mpc_path_planning.planner_type ilqr
```

### rviz
```bash
ros2 launch mpc_path_planning rviz.launch.py
```

### Web Viewer (`simple_slam` 互換スタイル)
Web Viewer のみを単体起動（ブラウザから `Nav Launch` で起動・停止も可能）：
```bash
ros2 launch mpc_path_planning web_viewer.launch.py web_port:=8081
```
ナビゲーション一式と Web Viewer を同時起動：
```bash
# 3D (2.5D 地形) モード + Web Viewer
ros2 launch mpc_path_planning mpc_web.launch.py use_3d:=true planner_type:=mppi pointcloud_topic:=/scan_matcher/out_points web_port:=8081

# 2D モード + Web Viewer
ros2 launch mpc_path_planning mpc_web.launch.py use_3d:=false web_port:=8081
```
起動後、ブラウザで `http://<ホストIP>:8081` にアクセスします。
- **Set Goal (`G` キー)**: 3D マップ（TerrainMap25D の標高に自動スナップ）または 2D Grid 上でクリック＆ドラッグしてゴール位置・姿勢 (`/goal_pose`) を設定
- **iLQR / MPPI 切替**: 上部バーから実行中にプランナーを切り替え可能（MPPI 時は `/mpc/sample_path` のサンプル軌道を表示）
- **3D TerrainMap25D**: `PointCloud2` から 2.5D 標高＋走行コストメッシュを生成・カラー切替（`Cost + Elevation` / `Elevation` / `Traversability Cost`）
- **管理機能**: Launch 起動/停止、Rosbag 録画/削除、System Monitor (JSK PieChart)、`/rosout` ログ、YAML パラメータ編集、PC シャットダウン

### 3D ナビゲーションテスト用 Gazebo (`gz sim`) 環境
スロープ（登坂可 10° / 登坂不可 35°）・高架デッキ（高さ 0.8m + デッキ上障害物）・スラローム障害物・通過可能アーチ（頭上 1.45m）と通過不可オーバーハング（高さ 0.42m）・段差（0.28m）を備えたオフライン完結型テストワールドです。

Gazebo + 3D ナビゲーション + Web Viewer を一括起動：
```bash
ros2 launch mpc_path_planning sim_3d.launch.py
```
プランナー指定や GUI なし（ヘッドレス）起動：
```bash
ros2 launch mpc_path_planning sim_3d.launch.py planner_type:=mppi
ros2 launch mpc_path_planning sim_3d.launch.py headless:=true
```
Gazebo とブリッジのみ起動（`simple_slam` 併用時など）：
```bash
ros2 launch mpc_path_planning sim_3d.launch.py launch_nav:=false launch_web:=false publish_gt_tf:=false lidar_topic:=/tugbot/points
```
