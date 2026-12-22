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
`PointCloud2` を直接入力として、全パイプライン（`global_path_planning` / `sub_goal_generator` / `mpc_path_planning` / `control`）を 2.5D/3D モードで起動します：
```bash
ros2 launch mpc_path_planning mpc_3d.launch.py pointcloud_topic:=/scan_matcher/out_points
```
グローバル用とローカル用で別の点群トピックを使う場合：
```bash
ros2 launch mpc_path_planning mpc_3d.launch.py pointcloud_topic:=/velodyne_points global_pointcloud_topic:=/map_points planner_type:=ilqr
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
