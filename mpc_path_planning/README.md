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
