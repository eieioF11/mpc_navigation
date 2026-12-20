# mpc_path_planning

## launch
### mpc
```bash
ros2 launch mpc_path_planning mpc.launch.py
```

プランナーを引数で指定して起動する場合（`mppi` / `ilqr`）：
```bash
ros2 launch mpc_path_planning mpc.launch.py planner_type:=mppi
ros2 launch mpc_path_planning mpc.launch.py planner_type:=ilqr
```

実行中にプランナーを切り替える場合：
```bash
ros2 param set /mpc_path_planning_node mpc_path_planning.planner_type mppi
ros2 param set /mpc_path_planning_node mpc_path_planning.planner_type ilqr
```

### rviz
```bash
ros2 launch mpc_path_planning rviz.launch.py
```
