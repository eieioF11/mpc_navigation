# mpc_navigation

![workflow](https://github.com/eieioF11/mpc_navigation/actions/workflows/release.yml/badge.svg)

A **2D / 3D (2.5D terrain-aware) MPC navigation stack** for ROS 2 (Jazzy).  
It features a dynamically switchable **iLQR / MPPI** local planner, real-time 2.5D terrain & 3D obstacle mapping (`TerrainMap25D`), an offline built-in **Web Viewer**, and ready-to-run **Gazebo Harmonic 3D simulation environments** for **4WD UGV**, **Ackermann steering car**, **holonomic quadruped**, and **quadrotor drone (UAV)** platforms.

---

## Demo

[![mpc_navigation Demo](https://img.youtube.com/vi/7eHe8_0JnOk/hqdefault.jpg)](https://youtu.be/7eHe8_0JnOk)

- YouTube: https://youtu.be/7eHe8_0JnOk

---

## Features

- **Switchable Local MPC Planners (`mpc_path_planner`)**
  - Supports **iLQR** (Box-iLQR + 2-pass Chamfer ESDF barrier + multi-seed detour + 2-stage goal heading convergence) and **MPPI** (correlated AR(1) noise, adaptive temperature tuning, ESDF barrier), switchable via YAML or at runtime.
  - Supports differential/skid-steer (`motion_model: "diff_drive"`), **Ackermann steering bicycle model** (`motion_model: "ackermann"`, with front/rear two-point ESDF obstacle checking, steering-limit box constraints, and 3-point turn reverse maneuvers), and holonomic robots such as quadrupeds and drones (`motion_model: "holonomic"` / `holonomic: true`).
- **2.5D Terrain & 3D Obstacle Navigation (`mpc_terrain`)**
  - Fuses live 3D LiDAR scans (`/scan_matcher/out_points`) with static/SLAM map point clouds (`/map_builder/global_map`) to evaluate elevation, slope, step height, and 3D overhangs in real time.
  - Supports **drivable ramp climbing** (within `max_slope_deg`), **tunnel / high-arch pass-through** (automatically filtering ceilings above `robot_height`), and **low-overhang avoidance**.
  - **Aerial Mode (`aerial_mode`) for Drones**: Ignores ground curbs/slopes and avoids 3D obstacles strictly within the flight altitude slice.
- **Stabilized Global Planning & Smooth Sub-Goal Generation**
  - 2.5D `TerrainAStar` with collision-checked path smoothing and hysteresis-based replanning (`replan_period`, `replan_hysteresis_ratio`) to prevent high-frequency path flipping and oscillation.
  - Continuous segment interpolation and exponential low-pass smoothing in `sub_goal_generator`.
- **Polygon-List & Circular Robot Footprint Filtering**
  - Configurable `base_link`-frame **polygon vertex list** or **circular radius** footprint that filters robot self-hits from live point clouds and renders in both 3D and 2D Web Viewer views.
- **Built-in Offline Web Viewer**
  - WebGL 3D view (PointCloud2, `TerrainMap25D` mesh, global/MPC paths, MPPI sample trajectories, robot footprint, 3D goal drop-line guide) and 2D Grid view.
  - **Vertical Target Altitude Slider** for drones (`AGL` / `ABS` / `GND` modes, live altitude indicator dot, one-click `Set Z`).
  - Live MPC horizon velocity chart (`vx` / `vy` / `w`), JSK-style CPU/MEM/temperature monitor, Navigation launch control, Rosbag recording/management, and in-browser YAML parameter editor.
- **Gazebo Harmonic 3D Simulation**
  - Switch between **4WD UGV**, **Ackermann steering vehicle**, **holonomic quadruped (with trot gait animation)**, and **quadrotor UAV** with a single `robot_type` launch argument.

---

## Packages

| Package | Description |
|---|---|
| `mpc_navigation` | Integration package hosting the **Web Viewer** (`web_viewer`), **3D Gazebo simulation environments** (`worlds/`, `scripts/`), **centralized launches** (`launch/`, using `component_container_mt`), **centralized YAML configs** (`config/`), and RViz configs |
| `mpc_terrain` | `TerrainMap25D` (2.5D elevation, slope/step check, tunnel ceiling filtering, Chamfer inflation, aerial mode) and polygon/circle footprint filtering |
| `mpc_path_planner` | MPC local planner component (`iLQR` / `MPPI`) |
| `global_path_planner` | 2.5D `TerrainAStar` global path planner (`PointCloud2` input) with path smoothing, hysteresis replanning, and optional `planar_mode` for 2D LiDAR |
| `sub_goal_generator` | Continuous lookahead interpolation and smoothed sub-goal generator component (2D / 3D) |
| `control` | Horizon velocity interpolation (`/cmd_vel`), goal convergence detection, and optional drone Z-altitude PD controller (`linear.z`) |
| `mpc_msgs` | Custom ROS 2 messages (`ControlCommand`, `ControlParams`, `TwistMultiArray`) |

---

## Dependencies

- [ros2_common_tools](https://github.com/eieioF11/ros2_common_tools) (`data_logger`, `extension_node`, `common_utils`)
- `libspdlog-dev`
- *(Optional, for 2D LiDAR `/scan` input)* [map_tools](https://github.com/eieioF11/map_tools) (`scan_to_pointcloud`)
- *(For 3D simulation)* Gazebo Harmonic + `ros-$ROS_DISTRO-ros-gz-sim` + `ros-$ROS_DISTRO-ros-gz-bridge`

---

## Installation

<!--
### Installation with apt

Add the PPA repository by following the instructions below (`rosdep` is also supported once the repository is added):

https://eieiof11.github.io/ppa/

```bash
sudo apt install \
  ros-$ROS_DISTRO-data-logger \
  ros-$ROS_DISTRO-extension-node \
  ros-$ROS_DISTRO-common-utils \
  libspdlog-dev

# Optional: for Gazebo Harmonic 3D simulation
sudo apt install ros-$ROS_DISTRO-ros-gz-sim ros-$ROS_DISTRO-ros-gz-bridge

cd ~/ros2_ws/src
git clone https://github.com/eieioF11/mpc_navigation.git
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```
-->

### Build Manually

```bash
sudo apt install libspdlog-dev

# Optional: for Gazebo Harmonic 3D simulation
sudo apt install ros-$ROS_DISTRO-ros-gz-sim ros-$ROS_DISTRO-ros-gz-bridge

cd ~/ros2_ws/src
git clone --recursive https://github.com/eieioF11/ros2_common_tools.git
git clone https://github.com/eieioF11/mpc_navigation.git
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

---

## 3D Simulation (Gazebo Harmonic)

`sim_3d.launch.py` starts **Gazebo Harmonic**, `ros_gz_bridge`, a static SDF map point cloud publisher, the full 3D navigation stack, and the **Web Viewer** in a single command.

### 1. 4WD UGV (Skid-Steer, Default)

```bash
ros2 launch mpc_navigation sim_3d.launch.py robot_type:=ugv
```

### 2. Ackermann Steering Vehicle (AWD Front-Wheel Steer + Rear-Axle Bicycle Model)

```bash
ros2 launch mpc_navigation sim_3d.launch.py robot_type:=ackermann
```

### 3. Quadruped (Holonomic + Trot Gait Animation + Octagonal Footprint)

```bash
ros2 launch mpc_navigation sim_3d.launch.py robot_type:=quadruped
```

### 4. Drone / Quadrotor UAV (3D Altitude Control + Circular Footprint)

```bash
ros2 launch mpc_navigation sim_3d.launch.py robot_type:=drone
```

### Additional Launch Examples

```bash
# Run with MPPI planner and headless Gazebo server (-s --headless-rendering)
ros2 launch mpc_navigation sim_3d.launch.py robot_type:=quadruped planner_type:=mppi headless:=true

# Integrate with an external SLAM stack (e.g. simple_slam) by disabling GT TF and SDF map publisher
ros2 launch mpc_navigation sim_3d.launch.py publish_gt_tf:=false publish_sim_map:=false

# Unified Autonomous Navigation (Always-on 3 WebViewers: SLAM :8080, Nav :8081, Localization :8082)
# SLAM and Localization are mutually exclusive; attempting to start one while the other is running shows a warning and lets you stop/switch safely.
ros2 launch mpc_navigation autonomous_navigation.launch.py mode:=none robot_type:=ugv
ros2 launch mpc_navigation autonomous_navigation.launch.py mode:=localization map_path:=~/map/<your_map_dir>/map.pcd

# Unified Autonomous Navigation in Gazebo 3D Simulation
ros2 launch mpc_navigation sim_3d_autonomous_navigation.launch.py robot_type:=ugv mode:=slam
ros2 launch mpc_navigation sim_3d_autonomous_navigation.launch.py robot_type:=ugv mode:=localization map_path:=~/map/<your_map_dir>/map.pcd
```

### `sim_3d.launch.py` Arguments

| Argument | Default | Description |
|---|---|---|
| `robot_type` | `ugv` | `ugv` (4WD skid-steer), `ackermann` (4-wheel Ackermann car), `quadruped` (holonomic 4-leg), or `drone` (quadrotor UAV) |
| `planner_type` | `""` | Override MPC planner (`ilqr` or `mppi`). Empty uses YAML default |
| `headless` | `false` | Run Gazebo server-only (`-s --headless-rendering`) without GUI (`gpu_lidar` supported without X11/Wayland) |
| `use_nvidia_gpu` | `auto` | Offload Gazebo rendering & `gpu_lidar` to a discrete NVIDIA GPU via PRIME/EGL (`auto`, `true`, or `false`) |
| `publish_gt_tf` | `true` | Publish 3D ground-truth TF (`map -> base_link`) from Gazebo |
| `publish_sim_map` | `true` | Publish static 3D map `PointCloud2` sampled from the SDF world to `/map_builder/global_map` |
| `launch_nav` | `true` | Also launch `mpc_3d.launch.py` |
| `launch_web` | `true` | Also launch `web_viewer.launch.py` |
| `web_port` / `web_host` | `8081` / `0.0.0.0` | Web Viewer HTTP/WebSocket port and bind host |
| `lidar_topic` | `/scan_matcher/out_points` | Live 3D LiDAR `PointCloud2` topic |
| `map_pointcloud_topic` | `/map_builder/global_map` | Static/SLAM map `PointCloud2` topic fused with live scans |

### 5. Integrated 3D SLAM + Navigation Simulation (`sim_3d_slam.launch.py`)

`sim_3d_slam.launch.py` runs **Gazebo Harmonic**, **`simple_slam`** (3D LIO-SLAM: `lio_odometry`, `pose_graph_optimizer`, `map_builder`, `loop_closure`, and SLAM Web Viewer on port `8080`), and **`mpc_navigation`** (3D navigation + `twist_switcher` + Nav Web Viewer on port `8081`) together using the SLAM parameters under `mpc_navigation/config/slam3D/`.

```bash
# Recommended: lightweight headless Gazebo (-s --headless-rendering) + SLAM + 3D Navigation + Web Viewers
ros2 launch mpc_navigation sim_3d_slam.launch.py headless:=true

# With Gazebo GUI enabled
ros2 launch mpc_navigation sim_3d_slam.launch.py headless:=false

# Select robot platform and MPC planner
ros2 launch mpc_navigation sim_3d_slam.launch.py headless:=true robot_type:=ugv planner_type:=ilqr

# SLAM-only simulation test (without navigation stack)
ros2 launch mpc_navigation sim_3d_slam.launch.py headless:=true launch_nav:=false
```

Open the Web Viewers in your browser (switchable via the top-left dropdown):
- **mpc_navigation**: `http://localhost:8081`
- **simple_slam**: `http://localhost:8080`

#### `sim_3d_slam.launch.py` Arguments

| Argument | Default | Description |
|---|---|---|
| `robot_type` | `ugv` | `ugv`, `ackermann`, `quadruped`, or `drone` (auto-applies `T_lidar_imu` extrinsics) |
| `planner_type` | `""` | Override MPC planner (`ilqr` or `mppi`). Empty uses YAML default |
| `headless` | `false` | Run Gazebo server-only (`-s --headless-rendering`) without GUI |
| `use_nvidia_gpu` | `auto` | Offload Gazebo rendering & `gpu_lidar` to a discrete NVIDIA GPU (`auto`, `true`, or `false`) |
| `launch_nav` | `true` | Launch the `mpc_3d` navigation stack |
| `launch_slam_web` / `launch_nav_web` | `true` / `true` | Launch `simple_slam` / `mpc_navigation` Web Viewers |
| `slam_web_port` / `nav_web_port` | `8080` / `8081` | Web Viewer HTTP/WebSocket ports |

### CLI Test Commands

```bash
# Send a goal pose (x=3.0, y=0.0, yaw=0.0)
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 3.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"

# Switch between Auto (/auto/cmd_vel) and Manual (/manual/cmd_vel) via twist_switcher
ros2 topic pub --once /twist_bridge/switch std_msgs/msg/String "{data: '/manual/cmd_vel'}"
ros2 topic pub --once /twist_bridge/switch std_msgs/msg/String "{data: '/auto/cmd_vel'}"

# Emergency stop (E-STOP) ON / OFF
ros2 service call /twist_bridge/ems std_srvs/srv/SetBool "{data: true}"
ros2 service call /twist_bridge/ems std_srvs/srv/SetBool "{data: false}"

# Save 3D PCD + 2D PGM/YAML map (when running with simple_slam)
ros2 service call /save_map std_srvs/srv/Trigger "{}"
```

### 3D Test Arena Layout

All three simulation worlds (`worlds/nav_3d_*.sdf`) share the same test arena:

- **Zone A (Obstacle Slalom)**: Boxes, cylinders, and an angled wall for obstacle avoidance testing.
- **Zone B (Drivable Ramp & Elevated Deck)**: ~10° up/down ramps connected to a 0.80 m elevated deck with an obstacle on top.
- **Zone C (Steep Ramp)**: ~35° unclimbable ramp (exceeds `max_slope_deg` and is avoided by UGV).
- **Zone D (3D Tunnel & Low Overhang)**:
  - 3.6 m-long passable tunnel with 1.35 m roof clearance (passable for `robot_height: 0.8 m`).
  - Low overhead barrier at 0.42 m clearance (blocked as a 3D obstacle).
- **Zone E (Step Curb)**: 0.28 m-tall block (avoided by UGV, flown over by drone).

---

## Standalone Navigation & Web Viewer Launch (Real Robot / SLAM)

All navigation launches run the composable nodes inside a multi-threaded `rclcpp_components` container (`component_container_mt`) with intra-process communication enabled.

### 3D / 2.5D Terrain Navigation (Default — also works for flat 2D environments with 3D LiDAR)

```bash
ros2 launch mpc_navigation mpc_3d.launch.py \
  robot_type:=ugv \
  planner_type:=ilqr \
  pointcloud_topic:=/scan_matcher/out_points \
  map_pointcloud_topic:=/map_builder/global_map
```

> Pass `map_pointcloud_topic:=""` to run with live point clouds only. `mpc.launch.py` is an alias for `mpc_3d.launch.py`.

### Optional: 2D LiDAR (`/scan`) Usage with `map_tools`

`mpc_navigation` itself has **no dependency on `map_tools`**. If you want to navigate using a 2D LiDAR (`sensor_msgs/msg/LaserScan`), convert `/scan` to `PointCloud2` with `map_tools` (`scan_to_pointcloud`) and enable `planar_mode:=true` (treats all scan points in the height window as obstacles without requiring floor returns):

```bash
# 1. Convert 2D /scan -> /cloud using map_tools (optional external package)
ros2 run scan_to_pointcloud scan_to_pointcloud

# 2. Launch mpc_navigation in planar 2D-LiDAR mode
ros2 launch mpc_navigation mpc_3d.launch.py \
  planar_mode:=true \
  pointcloud_topic:=/cloud \
  map_pointcloud_topic:=""
```

### Web Viewer Only / Combined Launch

```bash
# Web Viewer standalone (component_container_mt)
ros2 launch mpc_navigation web_viewer.launch.py web_port:=8081

# Navigation + Web Viewer in one component_container_mt
ros2 launch mpc_navigation mpc_web.launch.py web_port:=8081
```

### Runtime Planner Switching

Switch between `ilqr` and `mppi` anytime from the Web Viewer top bar or via ROS 2 CLI:

```bash
ros2 param set /mpc_path_planner_node mpc_path_planner.planner_type mppi
ros2 param set /mpc_path_planner_node mpc_path_planner.planner_type ilqr
```

---

## Using the Web Viewer

Open `http://<host-ip>:8081` (or `http://localhost:8081`) in your browser.

- **Setting Goals (`Set Goal` or press `G`)**
  - Click and drag on the 3D Nav or 2D Grid canvas to set `(X, Y)` position and `Yaw` heading, publishing to `/goal_pose`.
  - Use **`Goal XY`** in the top bar for numeric `(X, Y, Z, Yaw)` input.
- **Vertical Target Altitude Slider (Drone / 3D Goals)**
  - Displayed along the right side of the viewport during `Set Goal` mode or whenever `aerial_mode: true` (`robot_type:=drone`).
  - Drag up/down to set target height (`0.2 – 5.0 m`); the green dot beside the scale tracks the live vehicle altitude.
  - Toggle height mode between **`AGL`** (terrain elevation + ΔZ), **`ABS`** (absolute world Z), and **`GND`** (terrain surface snap), or click **`Set Z`** to climb/descend in place at the current `(X, Y)`.
  - `Shift + Mouse Wheel` while in `Set Goal` mode also adjusts target altitude in `±0.1 m` steps.
- **Visualization Layers (`Controls` panel)**
  - Toggle `3D TerrainMap25D Mesh` (Cost + Elevation / Elevation / Cost color modes), `MPPI Sample Paths`, `MPC Optimal Path`, `Global Path`, `Robot Footprint`, `3D PointCloud2`, `MPC Horizon Velocity Graph`, and `JSK PieChart Overlay`.
- **System Management (`Manage` tab & top bar)**
  - Start/stop navigation launch files, record/browse/delete rosbags, edit YAML parameter files in form or raw mode, and monitor CPU/memory/temperature/disk usage.

---

## Configuration

All YAML parameter files are centralized under `mpc_navigation/config/` (and are also editable from the Web Viewer's `Manage -> Parameters (YAML)` tab):

- `mpc_navigation/config/mpc_path_planner_param.yaml`
- `mpc_navigation/config/global_path_planner_param.yaml`
- `mpc_navigation/config/sub_goal_generator_param.yaml`
- `mpc_navigation/config/control_param.yaml`
- `mpc_navigation/config/web_viewer_param.yaml`

### Robot Footprint (Polygon List / Circle)

Configured consistently across `mpc_path_planner`, `global_path_planner`, and `web_viewer` in the `base_link` frame `[m]`:

```yaml
# Polygon footprint (arbitrary vertex list)
robot_footprint:
  enable: true
  shape: "polygon"
  radius: 0.45
  points: "[[0.45, 0.38], [0.45, -0.38], [-0.45, -0.38], [-0.45, 0.38]]"
```

```yaml
# Circular footprint (e.g. drone or round robot)
robot_footprint:
  enable: true
  shape: "circle"
  radius: 0.42
```

> `points` accepts Nav2-style strings (`"[[x0, y0], [x1, y1], ...]"`), flat numeric lists (`[x0, y0, x1, y1, ...]`), or string arrays.

### Global Path Stabilization & Sub-Goal Smoothing

```yaml
# global_path_planner_param.yaml
planning_period: 0.2            # Validity / collision check period [s]
replan_period: 1.5              # Periodic replanning interval while active path is valid [s]
replan_hysteresis_ratio: 0.15   # Switch paths only if candidate cost improves by >= 15%
path_deviation_threshold: 0.8   # Trigger immediate replan if robot drifts farther than this [m]
smooth_path: true               # Enable collision-checked grid path smoothing

# sub_goal_generator_param.yaml
target_distance: 1.2            # Lookahead distance [m]
smoothing_time_constant: 0.20   # Exponential low-pass filter time constant [s]
```

### Ackermann Motion Model (`mpc_path_planner_param.yaml`)

```yaml
mpc_path_planner:
  motion_model: "ackermann"   # "diff_drive", "holonomic", or "ackermann"
  ackermann:
    wheelbase: 0.54           # Rear-to-front axle wheelbase L [m]
    max_steer_angle: 0.58     # Max front-wheel steering angle [rad]
  min_vel: [-0.40, 0.0, -0.58] # [v_min, 0, -max_steer_angle]
  max_vel: [0.65, 0.0, 0.58]   # [v_max, 0, +max_steer_angle]
```

> In Ackermann mode, `base_link` is assumed at the rear axle center; the planner optimizes `[v, 0, delta]` and converts commands to body-frame `Twist` (`linear.x = v`, `angular.z = (v / L) * tan(delta)`) while also publishing the commanded steering angle to `/mpc_nav/steering_angle`.

### Drone Altitude Control (`control_param.yaml`)

```yaml
control:
  use_3d: true
  enable_altitude_control: true # Publish linear.z for auto-takeoff, hover, and 3D goal tracking
  default_altitude: 1.2         # Standby / takeoff hover altitude [m]
  min_altitude: 0.4
  max_altitude: 6.0
  altitude_kp: 1.4
  altitude_kd: 0.35
  max_vz: 0.8
```

---

## Main Topics & Services

| Kind | Name | Type | Description |
|---|---|---|---|
| Sub | `/scan_matcher/out_points` | `sensor_msgs/msg/PointCloud2` | Live 3D point cloud (default) |
| Sub | `/map_builder/global_map` | `sensor_msgs/msg/PointCloud2` | Static/SLAM map point cloud for fusion |
| Sub | `/odom` | `nav_msgs/msg/Odometry` | Robot odometry |
| Sub | `/goal_pose` | `geometry_msgs/msg/PoseStamped` | Target 3D goal pose |
| Pub | `/cmd_vel` | `geometry_msgs/msg/Twist` | Velocity command (`vx, vy, vz, wz`) |
| Pub | `/global_path_planning/path` | `nav_msgs/msg/Path` | Global path |
| Pub | `/mpc/opti_path` | `nav_msgs/msg/Path` | Optimal MPC predicted trajectory |
| Pub | `/mpc/sample_path` | `visualization_msgs/msg/MarkerArray` | MPPI sampled trajectories |
| Pub | `/mpc_nav/control_command` | `mpc_msgs/msg/ControlCommand` | MPC horizon velocity sequence |
| Pub | `/mpc_nav/steering_angle` | `std_msgs/msg/Float32` | Commanded front-wheel steering angle [rad] (Ackermann mode) |
| Pub | `/mpc_nav/sub_goal` | `geometry_msgs/msg/PoseStamped` | Lookahead sub-goal pose |
| Pub | `/mpc_nav/nav_status` | `std_msgs/msg/String` | Navigation status (`standby` / `running` / `end` / `reset`) |
| Srv | `/planner/end` | `std_srvs/srv/Trigger` | Stop navigation |
| Srv | `/planner/reset` | `std_srvs/srv/SetBool` | Reset planner state |

---

## Design Documentation

Detailed architecture and per-module design specifications are available in `doc/`:

- [System Overview & Architecture (`doc/00_mpc_navigation_design.md`)](doc/00_mpc_navigation_design.md)
- [TerrainMap25D & Footprint (`doc/01_terrain_map_design.md`)](doc/01_terrain_map_design.md)
- [Global Path Planner (`doc/02_global_planner_design.md`)](doc/02_global_planner_design.md)
- [Sub-Goal Generator (`doc/03_sub_goal_generator_design.md`)](doc/03_sub_goal_generator_design.md)
- [MPC Path Planner — iLQR / MPPI (`doc/04_mpc_path_planner_design.md`)](doc/04_mpc_path_planner_design.md)
- [Control & TwistSwitcher (`doc/05_control_design.md`)](doc/05_control_design.md)
- [WebViewer (`doc/06_web_viewer_design.md`)](doc/06_web_viewer_design.md)

---

## License

See [LICENSE](LICENSE) for details.
