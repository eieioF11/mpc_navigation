# mpc_navigation

![workflow](https://github.com/eieioF11/extension_rviz_plugins/actions/workflows/release.yml/badge.svg)
# Dependence
- [ros2_common_tools](https://github.com/eieioF11/ros2_common_tools)
- [casadi_ros2](https://github.com/eieioF11/casadi_ros2)
- [map_tools](https://github.com/eieioF11/map_tools)

# Installation
## Installation with apt
Go to the following site to add a repository
※Installation by rosdep is also possible by adding a repository.

https://eieiof11.github.io/ppa/


```bash
sudo apt install ros-$ROS_DISTRO-data-logger ros-$ROS_DISTRO-extension-node ros-$ROS_DISTRO-common-utils ros-$ROS_DISTRO-casadi-ament

cd ros2_ws/src
git clone https://github.com/eieioF11/map_tools.git
git clone https://github.com/eieioF11/mpc_navigation.git
cd ../
colcon build --symlink-install
```

## Build Manually
```bash
cd ros2_ws/src
git clone --recursive https://github.com/eieioF11/ros2_common_tools.git
git clone https://github.com/eieioF11/casadi_ros2
git clone https://github.com/eieioF11/map_tools.git
git clone https://github.com/eieioF11/mpc_navigation.git
cd ../
colcon build --symlink-install
```
