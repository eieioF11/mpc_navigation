FROM osrf/ros:humble-desktop-full

ENV ROS_DISTRO humble
ENV ROS_WS ros2_ws
ARG DEBIAN_FRONTEND=noninteractive

# tools
RUN apt-get -qq update && apt-get -q -y install \
    gnupg2 \
    curl \
    ca-certificates \
    build-essential \
    git \
    gh \
    tmux \
    nano \
    wget \
    net-tools \
    blender \
    && rm -rf /var/lib/apt/lists/* \
    && apt-get -qq clean

RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/* \
    && apt-get -qq clean

# ipopt
RUN apt-get update && apt-get install -y \
    coinor-libipopt-dev \
    gfortran \
    libblas-dev \
    liblapack-dev \
    libmetis-dev
# ros packages
RUN apt-get update && apt-get install -y \
    ros-${ROS_DISTRO}-pcl-* \
    ros-${ROS_DISTRO}-geometry2 \
    ros-${ROS_DISTRO}-teleop-twist-keyboard \
    ros-${ROS_DISTRO}-navigation2 \
    ros-${ROS_DISTRO}-nav2-bringup \
    ros-${ROS_DISTRO}-joy

# make ros2 workspace
RUN mkdir -p /home/user/$ROS_WS/src
WORKDIR /home/user/$ROS_WS
RUN /bin/bash -c "source /opt/ros/$ROS_DISTRO/setup.bash && colcon build --symlink-install"

# clone ros2 packages
WORKDIR /home/user/$ROS_WS/src
RUN git clone https://github.com/eieioF11/casadi_ros2.git
RUN git clone https://github.com/eieioF11/ros2_common_tools.git
WORKDIR /home/user/$ROS_WS/src/ros2_common_tools
RUN git submodule update --init --recursive

WORKDIR /home/user/$ROS_WS
COPY ../ /home/user/$ROS_WS/src/mpc_navigation

# 環境設定
RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
RUN echo "source /home/user/$ROS_WS/install/local_setup.bash" >> ~/.bashrc
RUN echo "source /usr/share/colcon_cd/function/colcon_cd.sh" >> ~/.bashrc
RUN echo "export _colcon_cd_root=/home/user/$ROS_WS" >> ~/.bashrc
