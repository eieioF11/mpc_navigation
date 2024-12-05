FROM osrf/ros:humble-desktop-full

# 環境変数の設定
ENV ROS_DISTRO humble
ENV ROS_WS ros2_ws
ARG DEBIAN_FRONTEND=noninteractive

ENV __NV_PRIME_RENDER_OFFLOAD=1
ENV __GLX_VENDOR_LIBRARY_NAME=nvidia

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

# colconのインストール
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-argcomplete \
    && rm -rf /var/lib/apt/lists/* \
    && apt-get -qq clean

RUN rosdep init && \
    rosdep update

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
    ros-${ROS_DISTRO}-joy \
    ros-${ROS_DISTRO}-rqt-* \
    ros-${ROS_DISTRO}-rviz-* \
    ros-${ROS_DISTRO}-diagnostic-updater \
    ros-${ROS_DISTRO}-nav2-behavior-tree \
    ros-${ROS_DISTRO}-behaviortree-cpp-v3

# other packages
RUN curl -sSL https://eieiof11.github.io/ppa/ppa.key -o /usr/share/keyrings/ppa.gpg
RUN echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ppa.gpg] https://eieiof11.github.io/ppa $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | tee /etc/apt/sources.list.d/ppa.list > /dev/null
RUN echo "yaml https://eieiof11.github.io/ppa/rosdep.yaml" | tee /etc/ros/rosdep/sources.list.d/99-ppa.list > /dev/null
RUN sudo apt update && rosdep update

RUN apt-get update && apt-get install -y \
    ros-${ROS_DISTRO}-casadi-ament \
    ros-${ROS_DISTRO}-jsk* \
    ros-${ROS_DISTRO}-twist-switcher \
    ros-${ROS_DISTRO}-extension-node \
    ros-${ROS_DISTRO}-data-logger \
    ros-${ROS_DISTRO}-common-utils

# make ros2 workspace
RUN mkdir -p /home/user/$ROS_WS/src
WORKDIR /home/user/$ROS_WS
RUN /bin/bash -c "source /opt/ros/$ROS_DISTRO/setup.bash && colcon build --symlink-install"

# clone ros2 packages
WORKDIR /home/user/$ROS_WS/src
RUN git clone https://github.com/eieioF11/map_tools.git

# rosdep install
WORKDIR /home/user/$ROS_WS
RUN rosdep install -y --from-paths src --ignore-src --rosdistro $ROS_DISTRO

# 環境設定
RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc
RUN echo "source /usr/share/gazebo/setup.sh" >> ~/.bashrc
RUN echo "source /home/user/$ROS_WS/install/local_setup.bash" >> ~/.bashrc
RUN echo "source /usr/share/colcon_cd/function/colcon_cd.sh" >> ~/.bashrc
RUN echo "export _colcon_cd_root=/home/user/$ROS_WS" >> ~/.bashrc
