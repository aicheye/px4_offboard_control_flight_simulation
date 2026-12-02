# ROS 2 Humble, PX4 v1.15.4 SITL (SIH, no Gazebo), Micro XRCE-DDS Agent and px4_msgs.
# PX4 matches the firmware on the lab's Pixhawk 6C Mini.
FROM ros:humble-ros-base

ARG PX4_TAG=v1.15.4
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      git cmake ninja-build build-essential python3-pip python3-dev \
      libxml2-utils zip unzip wget ccache rsync \
 && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir \
      kconfiglib jinja2 pyyaml jsonschema "empy==3.3.4" pyros-genmsg \
      packaging numpy future toml pyserial pymavlink

# PX4 SITL
RUN git clone --depth 1 --branch ${PX4_TAG} --recurse-submodules --shallow-submodules \
      https://github.com/PX4/PX4-Autopilot.git /opt/PX4-Autopilot
WORKDIR /opt/PX4-Autopilot
# The shallow NuttX submodule has no tags, which px_update_git_header.py needs.
# SITL does not use NuttX, so remove it.
RUN git submodule deinit -f platforms/nuttx/NuttX/nuttx platforms/nuttx/NuttX/apps \
 && make px4_sitl_default

# Micro XRCE-DDS Agent
RUN git clone --depth 1 --branch v2.4.2 \
      https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /opt/xrce \
 && sed -i 's/2\.12\.x/v2.12.1/' /opt/xrce/CMakeLists.txt \
 && grep -n 'v2.12.1' /opt/xrce/CMakeLists.txt \
 && cmake -S /opt/xrce -B /opt/xrce/build \
 && cmake --build /opt/xrce/build -j"$(nproc)" \
 && cmake --install /opt/xrce/build && ldconfig

# px4_msgs matching PX4 v1.15
RUN mkdir -p /opt/px4_ros2_ws/src \
 && git clone --depth 1 --branch release/1.15 \
      https://github.com/PX4/px4_msgs.git /opt/px4_ros2_ws/src/px4_msgs \
 && . /opt/ros/humble/setup.sh \
 && cd /opt/px4_ros2_ws && colcon build

WORKDIR /root
