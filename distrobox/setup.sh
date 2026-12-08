#!/usr/bin/env bash
# Install ROS 2 Humble, Gazebo Harmonic, PX4 v1.15.4 SITL, the Micro XRCE-DDS
# Agent and px4_msgs inside an Ubuntu 22.04 distrobox. Run inside the box:
#
#   distrobox create --name px4-gz --image docker.io/library/ubuntu:22.04
#   distrobox enter px4-gz -- bash distrobox/setup.sh
#
# PX4 and px4_msgs go into deps/ in this repo (git ignores it; distrobox
# shares the home folder with the host). Takes about 30 minutes.
set -eo pipefail

REPO=$(cd "$(dirname "$0")/.." && pwd)
DEPS=$REPO/deps
# colcon would otherwise find PX4-Autopilot and px4_msgs as packages of this repo.
mkdir -p $DEPS && touch $DEPS/COLCON_IGNORE

PX4_TAG=v1.15.4
export DEBIAN_FRONTEND=noninteractive

echo "== apt sources: ROS 2 and Gazebo"
sudo apt-get update
sudo apt-get install -y curl gnupg lsb-release software-properties-common git
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
  -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt-get update

echo "== ROS 2 Humble, Gazebo Harmonic, build tools"
sudo apt-get install -y \
  ros-humble-ros-base ros-humble-rviz2 python3-colcon-common-extensions python3-rosdep \
  gz-harmonic python3-gz-transport13 \
  build-essential cmake ninja-build python3-pip python3-dev ccache rsync zip unzip \
  libxml2-utils libeigen3-dev libopencv-dev ffmpeg
pip3 install --user kconfiglib jinja2 pyyaml jsonschema "empy==3.3.4" pyros-genmsg \
  packaging numpy future toml pyserial pymavlink

echo "== PX4 $PX4_TAG"
if [ ! -d $DEPS/PX4-Autopilot ]; then
  git clone --depth 1 --branch $PX4_TAG --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git $DEPS/PX4-Autopilot
  # The shallow NuttX submodule has no tags, which px_update_git_header.py
  # needs. SITL does not use NuttX, so remove it.
  git -C $DEPS/PX4-Autopilot submodule deinit -f platforms/nuttx/NuttX/nuttx platforms/nuttx/NuttX/apps
fi
# Publish the barometer (vehicle_air_data) over uXRCE-DDS; PX4 1.15 does not
# by default. baro_hover's raw estimator needs it.
DDS_TOPICS=$DEPS/PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml
grep -q vehicle_air_data $DDS_TOPICS || sed -i '/type: px4_msgs::msg::SensorCombined/a\
\
  - topic: /fmu/out/vehicle_air_data\
    type: px4_msgs::msg::VehicleAirData' $DDS_TOPICS
(cd $DEPS/PX4-Autopilot && make px4_sitl_default)

echo "== Micro XRCE-DDS Agent"
if ! command -v MicroXRCEAgent > /dev/null; then
  rm -rf /tmp/xrce
  git clone --depth 1 --branch v2.4.2 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/xrce
  # Fast DDS removed the 2.12.x branch that v2.4.2 clones.
  sed -i 's/2\.12\.x/v2.12.1/' /tmp/xrce/CMakeLists.txt
  cmake -S /tmp/xrce -B /tmp/xrce/build
  cmake --build /tmp/xrce/build -j"$(nproc)"
  sudo cmake --install /tmp/xrce/build
  sudo ldconfig
fi

echo "== px4_msgs release/1.15"
mkdir -p $DEPS/px4_ros2_ws/src
[ -d $DEPS/px4_ros2_ws/src/px4_msgs ] || git clone --depth 1 --branch release/1.15 \
  https://github.com/PX4/px4_msgs.git $DEPS/px4_ros2_ws/src/px4_msgs
(source /opt/ros/humble/setup.bash && cd $DEPS/px4_ros2_ws && colcon build)

echo "== done"
