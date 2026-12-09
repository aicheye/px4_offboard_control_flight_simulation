# Install

The stack is tested only on Ubuntu 22.04 with ROS 2 Humble and Gazebo Harmonic.

## PX4 SITL in a distrobox

`distrobox/setup.sh` installs PX4 v1.15.4 SITL, the Micro XRCE-DDS Agent and `px4_msgs`
into `deps/` (ignored by git). Run it from the repository root:

```bash
distrobox create --name px4-gz --image docker.io/library/ubuntu:22.04
distrobox enter px4-gz -- bash distrobox/setup.sh   # 30 minutes
```

`ensure_sim_ready.sh` finds PX4 in `deps/` when the workspace is built with
`--symlink-install`. Otherwise set `PX4_DEPS` to the `deps/` folder.

## Gazebo Transport bindings

`gz_tf2` needs these bindings, which rosdep cannot resolve:

```bash
sudo apt update
sudo apt install -y python3-gz-transport13
```

## Build the workspace

```bash
mkdir -p ~/px4_flight_ws/src
cd ~/px4_flight_ws/src
git clone https://github.com/aicheye/px4_offboard_control_flight_simulation.git .

cd ~/px4_flight_ws
source /opt/ros/humble/setup.bash
source src/deps/px4_ros2_ws/install/setup.bash   # px4_msgs
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```
