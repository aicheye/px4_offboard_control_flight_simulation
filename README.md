# PX4 Offboard Flight Simulation

ROS 2 Humble packages for PX4 offboard flight in PX4 SITL and Gazebo Harmonic: a flight
manager that handles arming, takeoff, landing and frame conversion, lifecycle trajectory
controllers, and nodes for barometer-only and motion capture hover. The repository also
holds the setup notes for the lab's Q-ball quadrotor.

Documentation: <https://px4-offboard-control-flight-simulation.readthedocs.io/>

## Quick start

```bash
distrobox create --name px4-gz --image docker.io/library/ubuntu:22.04
mkdir -p ~/px4_flight_ws/src && cd ~/px4_flight_ws/src
git clone https://github.com/aicheye/px4_offboard_control_flight_simulation.git .
distrobox enter px4-gz -- bash distrobox/setup.sh   # PX4 SITL and px4_msgs into deps/, 30 minutes

sudo apt install -y python3-gz-transport13
cd ~/px4_flight_ws
source /opt/ros/humble/setup.bash
source src/deps/px4_ros2_ws/install/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch flight_controller diff_drive_flight_sim.launch.py
```

![position_hover in Gazebo: takeoff to 1 m, 20 s hold and landing on simulated motion capture](docs/position_hover.gif)

Licensed under Apache-2.0 (see `LICENSE` in each package).
