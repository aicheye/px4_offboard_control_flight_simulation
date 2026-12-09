# Run the Gazebo simulation

![Gazebo and RViz2 tracking a circle](../demo.gif)

| Package | Role |
|---|---|
| `px4_flight_manager` | Arms, takes off and lands. Streams 50 Hz Offboard setpoints. In `HOLD` it relays the active controller's command, or hovers without one. |
| `flight_controller` | Controllers as lifecycle nodes. `diff_drive_controller_node` tracks a circle. |
| `gz_tf2` | Publishes Gazebo ground-truth pose and TF. `ros_gz_bridge` loses frame IDs here. |

## Fly the circle

```bash
source /opt/ros/humble/setup.bash
source ~/px4_flight_ws/src/deps/px4_ros2_ws/install/setup.bash
source ~/px4_flight_ws/install/setup.bash
ros2 launch flight_controller diff_drive_flight_sim.launch.py
```

The launch starts PX4 SITL, Gazebo and the agent if needed (`auto_start_sim:=false`
skips this). The flight manager arms and takes off by itself.

1. Configure on the ground: `ros2 lifecycle set /diff_drive_controller_node configure`.
2. Wait for `HOLD`: `ros2 topic echo /flight_manager/ready_for_control --once` prints `data: true`.
3. Fly, pause or land:

   ```bash
   ros2 lifecycle set /diff_drive_controller_node activate     # starts flying
   ros2 lifecycle set /diff_drive_controller_node deactivate   # safe hover
   ros2 service call /flight_manager/request_land std_srvs/srv/Trigger {}
   ```

It also lands after `circle_revolutions`. Ctrl+C leaves PX4, Gazebo and the agent running.

## Parameters

| File (launch argument) | Main defaults |
|---|---|
| `~/px4_flight_manager_params.yaml` (`flight_manager_params_file`) | `takeoff_altitude` 2.0, `takeoff_speed` 0.7, `max_horizontal_speed` 1.0, `max_vertical_speed` 1.0, `max_yaw_rate` 0.8, `yaw_rate_sign` -1.0, `pose_timeout` 0.5 (land), `cmd_timeout` 0.5 (hover) |
| `~/diff_drive_controller_params.yaml` (`controller_params_file`) | `v_star` 0.4, `k_parallel` 0.4, `k_perp` 0.8, `k_o` 1.0, `circle_radius` 5.0, `circle_revolutions` 2.0, `turn_direction` 1.0 (-1 for CW), `target_altitude` 2.0 |

The pose topic is `/gazebo/x500_0/ground_truth_pose`. Other parameters are in the node sources.

## Frames

Gazebo's world is ENU and PX4 setpoints are NED. Measured on this setup:
`x_NED = y_world`, `y_NED = x_world`, `z_NED = -z_world`. Yaw rate is inverted, hence
`yaw_rate_sign: -1.0`. Verify both for any other world.

## Add a controller

A new `LifecycleNode` works with the flight manager unchanged if it checks pose freshness in
`on_configure` and `/flight_manager/ready_for_control` in `on_activate`, publishes
world-frame `geometry_msgs/TwistStamped` on `/controller/cmd_vel` only while active
(`angular.z` is yaw rate), and may call `/flight_manager/request_land` when done.
`diff_drive_controller_node.py` is the reference.

## Troubleshooting

| Problem | Fix |
|---|---|
| RViz2 shows nothing | Fixed Frame must be `world` (set in `config/config.rviz`). |
| `configure` fails | Check that `gz_tf2` publishes the pose. |
| `activate` fails, "not ready_for_control" | Wait for `/flight_manager/state` to reach `HOLD`. |
| Arming denied, "No connection to the GCS" | `gz_x500` sets `NAV_DLL_ACT=2`. Run the script below once per PX4 build with SITL up. SITL only, never on hardware. |

```bash
pip install pymavlink
python3 - <<'EOF'
from pymavlink import mavutil
import struct, time
m = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
hb = None
while hb is None:
    msg = m.recv_match(blocking=True, timeout=1)
    if msg and msg.get_type() == 'HEARTBEAT' and msg.get_srcSystem() != 0:
        hb = msg
s, c = hb.get_srcSystem(), hb.get_srcComponent()
val = struct.unpack('f', struct.pack('i', 0))[0]
m.mav.param_set_send(s, c, b'NAV_DLL_ACT', val, mavutil.mavlink.MAV_PARAM_TYPE_INT32)
time.sleep(1)
m.mav.command_long_send(s, c, mavutil.mavlink.MAV_CMD_PREFLIGHT_STORAGE, 0, 1, 0,0,0,0,0,0)
EOF
```

SITL logs: `deps/PX4-Autopilot/build/px4_sitl_default/rootfs/log/`.
