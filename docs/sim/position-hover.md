# Motion capture hover (`position_hover`)

![position_hover in Gazebo](../position_hover.gif)

- `mocap_to_px4` sends a motion capture `geometry_msgs/PoseStamped` (z up, as from
  `vrpn_mocap`) to `/fmu/in/vehicle_visual_odometry`. PX4 needs `EKF2_EV_CTRL=11`,
  `EKF2_HGT_REF=3`, `EKF2_MAG_TYPE=5` and `EKF2_GPS_CTRL=0`.
- `position_hover` takes off in Offboard to `takeoff_height` (1 m) above the arming point
  and holds. `~/land` switches to PX4 Land mode. It needs a valid local position to take
  off, and lands if it is lost.

```bash
ros2 run px4_flight_manager mocap_to_px4 --ros-args -p pose_topic:=/vrpn_mocap/qball/pose
ros2 run px4_flight_manager position_hover
ros2 service call /position_hover/takeoff std_srvs/srv/Trigger {}
ros2 service call /position_hover/land std_srvs/srv/Trigger {}
```

## Test in Gazebo

`--position` feeds Gazebo's true pose through `gz_ground_truth` and `mocap_to_px4`, then
flies and checks takeoff, a 20 s hold and landing:

```bash
distrobox enter px4-gz -- bash distrobox/baro_hover_gazebo.sh --position
```

| Result, 2026-12-07 | Value |
|---|---|
| Height | 1.006 ± 0.037 m |
| Horizontal error | 26 mm rms, 59 mm max |
| Touchdown from takeoff point | 60 mm |

[Video](../position_hover.mp4).
[`render_position_video.py`](https://github.com/aicheye/px4_offboard_control_flight_simulation/blob/main/px4_flight_manager/scripts/render_position_video.py)
makes it from `distrobox/out/position_flight.ulg`.

Not tested on the Q-ball: motion capture latency (`EKF2_EV_DELAY`) and noise are not
measured.
