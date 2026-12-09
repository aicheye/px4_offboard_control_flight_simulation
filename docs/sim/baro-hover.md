# Barometer-only hover (`baro_hover`)

`baro_hover` takes off, hovers and lands using only the EKF height from the barometer,
with Offboard attitude and thrust setpoints. Attitude is level at the takeoff heading.
A P loop on height feeds a PI loop on climb rate, whose integrator adapts `hover_thrust`
within ±`hover_thrust_range`. Horizontal position is not controlled.

```bash
ros2 run px4_flight_manager baro_hover --ros-args -p hover_thrust:=0.72 -p takeoff_height:=1.0
ros2 service call /baro_hover/takeoff std_srvs/srv/Trigger {}
ros2 service call /baro_hover/land std_srvs/srv/Trigger {}
```

- Landing descends at `land_speed` (0.3 m/s). Below 0.3 m and 0.1 m/s for 1 s it cuts
  thrust and disarms once PX4's land detector agrees.
- Publishing stops when PX4 leaves Offboard (the pilot takes over) or the height estimate
  is lost (`COM_OBL_RC_ACT` applies).
- `vehicle_status_topic` defaults to `/fmu/out/vehicle_status` (PX4 1.15). Newer PX4 uses
  `/fmu/out/vehicle_status_v4`.

## Test in Gazebo

```bash
distrobox enter px4-gz -- bash distrobox/baro_hover_gazebo.sh            # automatic
distrobox enter px4-gz -- bash distrobox/baro_hover_gazebo.sh --manual   # you call the services
```

From the repository root, the script flies PX4 v1.15.4 SITL with GPS disabled
(airframe `4049_gz_x500_nogps`): takeoff, 20 s hover, landing, then compares EKF and true
height. Output goes to `distrobox/out/`. Settings: `HEADLESS=1` hides
Gazebo, `HOVER_THRUST` (0.6), `ESTIMATOR` (`ekf`, or `raw` for the node's own estimator).

Not tested: pilot takeover and wind drift.
