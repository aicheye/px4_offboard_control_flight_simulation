# Arm and disarm (`arm_disarm`)

`arm_disarm` arms and disarms PX4 through two services. Each call waits up to `timeout`
(3 s) for the new state and returns PX4's refusal result.

```bash
ros2 run px4_flight_manager arm_disarm
ros2 service call /arm_disarm/arm std_srvs/srv/Trigger {}
ros2 service call /arm_disarm/disarm std_srvs/srv/Trigger {}
```

By default it streams zero rates and thrust (motors idle), switches to Offboard and arms,
which works with no transmitter. With `-p offboard:=false` it sends only the arm command
and PX4 arms in its current mode. PX4 disarms after `COM_DISARM_PRFLT` seconds (default 10)
without a takeoff.

In Gazebo: `distrobox enter px4-gz -- bash distrobox/baro_hover_gazebo.sh --arm-demo`.
