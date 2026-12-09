# PX4 Offboard Flight Simulation

ROS 2 Humble nodes for PX4 offboard flight, tested in PX4 SITL with Gazebo Harmonic, and the
setup notes for the lab's Q-ball quadrotor.

```{tip}
**Quick start**, after {doc}`sim/install`:

    source install/setup.bash
    ros2 launch flight_controller diff_drive_flight_sim.launch.py
```

```{toctree}
:caption: Simulation
:maxdepth: 2

sim/install
sim/gazebo
sim/baro-hover
sim/position-hover
sim/arm-disarm
```

```{toctree}
:caption: Q-ball quadrotor
:maxdepth: 2

qball/README
qball/connect
qball/setup
qball/tuning
qball/companion
```
