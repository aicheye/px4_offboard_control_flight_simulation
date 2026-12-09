# Q-ball quadrotor

The Q-ball has a Holybro Pixhawk 6C Mini. Measurements here used PX4 1.15.4; the vehicle
runs PX4 1.17 since 2026-12-04. Parameters were read on 2026-11-26 at 16:49.
The ROS 2 nodes here have flown only in simulation.

```{warning}
Remove all four propellers before any bench test that powers the ESCs. Keep a kill switch
assigned on the transmitter for every flight.
```

## Status on 2026-11-26

QGroundControl and MAVROS connect over USB and the radio. Motor order, direction and
attitude feedback sign are correct. Sensors were calibrated on 2026-11-20. The vehicle
hovers in Altitude mode on a tether. It has no position estimate, so only manual modes arm.

## Hardware

| Part | Value |
|---|---|
| Airframe | Generic quadcopter, `SYS_AUTOSTART=4001`, X |
| Propellers | Two 10x4.7, two 10x4.7P |
| Battery | 3S LiPo (`BAT1_N_CELLS=3`), about 10 000 mAh (unverified) |
| ESCs | PWM, I/O PWM OUT 1 to 4 (`PWM_MAIN_*`), 400 Hz |
| Receiver | 7 channels |
| Telemetry | 915 MHz SiK pair, 57600 baud, TELEM1 |
| Ground station | QGroundControl 5.1.5 |

| Motor | Position | Direction | Output |
|---|---|---|---|
| 1 | front right | CCW | I/O PWM OUT 1 |
| 2 | rear left | CCW | I/O PWM OUT 3 |
| 3 | front left | CW | I/O PWM OUT 4 |
| 4 | rear right | CW | I/O PWM OUT 2 |

Positions are relative to the Pixhawk arrow, seen from above. ESC to motor: blue A,
black B, red C. Swapping two wires reverses the motor.

| Arm | Propeller |
|---|---|
| Barcode sticker, and its opposite | 10x4.7P |
| IP address label, and its opposite | 10x4.7 |

Which arms turn clockwise was not recorded. Before fitting, spin the motor on the Actuators
page: the raised blade edge leads, printed side up.

## Parameters

| Parameter | Value |
|---|---|
| `SENS_BOARD_ROT` | 0 (arrow forward) |
| `PWM_MAIN_MIN/MAX/DIS1-4` | 1100, 1900, 1000 µs |
| `CBRK_IO_SAFETY` | 22027 (safety switch off) |
| `RC_MAP_ROLL/PITCH/THROTTLE/YAW` | 1, 2, 3, 4 |
| `RC_MAP_FLTMODE`, `RC_MAP_KILL_SW` | 5, 5 (conflict, see below) |
| `RC_MAP_ARM_SW` | 6 |
| `RC_KILLSWITCH_TH` | 0.75 |
| `COM_FLTMODE1`, `COM_FLTMODE6` | 8 (Stabilized), 1 (Altitude) |
| `MAV_0_CONFIG`, `SER_TEL1_BAUD`, `MAV_0_RATE` | 101, 57600, 1200 B/s |
| `EKF2_EV_CTRL` | 0 |
| `MC_RR_INT_LIM`, `MC_PR_INT_LIM` | 0.3, 0.3 |
| `IMU_GYRO_CUTOFF`, `IMU_DGYRO_CUTOFF` | 40, 20 Hz |
| `MPC_THR_HOVER`, `MPC_USE_HTE` | 0.5, 1 (measured hover 0.72) |
| `MPC_TKO_RAMP_T`, `MPC_TKO_SPEED`, `MPC_Z_VEL_MAX_UP` | 3 s, 1.5 m/s, 3 m/s |
| `MC_AT_EN`, `MC_AT_APPLY` | 1, 1 |
| `SDLOG_MODE` | 0 |

Rate and attitude gains are in [Tune the controllers](tuning.md).

## Open problems

1. Output 4 reaches 1840 to 1900 µs in hover (limit 1900). Hover needs 72% thrust and the
   battery sags about 1 V. Saturation limits control and spoils tuning.
2. The gains were autotuned on a tether. Check them in free flight.
3. The kill switch shares channel 5 with the mode switch and engages in the Altitude
   position. Move one ([Radio control](setup.md#radio-control-and-flight-modes)).
4. About 1 s after each Altitude-mode liftoff, roll goes about -4° and pitch +4°, recovering
   within 1 s. Cause unknown.
5. After calibration the yaw drifted 5.7° in 43 s at rest, with "heading estimate not stable".
6. The radio is too slow for control: 250 ms round trip, pose at 0.5 Hz.
7. No position source. [`position_hover`](../sim/position-hover.md) works in simulation,
   but the vehicle is not configured for it.

