# Tune the quadrotor's controllers

Tune from the inside out: rate, then attitude, then velocity and position.

## Current gains

Set by autotune on 2026-11-26 on a tether, not checked in free flight. With them, a 34 s
tethered hover in Altitude mode held roll and pitch within 1.2° (std).

| Gain | Value (16:49) |
|---|---|
| `MC_ROLLRATE_P`, `I`, `D` | 0.220, 0.248, 0.0014 |
| `MC_PITCHRATE_P`, `I`, `D` | 0.256, 0.274, 0.0032 |
| `MC_YAWRATE_P`, `I`, `D` | 0.143, 0.171, 0.0006 |
| `MC_ROLL_P`, `MC_PITCH_P`, `MC_YAW_P` | 4.35, 3.73, 6.5 |

## Before tuning

- The vehicle must lift off level ([Tilt on takeoff](setup.md#tilt-on-takeoff)). No gain fixes that tilt.
- No motor may saturate. Output 4 reached its 1900 µs limit in hover.
- Logging must be on (`SDLOG_MODE=0`). The radio is too slow for the live PID Tuning plots,
  so use the log.
- Land before changing a parameter.

## On a tether

- Do not autotune. A taut tether becomes part of the identified model.
- Attach the tether under the centre of the frame, slack at hover height. A taut line
  below the centre of mass hides a P gain that is too low.
- Tune only roll and pitch rate P and D, with 10 to 15° stick steps. Leave the I gains and
  `MPC_THR_HOVER` alone.
- Recheck in free flight.

A test stand or gimbal tunes only its free axis, and its friction and inertia lower the gains found.

## Manual tuning

Acro mode is preferred for the rate controller; Stabilized and Altitude also work. Do roll
and pitch, then yaw. Fly a sharp stick step, land, change one gain by 20 to 30% (5 to 10%
near the end), and repeat until the response is fast without overshoot or oscillation.

| Gain | Too low | Too high |
|---|---|---|
| P (`MC_*RATE_P`) | Slow response | High-frequency oscillation |
| D (`MC_ROLLRATE_D`, `MC_PITCHRATE_D`) | Overshoot | Twitching, hot motors |
| I (`MC_*RATE_I`) | Does not hold against a steady disturbance | Slow oscillation |

To test I in Acro, tilt about 45° and hold; if it drifts back, raise I. With
`MC_ROLLRATE_K=1` and P near 0.15, PX4 gives 0.3 to 0.5 for roll and pitch I, pitch a
little higher.

Then adjust `MC_ROLL_P`, `MC_PITCH_P` and `MC_YAW_P`; lower a gain that overshoots. The PX4
default is 6.5.

Logs: **Analyze Tools**, **Log Download**. Compare rate setpoint and measured rate in
[PlotJuggler](https://github.com/facontidavide/PlotJuggler) or
[Flight Review](https://logs.px4.io) (uploads the log publicly).

## Autotune

PX4 requires free flight 4 to 20 m above ground in a clear space. Whether the lab allows
this was not checked.

```{warning}
On 2026-11-26 the Altitude slot shared the switch position that engages the kill switch.
Fix that ([Radio control](setup.md#radio-control-and-flight-modes)) before starting.
```

1. Take off in Altitude mode and hover.
2. Tilt about 20° and release. It must settle within two oscillations; if not, tune by hand.
3. **PID Tuning**, **Rate Controller** tab, turn on **Autotune enabled**, press **Autotune**.
4. Wait about 40 s (19 to 68 s) of fast roll, pitch and yaw motions. Sticks still work;
   change mode to abort.
5. Land and disarm. `MC_AT_APPLY=1` applies the gains on disarm.
6. Fly again and check for oscillation.

PX4 guides: [Auto-tuning](https://docs.px4.io/v1.15/en/config/autotune.html),
[basic](https://docs.px4.io/v1.15/en/config_mc/pid_tuning_guide_multicopter_basic.html) and
[advanced](https://docs.px4.io/v1.15/en/config_mc/pid_tuning_guide_multicopter.html) PID tuning.
