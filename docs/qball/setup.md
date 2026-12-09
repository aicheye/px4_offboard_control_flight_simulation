# Set up the quadrotor for flight

Menu paths are for QGroundControl 5.1.5: **Q** icon, then **Vehicle Configuration**.

```{warning}
Remove all four propellers for every step on this page except the takeoff. The motor test
and a failed ESC calibration can run a motor at full speed.
```

## Wiring

| Connection | Wires |
|---|---|
| Battery to ESC | Thick red to positive, thick black to negative |
| ESC to motor | Blue A, black B, red C |
| ESC signal to Pixhawk | Signal to `S`, dark wire to `−` of one I/O PWM OUT column |

The red centre wire is unused. A reversed signal plug does no damage. ESC beeps (typical, unverified for these ESCs): a short tune is normal; one beep
every 1 to 2 s means no signal (check power, pins, plug and output assignment); fast
beeping means throttle above zero. Outputs 5 to 8 and FMU PWM OUT are unassigned and silent.

## Motor test

1. Connect USB and the battery.
2. In **Actuators**, check that outputs 1 to 4 are motors.
3. Under **Actuator Testing**, turn on **Propellers are removed - Enable sliders**.
4. Raise one slider at a time. Each motor must be at the drawn position and turn the drawn way.

Wrong position: **Identify & Assign Motors**. Wrong direction: swap two motor wires. In the
MAVLink Console, `actuator_test set -m 1 -v 0.5 -t 3` runs motor 1 at 50% for 3 s.

## ESC calibration

Needed after an ESC is replaced. Last done 2026-11-23.

1. Unplug the battery, keep USB.
2. **Power**, ESC section, **Calibrate**.
3. Plug in the battery when asked and wait for the beeps to finish.

It works only if the battery is unplugged when **Calibrate** is pressed. If a motor still
starts late, raise its **Minimum** on **Actuators** in steps of 20.

## Radio control and flight modes

1. **Radio**, **Calibrate**. PX4 ignores sticks until calibrated.
2. **Flight Modes**: set **Mode Channel** to a switch (see **Channel Monitor**).
3. For first flights set every slot to **Stabilized**.
4. Under **Switch Settings**, set **Kill switch channel** to a second switch.
5. Check that "Kill switch engaged" appears in one kill switch position only.

The kill switch stops all motors; they restart if released within 5 s.

```{warning}
On 2026-11-26 the mode switch and kill switch were both on channel 5. The kill switch
engages above 75%, where the Altitude slot is. Put a second switch on channel 6 or 7,
calibrate the radio again and set **Kill switch channel** to it.
```

**Arming.** The channel 6 switch arms (`RC_MAP_ARM_SW=6`), which disables the stick
gesture. Without it: throttle down-right for 1 s arms, down-left disarms. PX4 refuses with
the throttle raised. Click **Not Ready** for the reason ([Connect](connect.md)).

## Sensor calibration

Redo after the Pixhawk is moved. In **Sensors**, check **Autopilot
Orientation** is `ROTATION_NONE` (arrow forward), then:

1. **Compass**, away from steel, power supplies and the laptop.
2. **Gyroscope**, flat and untouched.
3. **Accelerometer**, each side square against a wall or table edge. A 13° error in the
   tail-down step biased pitch by about 0.75°.
4. **Level Horizon**, level in flying attitude.

If a step stalls on the radio, use USB.

## Takeoff and hover

Take off in Altitude mode. The stick commands climb rate and only the barometer is needed.

1. Finish the steps above, then fit the propellers ([Q-ball quadrotor](README.md)).
2. Tether the vehicle with more than 1 m of slack, or fly in a net.
3. Select Altitude and arm.
4. Hold the throttle at about three quarters. The vehicle lifts off after about 3 s.
5. Centre the stick once airborne to hold height below the tether length.
6. To land, lower the stick slightly below centre. Disarm after touchdown.

Measured 2026-11-26 on a tether: under 0.4° tilt during the ground ramp, a 4° bump 1 s
after liftoff, 1.2° roll and pitch std in a 34 s hover, barometer height 0.25 to 1.2 m
(about ±0.5 m noise). With the stick at the bottom, touchdown bounced to 19° roll.

| Parameter | Value read | For a tether |
|---|---|---|
| `MPC_TKO_SPEED` | 1.5 m/s | 0.5 m/s |
| `MPC_Z_VEL_MAX_UP` | 3 m/s | 1 m/s |
| `MPC_THR_HOVER` | 0.5 | measured 0.72 |

Fly with the RC transmitter, not a QGroundControl joystick (250 ms radio delay).

## Tilt on takeoff

In Stabilized mode the rate integrator winds up between "Takeoff detected" and liftoff. To avoid it:

- Take off in Altitude mode, where the integrator is held while landed.
- In Stabilized, raise the throttle from idle to about 70% within 1 s.
- Calibrate level horizon on a level surface and the radio with trims centred.
- Do not cut the throttle when disturbed in the air.

Other causes, propellers off:

| Check | Fix if wrong |
|---|---|
| [Motor test](#motor-test) order and direction | Reassign or swap wires |
| Armed in Stabilized at quarter throttle, tipping the frame speeds up the low side | **Autopilot Orientation** or level horizon |
| All motors start together on the all-motors slider | [ESC calibration](#esc-calibration) |
| **Radio** page: sticks centred at rest, roll bar follows the stick | Recalibrate the radio |
| Propellers match [Q-ball quadrotor](README.md) | Refit |
| Each motor turns freely by hand and runs smoothly and cool at one third | Swap ESCs; replace the motor if the fault follows it |

## Solder a motor wire

1. Unplug the battery. Put 25 mm of heat shrink on one wire, 10 cm from the joint.
2. Strip 10 mm, interleave the strands and twist flat.
3. With a hot iron, heat from below and feed rosin-core solder (never plumbing solder or
   flux) from above until the bundle is shiny.
4. Hold still 5 s, shrink the tubing, pull to test. If the tubing shrank early, use three
   layers of electrical tape and a cable tie at each end.
