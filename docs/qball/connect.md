# Connect to the quadrotor

| Link | Laptop device | Use |
|---|---|---|
| USB-C | `/dev/ttyACM0` | Setup, calibration, parameters, log download |
| Telemetry radio | `/dev/ttyUSB0`, 57600 baud | Monitoring, arming, modes, parameters |

| Measured 2026-11-16 (MAVROS) | Radio | USB |
|---|---|---|
| `/mavros/imu/data` | 5 Hz | 50 Hz |
| `/mavros/local_position/pose` | 0.5 Hz | 30 Hz |
| Round trip | 135 to 440 ms, median 250 ms | not measured |

Only one program can hold a port. The ground radio can move to `ttyUSB1`; this path is stable:
`/dev/serial/by-id/usb-FTDI_FT231X_USB_UART_D30JUHDW-if00-port0`.

## QGroundControl

```bash
mkdir -p ~/.local/opt/qgroundcontrol && cd ~/.local/opt/qgroundcontrol
curl -LO https://github.com/mavlink/qgroundcontrol/releases/download/v5.1.5/QGroundControl-x86_64.AppImage
chmod +x QGroundControl-x86_64.AppImage
./QGroundControl-x86_64.AppImage
```

- Add yourself to `dialout` (`sudo usermod -aG dialout $USER`, then log in again).
- Install `libfuse.so.2` (`fuse-libs` on Fedora, `libfuse2` on Ubuntu), or run the
  AppImage with `--appimage-extract-and-run`.

It connects without configuration. If not within 15 s, run `sudo systemctl stop ModemManager` and replug. The
`Unknown 'function': "center"` and geolocation errors are harmless.

**Not Ready** in the toolbar lists failed arming checks:

| Failed check | Blocks | Cause |
|---|---|---|
| No manual control input | Manual, Stabilized, Altitude, Acro | Transmitter off or not bound |
| No valid position estimate | Position, Hold, Takeoff, Land, Orbit | No position source |
| No valid global position estimate | Hold, Mission, Return | No GPS |
| No offboard signal | Offboard | No setpoints |

**Logs.** QGroundControl saves `~/Documents/QGroundControl/Telemetry/<date> <time>.tlog`;
the Q-ball's are in `logs/telemetry/` (ignored by git). Over the radio they hold attitude
at about 6 Hz and motor outputs at 0.5 Hz, too slow for oscillations.

## Telemetry radios

| | Air radio | Ground radio |
|---|---|---|
| Hardware | SunFounder HM-TRP, no USB | HM-TRP with FTDI FT231X USB |
| Firmware | SiK 1.7 | RFD SiK 2.0 |
| Port | Pixhawk TELEM1 (`/dev/ttyS5` in PX4) | `/dev/ttyUSB0` |

Both radios, stored through power loss: `SERIAL_SPEED=57`, `AIR_SPEED=64`, `NETID=25`,
`MIN_FREQ=915000`, `MAX_FREQ=928000`, `NUM_CHANNELS=50`, `TXPOWER=20` (100 mW),
`ECC=0`, `MAVLINK=1`.

```{warning}
`ECC` must be 0 on both radios. With `ECC=1` on both, nothing parses as MAVLink; with
mismatched values the radios do not link. The air radio shipped with `ECC=1`.
```

```{warning}
Fit the antennas before powering a radio. Reversed power can destroy it.
```

| TELEM1 pin | Signal | Radio wire |
|---|---|---|
| 1 (triangle) | 5 V | red |
| 2 | TX | radio RX |
| 3 | RX | radio TX |
| 6 | GND | black |

Swapped TX and RX do no damage.

**Ground radio settings.** Open `/dev/ttyUSB0` at 57600, wait 1 s, type `+++` without
Enter, wait for `OK`. Then `ATI` (version), `ATI5` (all settings), `ATS5=0` (`ECC` to 0),
`AT&W` (save), `ATZ` (restart), `ATO` (leave).

**Air radio settings**, through the Pixhawk over USB:

1. Open **Analyze Tools**, then **MAVLink Console**, and run:

   ```text
   mavlink stop -d /dev/ttyS5
   cat /dev/ttyS5 &
   echo -n "+++" > /dev/ttyS5
   ```

2. The shell cannot send a carriage return. Write each AT command to a file ending in
   `\r`, upload it to `/fs/microsd` by MAVLink FTP, and run `cat /fs/microsd/<file> > /dev/ttyS5`.
3. Reboot the Pixhawk afterwards; restarting MAVLink from the shell breaks receiving.

**Limits.** The downlink lost 0.2% at 800 B/s on the bench. The radios alternate turns of
about 114 ms, giving the 250 ms round trip. MAVROS time sync fails (over 200 ms),
closed-loop control is not possible, and uXRCE-DDS needs more bandwidth. Untried fixes: `AIR_SPEED=250` on both (shorter
range; SiK 1.7 has no `MAX_WINDOW`), or a separate control link ([companion computer](companion.md)).

## MAVROS

Outside Ubuntu, run MAVROS in Docker:

```dockerfile
FROM ros:humble-ros-base
RUN apt-get update \
 && apt-get install -y --no-install-recommends ros-humble-mavros ros-humble-mavros-extras \
 && rm -rf /var/lib/apt/lists/*
RUN /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
```

```bash
docker build -t mavros:humble .
docker run --rm -it --network none --security-opt label=disable \
  --device /dev/ttyUSB0:/dev/radio mavros:humble bash -c \
  'source /opt/ros/humble/setup.bash && ros2 launch mavros px4.launch fcu_url:=serial:///dev/radio:57600 namespace:=mavros'
```

For USB use `--device /dev/ttyACM0:/dev/radio`. `namespace:=mavros` is required with MAVROS
2.17. In the container, `ros2 topic echo /mavros/state` shows `connected: true`.

Only reading was tested; arming, modes and setpoints through MAVROS were not.
