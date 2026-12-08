# Companion computer (Raspberry Pi)

A Raspberry Pi Zero 2 W on the Q-ball connects the Pixhawk to ROS 2. It runs the
Micro XRCE-DDS agent, which bridges PX4's uORB topics to ROS 2 topics under `/fmu/`.
Any computer on the same network with `px4_msgs` built can then read the vehicle's state
and send it commands.

| Item | Value |
|---|---|
| Computer | Raspberry Pi Zero 2 W, Wi-Fi 2.4 GHz only |
| Operating system | Ubuntu 22.04 arm64, hostname `ubuntu`, user `ubuntu` |
| Flight controller | Pixhawk 6C Mini, **PX4 1.17** |
| Link to the Pixhawk | Pi serial port `/dev/serial0` to TELEM2, 921600 baud |
| Agent | `microxrce-agent.service`, starts at boot |

The Gazebo simulation in this repository uses PX4 1.15.4. Messages are versioned between
the two (for example `vehicle_status` in 1.15 and `vehicle_status_v1` in 1.17), so build
`px4_msgs` from the branch that matches the firmware you talk to. A mismatched build lists
the topics but receives nothing.

## Wiring

| Pi header pin | TELEM2 pin |
|---|---|
| 8 (TX) | 3 (RX) |
| 10 (RX) | 2 (TX) |
| 6 (GND) | 6 (GND) |

## PX4 parameters

| Parameter | Value |
|---|---|
| `UXRCE_DDS_CFG` | 102 (TELEM2) |
| `SER_TEL2_BAUD` | 921600 |
| `MAV_1_CONFIG` | 0, so MAVLink does not also claim TELEM2 |

In the MAVLink console of QGroundControl, `uxrce_dds_client status` shows whether the
client has a session with the agent.

## Reach the Pi

- **Over USB:** plug a cable into the Pi's middle port, marked USB. The Pi appears as a
  USB network adapter at `192.168.7.2`. Give the laptop's side a static address, for
  example with NetworkManager:

  ```bash
  nmcli con add type ethernet con-name pi-usb match.driver cdc_ether \
    ipv4.method manual ipv4.addresses 192.168.7.1/24 ipv4.never-default yes
  ssh ubuntu@192.168.7.2
  ```

- **Over Wi-Fi:** the Pi joins `cams_multiagent_system` and gets an address by DHCP.
  The lab network has no internet access.

## Use ROS 2 from a laptop

1. Join the laptop to `cams_multiagent_system`.
2. Restart the agent on the Pi (see [Known problems](#known-problems)):
   `ssh -t ubuntu@<pi address> sudo systemctl restart microxrce-agent`
3. Build `px4_msgs` from `release/1.17` in a workspace outside the home folder and source
   it together with ROS 2 Humble.
4. Check the link: `ros2 topic list | grep /fmu/` should list about 65 topics, and
   `ros2 topic echo /fmu/out/vehicle_status_v1` should print messages.

Arm and disarm with a plain ROS 2 command (propellers off). Set `param1` to `0.0` to
disarm:

```bash
ros2 topic pub -w 1 --once --qos-reliability best_effort /fmu/in/vehicle_command \
  px4_msgs/msg/VehicleCommand "{command: 400, param1: 1.0, target_system: 1, \
  target_component: 1, source_system: 1, source_component: 1, from_external: true}"
```

Leave `timestamp` at 0 in messages sent to PX4. PX4 stamps them on arrival, so the Pi's
clock does not need to be correct.

## Known problems

- **The agent starts before Wi-Fi has an address.** Its DDS participant then advertises
  only the USB and loopback addresses, and a laptop on Wi-Fi sees no topics. Restart the
  agent after every boot until the service is made to wait for the network.
- Takeoff and landing from ROS 2 have only been run in simulation. The vehicle has no
  position estimate, so PX4 refuses the modes that need one.

## Rebuild the SD card

Starting from Ubuntu 22.04 Server for the Pi with ROS 2 Humble installed:

1. In `cmdline.txt` on the boot partition, remove `console=serial0,115200` and add
   `modules-load=dwc2,g_ether` after `rootwait`.
2. Run `sudo systemctl mask serial-getty@ttyS0.service`. A login prompt on the serial
   port takes it over, and the agent fails with "permission denied".
3. Create `/etc/netplan/60-usb0.yaml` (mode 600) and run `sudo netplan apply`:

   ```yaml
   network:
     version: 2
     ethernets:
       usb0:
         addresses: [192.168.7.2/24]
         optional: true
   ```

4. Build and install [Micro-XRCE-DDS-Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent)
   and add a systemd service whose command is
   `/usr/local/bin/MicroXRCEAgent serial --dev /dev/serial0 -b 921600`.

Reference: [PX4 guide to the Raspberry Pi companion](https://docs.px4.io/main/en/companion_computer/pixhawk_rpi).
