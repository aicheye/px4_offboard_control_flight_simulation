#!/usr/bin/env bash
# Fly baro_hover in PX4 v1.15.4 SITL with Gazebo Harmonic (x500, GPS off),
# with the Gazebo window open. Run from the repo root on the host:
#
#   distrobox enter px4-gz -- bash distrobox/baro_hover_gazebo.sh           # automatic flight and checks
#   distrobox enter px4-gz -- bash distrobox/baro_hover_gazebo.sh --manual  # you call the services
#   distrobox enter px4-gz -- bash distrobox/baro_hover_gazebo.sh --arm-demo  # arm_disarm only, no flight
#   distrobox enter px4-gz -- bash distrobox/baro_hover_gazebo.sh --position  # position_hover on simulated motion capture
#
# --position replaces the barometer-only flight: Gazebo's true pose goes through
# gz_ground_truth and mocap_to_px4 into PX4 as external vision, the same path as
# the lab's motion capture, and position_hover takes off, holds and lands.
#
# --manual starts everything and waits; from another terminal in the box:
#   ros2 service call /baro_hover/takeoff std_srvs/srv/Trigger {}
#   ros2 service call /baro_hover/land std_srvs/srv/Trigger {}
# Ctrl+C stops PX4, Gazebo, the agent and the node.
#
# Needs distrobox/setup.sh to have run in the box. HEADLESS=1 hides the window.
set -eo pipefail

REPO=$(cd "$(dirname "$0")/.." && pwd)
PX4_DIR=$REPO/deps/PX4-Autopilot/build/px4_sitl_default
WS=$REPO/deps/baro_hover_ws
OUT=$REPO/distrobox/out
HOVER_THRUST=${HOVER_THRUST:-0.6}
DRIFT_COMP=${DRIFT_COMP:-false}  # rotor-drag drift compensation in baro_hover (not effective in Gazebo)
ESTIMATOR=${ESTIMATOR:-ekf}      # baro_hover estimator: ekf (PX4) or raw (own, from raw gyro, accel, baro)
IMU_CTRL=${IMU_CTRL:-7}           # EKF2_IMU_CTRL; 7 is PX4's default (gravity-vector fusion on)
# EKF2_GND_EFF_DZ, m: for 10 s after takeoff PX4 ignores barometer readings up
# to this far below its estimate (ground effect). PX4's default 4.0 let the
# vehicle sink to 0.23 m unnoticed. Gazebo does not simulate ground effect.
GND_EFF_DZ=${GND_EFF_DZ:-0}
# EKF2_BARO_NOISE, m: PX4's default 3.5 let the height estimate drift 0.2 to
# 0.3 m from the barometer.
BARO_NOISE=${BARO_NOISE:-0.5}
MANUAL=0
ARM_DEMO=0
POSITION=0
[ "$1" = "--manual" ] && MANUAL=1
[ "$1" = "--arm-demo" ] && ARM_DEMO=1
[ "$1" = "--position" ] && POSITION=1
mkdir -p "$OUT"

# x500 with no GPS, like the Q-ball: barometer, magnetometer and IMU only.
# It sources the stock gz_x500 airframe, so Gazebo still spawns the x500.
cat > $PX4_DIR/etc/init.d-posix/airframes/4049_gz_x500_nogps <<EOF
#!/bin/sh
# @name Gazebo x500 without GPS
# @type Quadrotor
. \${R}etc/init.d-posix/airframes/4001_gz_x500
param set SENS_EN_GPSSIM 0
param set EKF2_GPS_CTRL 0
param set EKF2_HGT_REF 0
param set COM_ARM_WO_GPS 1
param set COM_RC_IN_MODE 4
param set NAV_DLL_ACT 0
param set NAV_RCL_ACT 0
param set EKF2_BARO_NOISE $BARO_NOISE
param set EKF2_IMU_CTRL $IMU_CTRL
param set EKF2_GND_EFF_DZ $GND_EFF_DZ
EOF

# The same vehicle with Gazebo's true pose fused as external vision (motion capture).
cat > $PX4_DIR/etc/init.d-posix/airframes/4050_gz_x500_mocap <<EOF
#!/bin/sh
# @name Gazebo x500 with motion capture
# @type Quadrotor
. \${R}etc/init.d-posix/airframes/4049_gz_x500_nogps
param set EKF2_EV_CTRL 11
param set EKF2_HGT_REF 3
param set EKF2_MAG_TYPE 5
param set EKF2_EV_DELAY 0
EOF
AIRFRAME=4049; ROOTFS=rootfs_nogps
[ $POSITION = 1 ] && { AIRFRAME=4050; ROOTFS=rootfs_mocap; }

source /opt/ros/humble/setup.bash
source $REPO/deps/px4_ros2_ws/install/setup.bash

echo "== build px4_flight_manager"
colcon --log-base $WS/log build --base-paths "$REPO" --packages-select px4_flight_manager gz_tf2 \
  --build-base $WS/build --install-base $WS/install > "$OUT/colcon.log" 2>&1 \
  || { cat "$OUT/colcon.log"; exit 1; }
source $WS/install/setup.bash

cleanup() {
  kill $(jobs -p) 2>/dev/null || true
  pkill -f "[g]z sim" 2>/dev/null || true
  pkill -f "^\.\./bin/px4 -w" 2>/dev/null || true
  pkill -x MicroXRCEAgent 2>/dev/null || true
  # "ros2 run" does not pass the signal on to the node it started.
  pkill -f "[l]ib/px4_flight_manager/(baro_hover|position_hover|mocap_to_px4|arm_disarm)" 2>/dev/null || true
  pkill -f "[l]ib/gz_tf2/gz_ground_truth" 2>/dev/null || true
}
trap cleanup EXIT
# Leftovers from an interrupted run make PX4 spawn into a stale Gazebo.
cleanup
# A ROS 2 daemon left in a bad state makes `ros2` calls fail; the checks below
# also run without it, because `timeout` can kill a daemon while it starts.
ros2 daemon stop > /dev/null 2>&1 || true
sleep 2

echo "== start the XRCE agent, PX4 and Gazebo"
# A PX4 that was killed leaves its lock behind, and the next one refuses to start.
if ! pgrep -f "^\.\./bin/px4 -w" > /dev/null; then
  rm -f /tmp/px4_lock-0 /tmp/px4-sock-0
fi
MicroXRCEAgent udp4 -p 8888 > "$OUT/agent.log" 2>&1 &
# A separate working folder keeps these parameters out of the normal gz_x500
# runs' parameters.bson.
mkdir -p $PX4_DIR/$ROOTFS
export QT_QPA_PLATFORM=${QT_QPA_PLATFORM:-xcb}
# Keep Gazebo discovery on this machine and in this run, so PX4 does not find
# and spawn into another Gazebo world (on the network or left from a crash).
export GZ_IP=127.0.0.1
export GZ_PARTITION=baro_hover_$$
# Model and world paths for Gazebo; PX4's build writes this file into rootfs/.
source $PX4_DIR/rootfs/gz_env.sh
(cd $PX4_DIR/$ROOTFS && rm -f parameters*.bson && \
  PX4_SYS_AUTOSTART=$AIRFRAME PX4_SIM_MODEL=gz_x500 ../bin/px4 -w . -d ../etc > "$OUT/px4.log" 2>&1) &

# Wait for a message: the ROS 2 daemon can list topics from an earlier run.
ready=0
for _ in $(seq 40); do
  if timeout 5 ros2 topic echo --no-daemon --once /fmu/out/vehicle_local_position px4_msgs/msg/VehicleLocalPosition \
       > /dev/null 2>&1; then ready=1; break; fi
done
[ $ready = 1 ] || { echo "No data from PX4"; grep -v "curr:" "$OUT/px4.log" | tail -30; exit 1; }
if [ $POSITION = 1 ]; then
  ros2 run gz_tf2 gz_ground_truth --ros-args -p publish_tf:=false > "$OUT/ground_truth.log" 2>&1 &
  ros2 run px4_flight_manager mocap_to_px4 --ros-args \
    -p pose_topic:=/gazebo/x500_0/ground_truth_pose > "$OUT/mocap_to_px4.log" 2>&1 &
fi
echo "== waiting 15 s for the EKF to settle"
sleep 15

# Gazebo's true height, from PX4's ground truth topic, for the check.
(cd $PX4_DIR/$ROOTFS && while true; do
   z=$(../bin/px4-listener vehicle_local_position_groundtruth | awk '$1=="z:"{print $2; exit}')
   echo "$(date +%s.%N) $z"
   sleep 0.1
 done > "$OUT/truth.txt") &

if [ $POSITION = 1 ]; then
  ros2 run px4_flight_manager position_hover --ros-args -p takeoff_height:=1.0 \
    > "$OUT/position_hover.log" 2>&1 &
  if [ $MANUAL = 1 ]; then tail -f "$OUT/position_hover.log"; fi
  set +e
  python3 $REPO/px4_flight_manager/scripts/position_hover_check.py \
    --hover 20 --target 1.0 --csv "$OUT/position_flight.csv"
  rc=$?
  set -e
  sleep 2
  cp "$(ls -t $PX4_DIR/$ROOTFS/log/*/*.ulg | head -1)" "$OUT/position_flight.ulg"
  echo "== position_hover log"; cat "$OUT/position_hover.log"
  exit $rc
fi

if [ $ARM_DEMO = 1 ]; then
  ros2 run px4_flight_manager arm_disarm > "$OUT/arm_disarm.log" 2>&1 &
  echo "Ready. In another terminal: distrobox enter px4-gz, then"
  echo "  source /opt/ros/humble/setup.bash && source $REPO/deps/px4_ros2_ws/install/setup.bash"
  echo "  ros2 service call /arm_disarm/arm std_srvs/srv/Trigger {}"
  echo "  ros2 service call /arm_disarm/disarm std_srvs/srv/Trigger {}"
  echo "PX4 disarms by itself after COM_DISARM_PRFLT s (10) without a takeoff."
  echo "Ctrl+C here to stop."
  tail -f "$OUT/arm_disarm.log"
fi

echo "== run baro_hover (hover_thrust $HOVER_THRUST)"
ros2 run px4_flight_manager baro_hover --ros-args \
  -p hover_thrust:=$HOVER_THRUST -p takeoff_height:=1.0 \
  -p drift_comp:=$DRIFT_COMP -p drag_coeff:=0.12 -p estimator:=$ESTIMATOR $NODE_ARGS > "$OUT/baro_hover.log" 2>&1 &

if [ $MANUAL = 1 ]; then
  echo "Ready. In another terminal: distrobox enter px4-gz, then"
  echo "  source /opt/ros/humble/setup.bash && source $REPO/deps/px4_ros2_ws/install/setup.bash"
  echo "  ros2 service call /baro_hover/takeoff std_srvs/srv/Trigger {}"
  echo "  ros2 service call /baro_hover/land std_srvs/srv/Trigger {}"
  echo "Ctrl+C here to stop."
  tail -f "$OUT/baro_hover.log"
fi

set +e
python3 $REPO/px4_flight_manager/scripts/baro_hover_check.py \
  --hover 20 --target 1.0 --csv "$OUT/flight.csv" --truth "$OUT/truth.txt"
rc=$?
set -e
sleep 2
cp "$(ls -t $PX4_DIR/rootfs_nogps/log/*/*.ulg | head -1)" "$OUT/flight.ulg"
echo "== baro_hover log"; cat "$OUT/baro_hover.log"
exit $rc
