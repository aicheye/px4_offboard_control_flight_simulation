#!/usr/bin/env bash
# Fly baro_hover once in PX4 v1.15.4 SITL (SIH quadrotor, no GPS) and check it.
#
# Run from the host:
#   docker run --rm -v "$PWD":/ws/src/repo px4-sitl:1.15.4 bash /ws/src/repo/docker/sitl/baro_hover_test.sh
#
# Writes PX4's console, the node's log and the flight CSV to /ws/src/repo/docker/sitl/out/.
set -eo pipefail

REPO=/ws/src/repo
OUT=$REPO/docker/sitl/out
PX4=/opt/PX4-Autopilot/build/px4_sitl_default
HOVER_THRUST=${HOVER_THRUST:-0.5}   # SIH quadx: 1 kg, 4 x 5 N rotors, so 9.81/20 = 0.49
mkdir -p "$OUT"

# SIH quadrotor with the simulated GPS turned off, like the Q-ball: the EKF
# has a barometer, a magnetometer and the IMU, and no horizontal position.
cat > $PX4/etc/init.d-posix/airframes/10049_sihsim_quadx_nogps <<'EOF'
#!/bin/sh
# @name SIH quadrotor X without GPS
# @type Quadrotor
. ${R}etc/init.d-posix/airframes/10040_sihsim_quadx
param set SENS_EN_GPSSIM 0
param set EKF2_GPS_CTRL 0
param set EKF2_HGT_REF 0
param set COM_ARM_WO_GPS 1
param set COM_RC_IN_MODE 4
param set NAV_DLL_ACT 0
param set NAV_RCL_ACT 0
# SIH adds 0.5 to 1.7 m/s^2 of accelerometer noise, so PX4 never detects the
# vehicle at rest. With gravity-vector fusion on (EKF2_IMU_CTRL bit 2) the EKF
# then skips fake-position fusion and never aligns tilt. Simulation only.
param set EKF2_IMU_CTRL 3
# Match the EKF's accelerometer noise to SIH's. With the default 0.35 the EKF
# height wanders by about 1 m on the ground in SIH. Simulation only.
param set EKF2_ACC_NOISE 1.5
EOF

source /opt/ros/humble/setup.bash
source /opt/px4_ros2_ws/install/setup.bash

echo "== build"
cd /ws && colcon build --packages-select px4_flight_manager > "$OUT/colcon.log" 2>&1 \
  || { cat "$OUT/colcon.log"; exit 1; }
source /ws/install/setup.bash

echo "== start PX4 SIH and the XRCE agent"
rm -rf $PX4/rootfs && mkdir -p $PX4/rootfs
(cd $PX4/rootfs && PX4_SIM_MODEL=sihsim_quadx_nogps ../bin/px4 -d ../etc > "$OUT/px4.log" 2>&1) &
MicroXRCEAgent udp4 -p 8888 > "$OUT/agent.log" 2>&1 &
trap 'kill $(jobs -p) 2>/dev/null || true' EXIT

for _ in $(seq 60); do
  ros2 topic list 2>/dev/null | grep -q /fmu/out/vehicle_local_position && break
  sleep 1
done
ros2 topic list | grep -q /fmu/out/vehicle_local_position || { echo "PX4 topics missing"; tail -40 "$OUT/px4.log"; exit 1; }
# The EKF needs some seconds to align and settle its height on the ground.
sleep 15

# SIH's true height, polled from the PX4 shell, with the wall clock time.
(cd $PX4/rootfs && while true; do
   z=$(../bin/px4-listener vehicle_local_position_groundtruth | awk '$1=="z:"{print $2; exit}')
   echo "$(date +%s.%N) $z"
   sleep 0.1
 done > "$OUT/truth.txt") &

echo "== run baro_hover"
ros2 run px4_flight_manager baro_hover --ros-args \
  -p hover_thrust:=$HOVER_THRUST -p takeoff_height:=1.0 > "$OUT/baro_hover.log" 2>&1 &

set +e
python3 $REPO/px4_flight_manager/scripts/baro_hover_check.py \
  --hover 20 --target 1.0 --csv "$OUT/flight.csv" --truth "$OUT/truth.txt"
rc=$?
set -e

cp "$OUT/flight.csv" "$OUT/flight_ht${HOVER_THRUST}.csv"
# PX4's own log, with the simulator's true pose, for render_video.py.
sleep 2
cp "$(ls -t $PX4/rootfs/log/*/*.ulg | head -1)" "$OUT/flight.ulg"
chown -R "$(stat -c %u:%g $REPO)" "$OUT"
echo "== baro_hover log"; cat "$OUT/baro_hover.log"
echo "== PX4 warnings and errors"; grep -E 'WARN|ERROR' "$OUT/px4.log" | tail -20 || true
exit $rc
