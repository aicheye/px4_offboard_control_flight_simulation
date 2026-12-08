#!/usr/bin/env bash
#
# Idempotently ensures PX4 SITL + Gazebo, the Gazebo GUI, and MicroXRCEAgent are
# running, then blocks until /fmu/out/vehicle_status_v4 is visible in ROS 2 -
# the single topic that only appears once PX4 SITL is up AND MicroXRCEAgent is
# actively bridging its uXRCE-DDS client into ROS 2.
#
# Exits 0 once ready, exits 1 on timeout.

READY_TIMEOUT_SEC="${READY_TIMEOUT_SEC:-90}"

# PX4-Autopilot and px4_ros2_ws, built by distrobox/setup.sh into deps/ in the
# repository. With colcon --symlink-install this script links back to the
# repository and finds deps/ itself; otherwise set PX4_DEPS.
if [ -z "$PX4_DEPS" ]; then
    PX4_DEPS="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)/deps"
fi
if [ ! -d "$PX4_DEPS/PX4-Autopilot" ]; then
    echo "[ensure_sim_ready] ERROR: no PX4-Autopilot in $PX4_DEPS; set PX4_DEPS to the repository's deps/ folder." >&2
    exit 1
fi

source /opt/ros/humble/setup.bash
source "$PX4_DEPS/px4_ros2_ws/install/setup.bash"

if ! pgrep -f "build/px4_sitl_default/bin/px4" > /dev/null; then
    echo "[ensure_sim_ready] PX4 SITL not running. Starting 'make px4_sitl gz_x500'..."
    (
        cd "$PX4_DEPS/PX4-Autopilot"
        setsid env CMAKE_POLICY_VERSION_MINIMUM=3.5 make px4_sitl gz_x500 \
            > /dev/null 2>&1 < /dev/null &
        disown
    )
else
    echo "[ensure_sim_ready] PX4 SITL already running."
fi

if ! pgrep -f "MicroXRCEAgent" > /dev/null; then
    echo "[ensure_sim_ready] MicroXRCEAgent not running. Starting it..."
    setsid MicroXRCEAgent udp4 -p 8888 -v 6 > /dev/null 2>&1 < /dev/null &
    disown
else
    echo "[ensure_sim_ready] MicroXRCEAgent already running."
fi

echo "[ensure_sim_ready] Waiting for /fmu/out/vehicle_status_v4 (timeout ${READY_TIMEOUT_SEC}s)..."

elapsed=0
while ! ros2 topic list 2>/dev/null | grep -q "/fmu/out/vehicle_status_v4"; do
    if [ "$elapsed" -ge "$READY_TIMEOUT_SEC" ]; then
        echo "[ensure_sim_ready] ERROR: timed out waiting for PX4/MicroXRCEAgent to be ready." >&2
        exit 1
    fi
    sleep 2
    elapsed=$((elapsed + 2))
done

echo "[ensure_sim_ready] Simulator and MicroXRCEAgent confirmed ready."

# The Gazebo GUI is a separate client process from the server and can die (or
# fail to start) independently while the server keeps running. 'make px4_sitl
# gz_x500' normally auto-spawns it, but that can lag a few seconds behind
# PX4/MicroXRCEAgent becoming ready (independent startup timelines) - give it
# a grace period to appear on its own before falling back to starting one
# ourselves, so we don't race the internal auto-spawn and end up with two.
GUI_GRACE_SEC=8
waited=0
while [ "$waited" -lt "$GUI_GRACE_SEC" ] && ! pgrep -f "gz sim -g" > /dev/null; do
    sleep 1
    waited=$((waited + 1))
done

if ! pgrep -f "gz sim -g" > /dev/null; then
    echo "[ensure_sim_ready] Gazebo GUI not running after ${GUI_GRACE_SEC}s. Starting 'gz sim -g'..."
    setsid gz sim -g > /dev/null 2>&1 < /dev/null &
    disown
else
    echo "[ensure_sim_ready] Gazebo GUI already running."
fi

# Belt-and-braces: if more than one GUI client ended up running anyway (the
# race above is unlikely but not impossible), keep only the oldest and close
# the rest so exactly one GUI window is guaranteed, not just likely.
sleep 1
gui_pids=($(pgrep -f "gz sim -g" | sort -n))
if [ "${#gui_pids[@]}" -gt 1 ]; then
    echo "[ensure_sim_ready] WARNING: ${#gui_pids[@]} Gazebo GUI processes found; closing extras, keeping PID ${gui_pids[0]}."
    for pid in "${gui_pids[@]:1}"; do
        kill "$pid" 2>/dev/null
    done
fi

exit 0
