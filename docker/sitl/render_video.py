"""
Render a video of one baro_hover SITL flight.

Reads PX4's log (flight.ulg) for the simulator's true pose, the EKF height and
the thrust setpoint, and baro_hover_check.py's CSV (flight.csv) for the node's
states. Draws the vehicle at its true pose in 3D beside plots of height and
thrust, and labels the moments the takeoff and land services were called.

    uv run --no-project --with pyulog --with matplotlib \\
        python docker/sitl/render_video.py docker/sitl/out
"""

import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.animation import FFMpegWriter  # noqa: E402
from pyulog import ULog  # noqa: E402

FPS = 30
ARM = 0.25        # m, rotor distance from the centre along each axis of the X
ROTOR_R = 0.10    # m
TARGET = 1.0      # m

# PX4 world NED -> plot ENU (x east, y north, z up)
NED_TO_ENU = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]], dtype=float)


def quat_to_rot(q):
    """Rotation matrix body FRD -> world NED from PX4's [w, x, y, z]."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def topic(ulog, name):
    return next(d.data for d in ulog.data_list if d.name == name)


def main(out_dir):
    out = Path(out_dir)
    ulog = ULog(str(out / "flight.ulg"), [
        "vehicle_local_position_groundtruth", "vehicle_attitude_groundtruth",
        "vehicle_local_position", "vehicle_status", "vehicle_attitude_setpoint"])
    gt_pos = topic(ulog, "vehicle_local_position_groundtruth")
    gt_att = topic(ulog, "vehicle_attitude_groundtruth")
    est = topic(ulog, "vehicle_local_position")
    status = topic(ulog, "vehicle_status")
    att_sp = topic(ulog, "vehicle_attitude_setpoint")

    # Align the node's CSV to PX4 time at the first armed sample.
    armed_idx = np.nonzero(status["arming_state"] == 2)[0]
    t_arm_px4 = status["timestamp"][armed_idx[0]] * 1e-6
    t_disarm_px4 = status["timestamp"][armed_idx[-1] + 1] * 1e-6
    rows = list(csv.DictReader(open(out / "flight.csv")))
    t_arm_csv = next(float(r["t"]) for r in rows if r["armed"] == "1")
    offset = t_arm_px4 - t_arm_csv
    states = [(float(r["t"]) + offset, r["state"]) for r in rows]
    t_takeoff = next(t for t, s in states if s == "PRESTREAM")
    t_land = next(t for t, s in states if s == "LAND")

    t0 = t_takeoff - 2.0
    t1 = t_disarm_px4 + 3.0

    def series(data, key):
        return data["timestamp"] * 1e-6 - t0, data[key]

    # True position in ENU, relative to the start; true height above ground.
    tg = gt_pos["timestamp"] * 1e-6 - t0
    p_ned = np.stack([gt_pos["x"], gt_pos["y"], gt_pos["z"]], axis=1)
    p_ned -= p_ned[np.searchsorted(tg, 0.0)]
    p_enu = p_ned @ NED_TO_ENU.T
    ta = gt_att["timestamp"] * 1e-6 - t0
    quats = np.stack([gt_att[f"q[{i}]"] for i in range(4)], axis=1)

    te, ze = series(est, "z")
    z_arm = np.interp(t_arm_px4 - t0, te, ze)
    h_est = -(ze - z_arm)
    ts, thrust = series(att_sp, "thrust_body[2]")
    thrust = -thrust

    duration = t1 - t0
    frames = np.arange(0.0, duration, 1.0 / FPS)

    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    fig.patch.set_facecolor("white")
    ax3 = fig.add_axes([0.0, 0.05, 0.52, 0.82], projection="3d")
    axh = fig.add_axes([0.57, 0.52, 0.25, 0.34])
    axt = fig.add_axes([0.57, 0.09, 0.25, 0.30])
    axp = fig.add_axes([0.84, 0.30, 0.15, 0.40])
    title = fig.text(0.02, 0.95, "", fontsize=17, weight="bold")
    cmd = fig.text(0.02, 0.90, "", fontsize=13, family="monospace", color="#1f5fbf")
    fig.text(0.98, 0.95, "PX4 v1.15.4 SITL (SIH), no GPS: barometer height only",
             fontsize=10, ha="right", color="0.35")

    # 3D scene: a window that follows the vehicle over a world-fixed floor grid,
    # so the grid moving under the vehicle shows the horizontal drift.
    span = 0.8
    ax3.set_zlim(0, 1.6)
    ax3.set_box_aspect((1, 1, 1))
    ax3.set_xlabel("east (m)")
    ax3.set_ylabel("north (m)")
    ax3.set_zlabel("height (m)")
    ax3.view_init(elev=14, azim=-60)
    grid_step = 0.25
    n_grid = int(2 * span / grid_step) + 1
    grid_x = [ax3.plot([], [], [], color="0.8", lw=0.6)[0] for _ in range(n_grid)]
    grid_y = [ax3.plot([], [], [], color="0.8", lw=0.6)[0] for _ in range(n_grid)]
    origin = ax3.plot([], [], [], "x", color="tab:green", ms=10, mew=2)[0]
    target_line = ax3.plot([], [], [], color="tab:green", lw=0.8, ls=":")[0]
    arms = [ax3.plot([], [], [], lw=3, color=c)[0]
            for c in ("tab:red", "tab:red", "0.2", "0.2")]
    rotors = [ax3.plot([], [], [], lw=1.5, color="tab:blue")[0] for _ in range(4)]
    shadow = ax3.plot([], [], [], "o", color="0.6", ms=10, alpha=0.5)[0]
    trail = ax3.plot([], [], [], lw=1, color="tab:orange", alpha=0.8)[0]

    # Rotor positions in body FRD (X frame); front pair drawn red.
    rotor_body = np.array([[ARM, ARM, 0], [ARM, -ARM, 0], [-ARM, -ARM, 0], [-ARM, ARM, 0]])
    circle = np.linspace(0, 2 * np.pi, 24)
    ring_body = np.stack([np.cos(circle), np.sin(circle), np.zeros_like(circle)], 1) * ROTOR_R

    # Height plot, drawn up to the current time
    t_true = tg
    h_true = p_enu[:, 2]
    l_true = axh.plot([], [], color="tab:orange", lw=1.6, label="true height")[0]
    l_est = axh.plot([], [], color="tab:blue", lw=1.2, ls="--",
                     label="EKF height (barometer)")[0]
    axh.axhline(TARGET, color="tab:green", lw=0.8, ls=":", label="target 1.0 m")
    axh.set_xlim(0, duration)
    axh.set_ylim(-0.7, 1.7)
    axh.set_ylabel("height (m)")
    axh.legend(loc="upper right", fontsize=8)
    axh.grid(alpha=0.3)
    l_thr = axt.plot([], [], color="tab:purple", lw=1.2, label="thrust setpoint")[0]

    # Top view of the true horizontal path
    ext = max(1.0, np.abs(p_enu[:, :2]).max() + 0.3)
    axp.set_xlim(-ext, ext)
    axp.set_ylim(-ext, ext)
    axp.set_aspect("equal")
    axp.set_title("top view, true path\n(no position feedback)", fontsize=9)
    axp.set_xlabel("east (m)", fontsize=8)
    axp.set_ylabel("north (m)", fontsize=8)
    axp.tick_params(labelsize=7)
    axp.grid(alpha=0.3)
    axp.plot([0], [0], "x", color="tab:green", ms=8, mew=2)
    l_path = axp.plot([], [], color="tab:orange", lw=1.2)[0]
    p_dot = axp.plot([], [], "o", color="tab:red", ms=5)[0]
    drift_txt = axp.text(0.02, -0.25, "", transform=axp.transAxes, fontsize=9)
    axt.set_xlim(0, duration)
    axt.set_ylim(0, 0.8)
    axt.set_xlabel("time (s)")
    axt.set_ylabel("thrust (0 to 1)")
    axt.legend(loc="upper right", fontsize=8)
    axt.grid(alpha=0.3)
    for ax in (axh, axt):
        for t_ev, label in ((t_takeoff - t0, "takeoff"), (t_land - t0, "land")):
            ax.axvline(t_ev, color="0.5", lw=0.8)
            if ax is axh:
                ax.text(t_ev + 0.3, -0.6, label, fontsize=8, color="0.4")
    cur_h = axh.axvline(0, color="k", lw=1)
    cur_t = axt.axvline(0, color="k", lw=1)

    state_times = np.array([t - t0 for t, _ in states])
    state_names = [s for _, s in states]
    labels = {
        "IDLE": "On the ground, disarmed",
        "PRESTREAM": "Streaming setpoints",
        "ARMING": "Offboard mode, arming",
        "CLIMB": "Climbing to 1.0 m",
        "HOVER": "Hovering at 1.0 m",
        "LAND": "Landing at 0.3 m/s",
        "DISARM": "Touched down, disarming",
    }

    writer = FFMpegWriter(fps=FPS, bitrate=4000)
    path = out / "baro_hover_sim.mp4"
    with writer.saving(fig, str(path), dpi=100):
        for k, t in enumerate(frames):
            i = min(np.searchsorted(tg, t), len(tg) - 1)
            j = min(np.searchsorted(ta, t), len(ta) - 1)
            pos = p_enu[i]
            r_enu = NED_TO_ENU @ quat_to_rot(quats[j])
            centres = rotor_body @ r_enu.T + pos
            for n, a in enumerate(arms):
                c = centres[n]
                a.set_data_3d([pos[0], c[0]], [pos[1], c[1]], [pos[2], c[2]])
            for n, rr in enumerate(rotors):
                ring = ring_body @ r_enu.T + centres[n]
                rr.set_data_3d(ring[:, 0], ring[:, 1], ring[:, 2])
            shadow.set_data_3d([pos[0]], [pos[1]], [0.0])
            cx, cy = pos[0], pos[1]
            ax3.set_xlim(cx - span, cx + span)
            ax3.set_ylim(cy - span, cy + span)
            gx0 = np.ceil((cx - span) / grid_step) * grid_step
            gy0 = np.ceil((cy - span) / grid_step) * grid_step
            for n in range(n_grid):
                gx = gx0 + n * grid_step
                gy = gy0 + n * grid_step
                if gx <= cx + span:
                    grid_x[n].set_data_3d([gx, gx], [cy - span, cy + span], [0, 0])
                else:
                    grid_x[n].set_data_3d([], [], [])
                if gy <= cy + span:
                    grid_y[n].set_data_3d([cx - span, cx + span], [gy, gy], [0, 0])
                else:
                    grid_y[n].set_data_3d([], [], [])
            if abs(cx) < span and abs(cy) < span:
                origin.set_data_3d([0.0], [0.0], [0.0])
            else:
                origin.set_data_3d([], [], [])
            target_line.set_data_3d([cx - span, cx + span], [cy, cy], [TARGET, TARGET])
            l_true.set_data(t_true[:i + 1], h_true[:i + 1])
            ke = np.searchsorted(te, t)
            l_est.set_data(te[:ke], h_est[:ke])
            kt = np.searchsorted(ts, t)
            l_thr.set_data(ts[:kt], thrust[:kt])
            l_path.set_data(p_enu[:i + 1, 0], p_enu[:i + 1, 1])
            p_dot.set_data([cx], [cy])
            drift_txt.set_text(f"{np.hypot(cx, cy):.2f} m from start")
            lo = max(0, i - 400)
            seg = p_enu[lo:i + 1]
            inside = (np.abs(seg[:, 0] - pos[0]) < span) & (np.abs(seg[:, 1] - pos[1]) < span)
            first = len(seg) - np.argmin(inside[::-1]) if not inside.all() else 0
            seg = seg[first:]
            trail.set_data_3d(seg[:, 0], seg[:, 1], seg[:, 2])
            cur_h.set_xdata([t, t])
            cur_t.set_xdata([t, t])

            si = np.searchsorted(state_times, t, side="right") - 1
            state = state_names[si] if si >= 0 else "IDLE"
            title.set_text(f"{labels.get(state, state)}    t = {t:4.1f} s    "
                           f"true height {pos[2]:.2f} m")
            if 0 <= t - (t_takeoff - t0) < 4:
                cmd.set_text("$ ros2 service call /baro_hover/takeoff std_srvs/srv/Trigger")
            elif 0 <= t - (t_land - t0) < 4:
                cmd.set_text("$ ros2 service call /baro_hover/land std_srvs/srv/Trigger")
            else:
                cmd.set_text("")
            writer.grab_frame()
            if k % 150 == 0:
                print(f"frame {k}/{len(frames)}", flush=True)
    print(f"wrote {path}")


if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "docker/sitl/out")
