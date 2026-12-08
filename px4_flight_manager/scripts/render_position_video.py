r"""
Render a video of one position_hover flight in Gazebo.

Reads PX4's log of the flight (distrobox/out/position_flight.ulg): the
simulator's true pose, PX4's position estimate from the simulated motion
capture, and the vehicle status for the takeoff and landing times. Draws the
vehicle at its true pose in 3D beside the height, the horizontal distance from
the takeoff point and a top view of the path.

    uv run --no-project --with pyulog --with matplotlib \
        python px4_flight_manager/scripts/render_position_video.py \
        distrobox/out/position_flight.ulg docs/position_hover.mp4
"""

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
NAV_AUTO_LAND = 18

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


def main(ulg, out_path):
    ulog = ULog(str(ulg), ["vehicle_local_position_groundtruth", "vehicle_attitude_groundtruth",
                           "vehicle_local_position", "vehicle_status"])
    gt_pos = topic(ulog, "vehicle_local_position_groundtruth")
    gt_att = topic(ulog, "vehicle_attitude_groundtruth")
    est = topic(ulog, "vehicle_local_position")
    status = topic(ulog, "vehicle_status")

    ts = status["timestamp"] * 1e-6
    armed = status["arming_state"] == 2
    t_arm = ts[np.argmax(armed)]
    t_disarm = ts[len(armed) - np.argmax(armed[::-1])] if not armed[-1] else ts[-1]
    landing = (status["nav_state"] == NAV_AUTO_LAND) & armed
    t_land = ts[np.argmax(landing)]
    t0, t1 = t_arm - 2.0, t_disarm + 2.0

    tg = gt_pos["timestamp"] * 1e-6 - t0
    p_ned = np.stack([gt_pos["x"], gt_pos["y"], gt_pos["z"]], axis=1)
    p_ned -= p_ned[np.searchsorted(tg, 0.0)]
    p_enu = p_ned @ NED_TO_ENU.T
    ta = gt_att["timestamp"] * 1e-6 - t0
    quats = np.stack([gt_att[f"q[{i}]"] for i in range(4)], axis=1)
    te = est["timestamp"] * 1e-6 - t0
    ze = est["z"]
    h_est = -(ze - np.interp(0.0, te, ze))
    horiz = np.hypot(p_enu[:, 0], p_enu[:, 1])

    duration = t1 - t0
    frames = np.arange(0.0, duration, 1.0 / FPS)

    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    fig.patch.set_facecolor("white")
    ax3 = fig.add_axes([0.0, 0.05, 0.52, 0.82], projection="3d")
    axh = fig.add_axes([0.57, 0.52, 0.25, 0.34])
    axd = fig.add_axes([0.57, 0.09, 0.25, 0.30])
    axp = fig.add_axes([0.84, 0.30, 0.15, 0.40])
    title = fig.text(0.02, 0.95, "", fontsize=15, weight="bold")
    cmd = fig.text(0.02, 0.90, "", fontsize=13, family="monospace", color="#1f5fbf")
    fig.text(0.98, 0.01, "PX4 v1.15.4 SITL, Gazebo x500, no GPS: simulated motion capture",
             fontsize=10, ha="right", color="0.35")

    span = 0.8
    ax3.set_xlim(-span, span)
    ax3.set_ylim(-span, span)
    ax3.set_zlim(0, 1.6)
    ax3.set_box_aspect((1, 1, 1))
    ax3.set_xlabel("east (m)")
    ax3.set_ylabel("north (m)")
    ax3.set_zlabel("height (m)")
    ax3.view_init(elev=14, azim=-60)
    for g in np.arange(-span, span + 1e-9, 0.25):
        ax3.plot([g, g], [-span, span], [0, 0], color="0.8", lw=0.6)
        ax3.plot([-span, span], [g, g], [0, 0], color="0.8", lw=0.6)
    ax3.plot([0], [0], [0], "x", color="tab:green", ms=10, mew=2)
    ax3.plot([0, 0], [0, 0], [0, TARGET], color="tab:green", lw=0.8, ls=":")
    arms = [ax3.plot([], [], [], lw=3, color=c)[0] for c in ("tab:red", "tab:red", "0.2", "0.2")]
    rotors = [ax3.plot([], [], [], lw=1.5, color="tab:blue")[0] for _ in range(4)]
    shadow = ax3.plot([], [], [], "o", color="0.6", ms=10, alpha=0.5)[0]
    trail = ax3.plot([], [], [], lw=1, color="tab:orange", alpha=0.8)[0]

    rotor_body = np.array([[ARM, ARM, 0], [ARM, -ARM, 0], [-ARM, -ARM, 0], [-ARM, ARM, 0]])
    circle = np.linspace(0, 2 * np.pi, 24)
    ring_body = np.stack([np.cos(circle), np.sin(circle), np.zeros_like(circle)], 1) * ROTOR_R

    l_true = axh.plot([], [], color="tab:orange", lw=1.6, label="true height")[0]
    l_est = axh.plot([], [], color="tab:blue", lw=1.2, ls="--", label="PX4 estimate")[0]
    axh.axhline(TARGET, color="tab:green", lw=0.8, ls=":", label="target 1.0 m")
    axh.set_xlim(0, duration)
    axh.set_ylim(-0.2, 1.4)
    axh.set_ylabel("height (m)")
    axh.legend(loc="lower center", fontsize=8)
    axh.grid(alpha=0.3)

    l_d = axd.plot([], [], color="tab:orange", lw=1.4, label="true distance")[0]
    axd.set_xlim(0, duration)
    axd.set_ylim(0, max(0.2, horiz.max() * 1.2))
    axd.set_xlabel("time (s)")
    axd.set_ylabel("from takeoff point (m)")
    axd.legend(loc="upper right", fontsize=8)
    axd.grid(alpha=0.3)

    ext = 0.25
    axp.set_xlim(-ext, ext)
    axp.set_ylim(-ext, ext)
    axp.set_aspect("equal")
    axp.set_title("top view, true path", fontsize=9)
    axp.set_xlabel("east (m)", fontsize=8)
    axp.set_ylabel("north (m)", fontsize=8)
    axp.tick_params(labelsize=7)
    axp.grid(alpha=0.3)
    axp.plot([0], [0], "x", color="tab:green", ms=8, mew=2)
    l_path = axp.plot([], [], color="tab:orange", lw=1.2)[0]
    p_dot = axp.plot([], [], "o", color="tab:red", ms=5)[0]
    for ax in (axh, axd):
        for t_ev, label in ((t_arm - t0, "takeoff"), (t_land - t0, "land")):
            ax.axvline(t_ev, color="0.5", lw=0.8)
            if ax is axh:
                ax.text(t_ev + 0.3, 1.25, label, fontsize=8, color="0.4")
    cur_h = axh.axvline(0, color="k", lw=1)
    cur_d = axd.axvline(0, color="k", lw=1)

    writer = FFMpegWriter(fps=FPS, bitrate=4000)
    with writer.saving(fig, str(out_path), dpi=100):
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
            seg = p_enu[max(0, i - 600):i + 1]
            trail.set_data_3d(seg[:, 0], seg[:, 1], seg[:, 2])
            l_true.set_data(tg[:i + 1], p_enu[:i + 1, 2])
            ke = np.searchsorted(te, t)
            l_est.set_data(te[:ke], h_est[:ke])
            l_d.set_data(tg[:i + 1], horiz[:i + 1])
            l_path.set_data(p_enu[:i + 1, 0], p_enu[:i + 1, 1])
            p_dot.set_data([pos[0]], [pos[1]])
            cur_h.set_xdata([t, t])
            cur_d.set_xdata([t, t])

            ta_abs = t + t0
            if ta_abs < t_arm:
                state = "On the ground, disarmed"
            elif ta_abs < t_land:
                state = "Offboard: climb and hold position"
            elif ta_abs < t_disarm:
                state = "PX4 Land mode"
            else:
                state = "Landed, disarmed"
            title.set_text(f"{state}    t = {t:4.1f} s    height {pos[2]:.2f} m    "
                           f"{horiz[i] * 100:.0f} cm from start")
            if -1.5 <= ta_abs - t_arm < 3:
                cmd.set_text("$ ros2 service call /position_hover/takeoff std_srvs/srv/Trigger")
            elif 0 <= ta_abs - t_land < 3:
                cmd.set_text("$ ros2 service call /position_hover/land std_srvs/srv/Trigger")
            else:
                cmd.set_text("")
            writer.grab_frame()
            if k % 300 == 0:
                print(f"frame {k}/{len(frames)}", flush=True)
    print(f"wrote {out_path}")


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
