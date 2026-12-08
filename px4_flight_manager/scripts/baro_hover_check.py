#!/usr/bin/env python3
"""
Fly baro_hover once in SITL and check the flight.

Calls /baro_hover/takeoff, holds HOVER for --hover seconds, calls
/baro_hover/land and waits until PX4 reports disarmed. Records the EKF
height, the thrust and the node state to a CSV file. With --truth, a file of
"<unix time> <true z NED>" lines, it adds the true height to the CSV and
checks the hover against it. Exits 0 when every check passes.
"""

import argparse
import bisect
import csv
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import Trigger
from px4_msgs.msg import VehicleAttitudeSetpoint
from px4_msgs.msg import VehicleLocalPosition
from px4_msgs.msg import VehicleStatus


class Recorder(Node):
    def __init__(self, status_topic):
        super().__init__("baro_hover_check")
        self.state = None
        self.status = None
        self.lpos = None
        self.thrust = 0.0
        self.rows = []
        self.t0 = time.monotonic()
        self.create_subscription(String, "/baro_hover/state", self.on_state, 10)
        self.create_subscription(VehicleStatus, status_topic, self.on_status,
                                 qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position",
                                 self.on_lpos, qos_profile_sensor_data)
        self.create_subscription(VehicleAttitudeSetpoint, "/fmu/in/vehicle_attitude_setpoint",
                                 self.on_sp, 10)
        self.takeoff = self.create_client(Trigger, "/baro_hover/takeoff")
        self.land = self.create_client(Trigger, "/baro_hover/land")
        self.create_timer(0.1, self.record)

    def on_state(self, msg):
        self.state = msg.data

    def on_status(self, msg):
        self.status = msg

    def on_lpos(self, msg):
        self.lpos = msg

    def on_sp(self, msg):
        self.thrust = -msg.thrust_body[2]

    def armed(self):
        return self.status is not None and self.status.arming_state == 2

    def record(self):
        if self.lpos is None:
            return
        self.rows.append({
            "t": round(time.monotonic() - self.t0, 2),
            "wall": round(time.time(), 3),
            "state": self.state,
            "armed": int(self.armed()),
            "nav_state": self.status.nav_state if self.status else -1,
            "z_ned": round(self.lpos.z, 3),
            "vz_ned": round(self.lpos.vz, 3),
            "xy_valid": int(self.lpos.xy_valid),
            "x": round(self.lpos.x, 3),
            "y": round(self.lpos.y, 3),
            "thrust": round(self.thrust, 3),
        })


def stats(xs, name):
    if not xs:
        print(f"{name}: no samples")
        return None
    mean = sum(xs) / len(xs)
    std = math.sqrt(sum((x - mean) ** 2 for x in xs) / len(xs))
    print(f"{name}: mean {mean:.3f} m, std {std:.3f} m, "
          f"min {min(xs):.3f}, max {max(xs):.3f}")
    return mean, std


def add_truth(rows, path):
    """Add the true height, nearest in wall time, above the true ground."""
    samples = []
    with open(path) as f:
        for line in f:
            parts = line.split()
            if len(parts) == 2:
                try:
                    samples.append((float(parts[0]), float(parts[1])))
                except ValueError:
                    pass
    if not samples:
        return
    times = [s[0] for s in samples]
    z_ground = samples[0][1]
    for r in rows:
        i = bisect.bisect_left(times, r["wall"])
        best = min((j for j in (i - 1, i) if 0 <= j < len(samples)),
                   key=lambda j: abs(times[j] - r["wall"]))
        r["true_h"] = (round(-(samples[best][1] - z_ground), 3)
                       if abs(times[best] - r["wall"]) < 0.5 else None)


def spin_until(node, cond, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        if cond():
            return True
    return False


def call(node, client, name):
    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError(f"{name} service not available")
    fut = client.call_async(Trigger.Request())
    spin_until(node, fut.done, 5.0)
    res = fut.result()
    print(f"{name}: success={res.success} '{res.message}'")
    return res.success


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hover", type=float, default=10.0)
    ap.add_argument("--target", type=float, default=1.0)
    ap.add_argument("--csv", default="baro_hover_flight.csv")
    ap.add_argument("--status-topic", default="/fmu/out/vehicle_status")
    ap.add_argument("--truth", help="file of '<unix time> <true z NED>' lines")
    args = ap.parse_args()

    rclpy.init()
    node = Recorder(args.status_topic)
    failures = []

    def check(ok, what):
        print(("PASS " if ok else "FAIL ") + what)
        if not ok:
            failures.append(what)

    spin_until(node, lambda: node.lpos is not None and node.state == "IDLE", 30.0)
    check(node.lpos is not None and not node.lpos.xy_valid,
          "PX4 has no horizontal position estimate (xy_valid false)")
    check(node.lpos is not None and node.lpos.z_valid, "PX4 has a valid height (z_valid)")
    z_ground = node.lpos.z if node.lpos else 0.0

    # The node refuses takeoff until it has heard vehicle_status (about 2 Hz).
    accepted = False
    for _ in range(10):
        accepted = call(node, node.takeoff, "takeoff")
        if accepted:
            break
        spin_until(node, lambda: False, 1.0)
    check(accepted, "takeoff accepted")
    check(spin_until(node, lambda: node.state == "HOVER", 30.0), "reached HOVER")
    t_hover = time.monotonic() - node.t0
    spin_until(node, lambda: False, args.hover)
    t_land = time.monotonic() - node.t0

    check(call(node, node.land, "land"), "land accepted")
    check(spin_until(node, lambda: node.state == "IDLE" and not node.armed(), 40.0),
          "landed and disarmed")
    spin_until(node, lambda: False, 1.0)

    # The node takes its height reference when PX4 reports armed.
    z_ground = next((r["z_ned"] for r in node.rows if r["armed"]), z_ground)
    for r in node.rows:
        r["est_h"] = round(-(r["z_ned"] - z_ground), 3)
    if args.truth:
        add_truth(node.rows, args.truth)

    # Overshoot: highest point from takeoff until 5 s into the hover.
    climb = [r for r in node.rows if r["state"] in ("CLIMB", "HOVER") and r["t"] <= t_hover + 5.0]
    if climb:
        peak = max(r["est_h"] for r in climb)
        true_peaks = [r["true_h"] for r in climb if r.get("true_h") is not None]
        print(f"peak estimated height {peak:.3f} m" + (
            f", peak true height {max(true_peaks):.3f} m" if true_peaks else ""))
        check(peak - args.target < 0.3, "estimated overshoot under 0.3 m")

    # Hover statistics over the last 10 s of the hover, after the climb settled.
    hover = [r for r in node.rows if t_land - 10.0 <= r["t"] <= t_land]
    thr = sum(r["thrust"] for r in hover) / max(len(hover), 1)
    print(f"mean hover thrust {thr:.3f}")
    est = stats([r["est_h"] for r in hover], "estimated height")
    check(est is not None and abs(est[0] - args.target) < 0.15,
          f"mean estimated height within 0.15 m of {args.target}")
    check(est is not None and est[1] < 0.10, "estimated height std under 0.10 m")
    if args.truth:
        tru = stats([r["true_h"] for r in hover if r.get("true_h") is not None],
                    "true height")
        check(tru is not None and abs(tru[0] - args.target) < 0.3,
              f"mean true height within 0.3 m of {args.target}")
        check(tru is not None and tru[1] < 0.15, "true height std under 0.15 m")
    print(f"HOVER reached at t={t_hover:.1f} s, land called at t={t_land:.1f} s")

    with open(args.csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(node.rows[0].keys()))
        w.writeheader()
        w.writerows(node.rows)
    print(f"wrote {len(node.rows)} rows to {args.csv}")

    node.destroy_node()
    rclpy.shutdown()
    print("ALL PASS" if not failures else f"{len(failures)} FAILED")
    sys.exit(1 if failures else 0)


if __name__ == "__main__":
    main()
