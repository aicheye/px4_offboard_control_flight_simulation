#!/usr/bin/env python3
"""
Fly position_hover once in Gazebo and check the flight against the true pose.

Calls /position_hover/takeoff, holds HOVER for --hover seconds, calls
/position_hover/land and waits until the node is back in IDLE. Records the
true pose from gz_ground_truth (/gazebo/<model>/ground_truth_pose, world frame
with z up) and the node state to a CSV file. Exits 0 when every check passes.
"""

import argparse
import csv
import math
import statistics
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class Recorder(Node):
    def __init__(self, truth_topic):
        super().__init__("position_hover_check")
        self.state = None
        self.pose = None
        self.rows = []
        self.t0 = time.monotonic()
        self.create_subscription(String, "/position_hover/state", self.on_state, 10)
        self.create_subscription(PoseStamped, truth_topic, self.on_pose, 10)
        self.takeoff = self.create_client(Trigger, "/position_hover/takeoff")
        self.land = self.create_client(Trigger, "/position_hover/land")
        self.create_timer(0.05, self.record)

    def on_state(self, msg):
        self.state = msg.data

    def on_pose(self, msg):
        self.pose = msg.pose.position

    def record(self):
        if self.pose is not None:
            p = self.pose
            self.rows.append((time.monotonic() - self.t0, self.state, p.x, p.y, p.z))

    def call(self, client, timeout=5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return False, "service not available"
        future = client.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        r = future.result()
        return (r.success, r.message) if r else (False, "no response")

    def spin_until(self, condition, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return True
        return False


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hover", type=float, default=20.0, help="s to hold HOVER")
    ap.add_argument("--target", type=float, default=1.0, help="m above the start")
    ap.add_argument("--model", default="x500_0")
    ap.add_argument("--csv", help="write the recording here")
    args = ap.parse_args()

    rclpy.init()
    node = Recorder(f"/gazebo/{args.model}/ground_truth_pose")
    checks = []

    def check(name, ok, detail):
        checks.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}")

    node.spin_until(lambda: node.pose is not None and node.state == "IDLE", 30.0)
    if node.pose is None:
        print("FAIL  no true pose from gz_ground_truth")
        return 1
    start = node.pose
    x0, y0, z0 = start.x, start.y, start.z

    ok, msg = node.call(node.takeoff)
    check("takeoff accepted", ok, msg)
    if not ok:
        return 1
    reached = node.spin_until(lambda: node.state == "HOVER", 20.0)
    check("hover reached", reached, node.state)
    t_hover = time.monotonic() - node.t0
    node.spin_until(lambda: False, args.hover)
    t_land = time.monotonic() - node.t0
    ok, msg = node.call(node.land)
    check("land accepted", ok, msg)
    # The node reports IDLE once PX4 has disarmed after the touchdown.
    landed = node.spin_until(lambda: node.state == "IDLE", 30.0)
    check("landed and disarmed", landed, node.state)

    hold = [r for r in node.rows if t_hover <= r[0] <= t_land]
    if hold:
        horiz = [math.hypot(r[2] - x0, r[3] - y0) for r in hold]
        height = [r[4] - z0 for r in hold]
        h_mean, h_std = statistics.fmean(height), statistics.pstdev(height)
        check("height", abs(h_mean - args.target) < 0.1,
              f"{h_mean:.3f} m +- {h_std:.3f} m (target {args.target} m)")
        check("horizontal hold", max(horiz) < 0.15,
              f"rms {math.sqrt(statistics.fmean([d * d for d in horiz])):.3f} m, "
              f"max {max(horiz):.3f} m from the takeoff point over {args.hover:.0f} s")
    end = node.rows[-1]
    check("touchdown point", math.hypot(end[2] - x0, end[3] - y0) < 0.2,
          f"{math.hypot(end[2] - x0, end[3] - y0):.3f} m from the takeoff point, "
          f"height {end[4] - z0:+.3f} m")

    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "state", "x", "y", "z"])
            w.writerows(node.rows)
    print("ALL PASS" if all(checks) else "SOME CHECKS FAILED")
    return 0 if all(checks) else 1


if __name__ == "__main__":
    sys.exit(main())
