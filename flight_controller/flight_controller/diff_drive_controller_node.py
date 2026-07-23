#!/usr/bin/env python3

import math

from rclpy.lifecycle import LifecycleNode
from rclpy.lifecycle import TransitionCallbackReturn
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool
from std_msgs.msg import String
from std_srvs.srv import Trigger

import rclpy


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class DiffDriveControllerNode(LifecycleNode):
    """
    Lifecycle-managed differential-drive circular-trajectory controller.

    Stands by (unconfigured) after launch. on_configure only requires a fresh
    ground-truth pose - it can succeed as soon as the simulator is up, while
    the vehicle is still on the ground and long before the flight manager has
    armed or taken off. This lets params/publishers/pose feed be validated
    with zero flight risk. on_activate is the transition that actually
    matters physically, so it additionally requires the flight manager to
    report ready_for_control (HOLD); if either check fails, it logs a warning
    and returns FAILURE, which the lifecycle framework uses to fall back
    automatically. Only once activated does it compute and publish
    world-frame velocity commands on /controller/cmd_vel; the PX4 flight
    manager owns everything about how those get to the vehicle.
    """

    def __init__(self):
        super().__init__("diff_drive_controller_node")

        self.declare_parameter("ground_truth_topic", "/gazebo/x500_0/ground_truth_pose")

        self.declare_parameter("v_star", 0.8)
        self.declare_parameter("k_parallel", 0.8)
        self.declare_parameter("k_perp", 1.5)
        self.declare_parameter("k_o", 2.0)

        self.declare_parameter("circle_radius", 3.0)
        self.declare_parameter("circle_revolutions", 2.0)
        self.declare_parameter("turn_direction", 1.0)

        self.declare_parameter("target_altitude", 2.0)
        self.declare_parameter("altitude_gain", 1.0)

        self.declare_parameter("path_publish_period", 0.1)

        self.ground_truth_topic = self.get_parameter("ground_truth_topic").value

        self.v_star = float(self.get_parameter("v_star").value)
        self.k_parallel = float(self.get_parameter("k_parallel").value)
        self.k_perp = float(self.get_parameter("k_perp").value)
        self.k_o = float(self.get_parameter("k_o").value)

        self.circle_radius = float(self.get_parameter("circle_radius").value)
        self.circle_revolutions = float(self.get_parameter("circle_revolutions").value)
        turn_direction_raw = float(self.get_parameter("turn_direction").value)
        self.turn_direction = 1.0 if turn_direction_raw >= 0.0 else -1.0

        self.target_altitude = float(self.get_parameter("target_altitude").value)
        self.altitude_gain = float(self.get_parameter("altitude_gain").value)

        self.path_publish_period = float(
            self.get_parameter("path_publish_period").value
        )

        # Plain (non-lifecycle) subscriptions: these stay live from startup so
        # on_configure has fresh data to check, regardless of lifecycle state.
        self.current_pose = None
        self.last_pose_time = -math.inf
        self.pose_sub = self.create_subscription(
            PoseStamped,
            self.ground_truth_topic,
            self.pose_callback,
            qos_profile_sensor_data,
        )

        self.flight_manager_ready = False
        self.ready_sub = self.create_subscription(
            Bool,
            "/flight_manager/ready_for_control",
            self.ready_callback,
            10,
        )

        self.flight_manager_state = "UNKNOWN"
        self.state_sub = self.create_subscription(
            String,
            "/flight_manager/state",
            self.flight_manager_state_callback,
            10,
        )

        self.request_land_client = self.create_client(
            Trigger, "/flight_manager/request_land"
        )

        # Created in on_configure, destroyed in on_cleanup.
        self.cmd_vel_pub = None
        self.actual_path_pub = None
        self.reference_path_pub = None

        # Created in on_activate, destroyed in on_deactivate.
        self.control_timer = None

        self.reference_start_time = None
        self.reference_start_xy = None
        self.reference_start_q = None

        self.actual_path = Path()
        self.reference_path = Path()
        self.last_path_publish_time = -math.inf

        self.get_logger().info("Differential-drive controller node created (unconfigured).")

    # ----------------------------------------------------------------------
    # Always-on subscriptions
    # ----------------------------------------------------------------------

    def pose_callback(self, msg: PoseStamped):
        self.current_pose = msg
        self.last_pose_time = self.now_sec()

    def ready_callback(self, msg: Bool):
        self.flight_manager_ready = msg.data

    def flight_manager_state_callback(self, msg: String):
        self.flight_manager_state = msg.data

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def pose_is_fresh(self, timeout: float = 0.5) -> bool:
        return (self.now_sec() - self.last_pose_time) <= timeout

    # ----------------------------------------------------------------------
    # Lifecycle callbacks
    # ----------------------------------------------------------------------

    def on_configure(self, state):
        if not self.pose_is_fresh():
            self.get_logger().warn(
                "Cannot configure: no recent ground-truth pose received on "
                f"'{self.ground_truth_topic}'. Falling back to unconfigured."
            )
            return TransitionCallbackReturn.FAILURE

        self.cmd_vel_pub = self.create_lifecycle_publisher(
            TwistStamped, "/controller/cmd_vel", 10
        )
        self.actual_path_pub = self.create_lifecycle_publisher(
            Path, "/actual_path", 10
        )
        self.reference_path_pub = self.create_lifecycle_publisher(
            Path, "/reference_path", 10
        )

        self.get_logger().info("Configured successfully; ready to activate.")
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state):
        self.destroy_lifecycle_publisher(self.cmd_vel_pub)
        self.destroy_lifecycle_publisher(self.actual_path_pub)
        self.destroy_lifecycle_publisher(self.reference_path_pub)
        self.cmd_vel_pub = None
        self.actual_path_pub = None
        self.reference_path_pub = None

        self.get_logger().info("Cleaned up.")
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        if not self.flight_manager_ready:
            self.get_logger().error(
                "Cannot activate: flight manager is not ready_for_control "
                f"(current state: {self.flight_manager_state}). Staying inactive."
            )
            return TransitionCallbackReturn.FAILURE

        if not self.pose_is_fresh():
            self.get_logger().error(
                "Cannot activate: no recent ground-truth pose. Staying inactive."
            )
            return TransitionCallbackReturn.FAILURE

        px, py, qx, qy, _ = self._current_planar_state()
        self.reference_start_xy = (px, py)
        self.reference_start_q = (qx, qy)
        self.reference_start_time = self.now_sec()

        self.actual_path = Path()
        self.reference_path = Path()
        self.last_path_publish_time = -math.inf

        self.control_timer = self.create_timer(0.02, self._control_tick)  # 50 Hz

        self.get_logger().info(
            "Controller active - tracking circular reference: "
            f"p0=({px:.2f}, {py:.2f}), radius={self.circle_radius:.2f} m, "
            f"revolutions={self.circle_revolutions:.2f}"
        )
        # Base-class on_activate() activates the lifecycle-managed publishers
        # (cmd_vel/actual_path/reference_path) - without this call their
        # publish() stays a silent no-op forever.
        return super().on_activate(state)

    def on_deactivate(self, state):
        if self.control_timer is not None:
            self.destroy_timer(self.control_timer)
            self.control_timer = None

        self.get_logger().info(
            "Controller deactivated - flight manager will fall back to hover."
        )
        return super().on_deactivate(state)

    def on_shutdown(self, state):
        if self.control_timer is not None:
            self.destroy_timer(self.control_timer)
            self.control_timer = None

        self.get_logger().info("Shutting down.")
        return TransitionCallbackReturn.SUCCESS

    def on_error(self, state):
        self.get_logger().error(f"Lifecycle error in state '{state.label}'.")
        if self.control_timer is not None:
            self.destroy_timer(self.control_timer)
            self.control_timer = None
        return TransitionCallbackReturn.SUCCESS

    # ----------------------------------------------------------------------
    # Current planar state
    # ----------------------------------------------------------------------

    def _current_planar_state(self):
        pose = self.current_pose.pose

        x = float(pose.position.x)
        y = float(pose.position.y)

        yaw = quat_to_yaw(
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )

        return x, y, math.cos(yaw), math.sin(yaw), yaw

    # ----------------------------------------------------------------------
    # Circular reference trajectory (unchanged math from diff_drive_offboard)
    # ----------------------------------------------------------------------

    def reference_trajectory(self, t: float):
        x0, y0 = self.reference_start_xy
        q0x, q0y = self.reference_start_q

        R = max(0.1, self.circle_radius)
        sigma = self.turn_direction

        alpha = self.v_star * t / R

        ca = math.cos(alpha)
        sa = math.sin(alpha)

        sq0x = -q0y
        sq0y = q0x

        q_star_x = ca * q0x + sigma * sa * sq0x
        q_star_y = ca * q0y + sigma * sa * sq0y

        p_star_x = x0 + R * sa * q0x + sigma * R * (1.0 - ca) * sq0x
        p_star_y = y0 + R * sa * q0y + sigma * R * (1.0 - ca) * sq0y

        kappa = sigma / R

        return (p_star_x, p_star_y), (q_star_x, q_star_y), kappa, alpha

    def trajectory_tracking_controller(self, p, q, p_star, q_star, kappa):
        px, py = p
        qx, qy = q
        p_star_x, p_star_y = p_star
        q_star_x, q_star_y = q_star

        q_norm = math.sqrt(qx * qx + qy * qy)
        qx /= q_norm
        qy /= q_norm

        q_star_norm = math.sqrt(q_star_x * q_star_x + q_star_y * q_star_y)
        q_star_x /= q_star_norm
        q_star_y /= q_star_norm

        p_tilde_x = p_star_x - px
        p_tilde_y = p_star_y - py

        sq_x = -qy
        sq_y = qx

        e_parallel = qx * p_tilde_x + qy * p_tilde_y
        e_perp = sq_x * p_tilde_x + sq_y * p_tilde_y

        eta = qx * q_star_x + qy * q_star_y
        epsilon = sq_x * q_star_x + sq_y * q_star_y

        omega_star = self.v_star * kappa

        v = self.v_star * eta + self.k_parallel * e_parallel
        omega = omega_star + self.k_perp * self.v_star * e_perp + self.k_o * epsilon

        errors = {
            "e_parallel": e_parallel,
            "e_perp": e_perp,
            "eta": eta,
            "epsilon": epsilon,
        }
        return v, omega, errors

    # ----------------------------------------------------------------------
    # Main control tick (only runs while ACTIVE - timer only exists then)
    # ----------------------------------------------------------------------

    def _control_tick(self):
        try:
            self._control_tick_impl()
        except Exception as exc:
            self.get_logger().error(f"Controller error: {exc}")
            self.trigger_deactivate()

    def _control_tick_impl(self):
        if not self.pose_is_fresh():
            self.get_logger().error(
                "Ground-truth pose went stale while active. Deactivating."
            )
            self.trigger_deactivate()
            return

        if self.flight_manager_state != "HOLD":
            self.get_logger().error(
                "Flight manager left HOLD "
                f"(now '{self.flight_manager_state}') while active. Deactivating."
            )
            self.trigger_deactivate()
            return

        px, py, qx, qy, _ = self._current_planar_state()
        p = (px, py)
        q = (qx, qy)

        t = self.now_sec() - self.reference_start_time
        target_alpha = self.circle_revolutions * 2.0 * math.pi

        p_star, q_star, kappa, alpha = self.reference_trajectory(t)

        publish_paths_now = (
            self.now_sec() - self.last_path_publish_time >= self.path_publish_period
        )
        if publish_paths_now:
            self._publish_paths(p, p_star, q_star)
            self.last_path_publish_time = self.now_sec()

        if alpha >= target_alpha:
            self.get_logger().info(
                f"Completed {self.circle_revolutions:.2f} circle revolutions. "
                "Requesting land."
            )
            self._request_land()
            self.trigger_deactivate()
            return

        v, omega, errors = self.trajectory_tracking_controller(
            p=p, q=q, p_star=p_star, q_star=q_star, kappa=kappa
        )

        vx_world = v * qx
        vy_world = v * qy

        z = self.current_pose.pose.position.z
        vz_world = self.altitude_gain * (self.target_altitude - z)

        cmd = TwistStamped()
        cmd.header = self.current_pose.header
        cmd.twist.linear.x = vx_world
        cmd.twist.linear.y = vy_world
        cmd.twist.linear.z = vz_world
        cmd.twist.angular.z = omega
        self.cmd_vel_pub.publish(cmd)

        revolutions_done = alpha / (2.0 * math.pi)
        self.get_logger().info(
            "control "
            f"t={t:.1f} s, rev={revolutions_done:.2f}/{self.circle_revolutions:.2f}, "
            f"p=({px:.2f}, {py:.2f}), p*=({p_star[0]:.2f}, {p_star[1]:.2f}), "
            f"e_parallel={errors['e_parallel']:.2f}, e_perp={errors['e_perp']:.2f}, "
            f"v={v:.2f}, omega={omega:.2f}",
            throttle_duration_sec=0.5,
        )

    def _publish_paths(self, p, p_star, q_star):
        actual_pose = PoseStamped()
        actual_pose.header = self.current_pose.header
        actual_pose.pose = self.current_pose.pose
        self.actual_path.header = actual_pose.header
        self.actual_path.poses.append(actual_pose)
        self.actual_path_pub.publish(self.actual_path)

        ref_pose = PoseStamped()
        ref_pose.header = self.current_pose.header
        ref_pose.pose.position.x = p_star[0]
        ref_pose.pose.position.y = p_star[1]
        ref_pose.pose.position.z = self.target_altitude

        ref_yaw = math.atan2(q_star[1], q_star[0])
        qx, qy, qz, qw = yaw_to_quat(ref_yaw)
        ref_pose.pose.orientation.x = qx
        ref_pose.pose.orientation.y = qy
        ref_pose.pose.orientation.z = qz
        ref_pose.pose.orientation.w = qw

        self.reference_path.header = ref_pose.header
        self.reference_path.poses.append(ref_pose)
        self.reference_path_pub.publish(self.reference_path)

    def _request_land(self):
        if not self.request_land_client.service_is_ready():
            self.get_logger().warn(
                "/flight_manager/request_land service not available; "
                "flight manager may not land automatically."
            )
            return
        self.request_land_client.call_async(Trigger.Request())


def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveControllerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("Keyboard interrupt received.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
