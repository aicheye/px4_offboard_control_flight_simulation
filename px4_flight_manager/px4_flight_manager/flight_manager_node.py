#!/usr/bin/env python3

import math
from enum import Enum, auto
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool
from std_msgs.msg import String
from std_srvs.srv import Trigger
from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import TrajectorySetpoint
from px4_msgs.msg import VehicleCommand
from px4_msgs.msg import VehicleStatus
from px4_msgs.msg import VehicleLandDetected


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.atan2(siny_cosp, cosy_cosp)


class FlightState(Enum):
    WAIT_FOR_DATA = auto()
    PRESTREAM = auto()
    SET_OFFBOARD = auto()
    ARM = auto()
    TAKEOFF = auto()
    HOLD = auto()
    LAND = auto()
    DISARM = auto()
    DONE = auto()
    ERROR = auto()


class PX4FlightManagerNode(Node):
    """
    Own all PX4/FMU interfacing for the offboard flight stack.

    This covers arming, Offboard-mode entry, takeoff/land
    sequencing, the Offboard heartbeat stream, and the Gazebo-world -> PX4-NED
    velocity conversion (including the calibrated axis mapping and
    yaw_rate_sign quirk measured via velocity_calibration).

    Any controller can command this node by publishing world-frame
    geometry_msgs/TwistStamped on /controller/cmd_vel while this node is in
    HOLD. If no fresh command has been received (cmd_timeout), the manager
    falls back to a safe hover on its own - it never depends on a controller
    being active. Landing can be requested by the /flight_manager/request_land
    service, or triggered independently by the manager itself (pose loss,
    arming failure, etc).
    """

    VEHICLE_CMD_DO_SET_MODE = 176
    VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
    VEHICLE_CMD_NAV_LAND = 21

    PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6

    ARMING_STATE_DISARMED = 1
    ARMING_STATE_ARMED = 2

    def __init__(self):
        super().__init__("px4_flight_manager_node")

        # ------------------------------------------------------------------
        # Topic parameters
        # ------------------------------------------------------------------
        self.declare_parameter(
            "ground_truth_topic",
            "/gazebo/x500_0/ground_truth_pose",
        )
        self.declare_parameter(
            "vehicle_status_topic",
            "/fmu/out/vehicle_status_v4",
        )
        self.declare_parameter(
            "land_detected_topic",
            "/fmu/out/vehicle_land_detected",
        )

        # ------------------------------------------------------------------
        # Flight parameters
        # ------------------------------------------------------------------
        self.declare_parameter("takeoff_altitude", 2.0)       # Gazebo z-up, meters
        self.declare_parameter("takeoff_speed", 0.7)          # m/s upward
        self.declare_parameter("prestream_duration", 1.5)     # seconds
        self.declare_parameter("hover_altitude_gain", 1.0)

        # ------------------------------------------------------------------
        # Command limits (final safety clamps, regardless of controller)
        # ------------------------------------------------------------------
        self.declare_parameter("max_horizontal_speed", 2.0)
        self.declare_parameter("max_vertical_speed", 1.0)
        self.declare_parameter("max_yaw_rate", 1.5)

        # Measured via velocity_calibration (flight_sim.md section 28).
        self.declare_parameter("yaw_rate_sign", -1.0)

        # ------------------------------------------------------------------
        # Safety timeouts
        # ------------------------------------------------------------------
        self.declare_parameter("pose_timeout", 0.5)
        self.declare_parameter("cmd_timeout", 0.5)

        # ------------------------------------------------------------------
        # Read parameters
        # ------------------------------------------------------------------
        self.ground_truth_topic = self.get_parameter("ground_truth_topic").value
        self.vehicle_status_topic = self.get_parameter("vehicle_status_topic").value
        self.land_detected_topic = self.get_parameter("land_detected_topic").value

        self.takeoff_altitude = float(self.get_parameter("takeoff_altitude").value)
        self.takeoff_speed = float(self.get_parameter("takeoff_speed").value)
        self.prestream_duration = float(self.get_parameter("prestream_duration").value)
        self.hover_altitude_gain = float(
            self.get_parameter("hover_altitude_gain").value
        )

        self.max_horizontal_speed = float(
            self.get_parameter("max_horizontal_speed").value
        )
        self.max_vertical_speed = float(
            self.get_parameter("max_vertical_speed").value
        )
        self.max_yaw_rate = float(self.get_parameter("max_yaw_rate").value)
        self.yaw_rate_sign = float(self.get_parameter("yaw_rate_sign").value)

        self.pose_timeout = float(self.get_parameter("pose_timeout").value)
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)

        # ------------------------------------------------------------------
        # PX4 publishers
        # ------------------------------------------------------------------
        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            "/fmu/in/offboard_control_mode",
            10,
        )
        self.trajectory_pub = self.create_publisher(
            TrajectorySetpoint,
            "/fmu/in/trajectory_setpoint",
            10,
        )
        self.command_pub = self.create_publisher(
            VehicleCommand,
            "/fmu/in/vehicle_command",
            10,
        )

        # ------------------------------------------------------------------
        # Status publishers (for controllers / observability)
        # ------------------------------------------------------------------
        self.state_pub = self.create_publisher(String, "/flight_manager/state", 10)
        self.ready_pub = self.create_publisher(
            Bool, "/flight_manager/ready_for_control", 10
        )

        # ------------------------------------------------------------------
        # Subscribers
        # ------------------------------------------------------------------
        self.pose_sub = self.create_subscription(
            PoseStamped,
            self.ground_truth_topic,
            self.pose_callback,
            qos_profile_sensor_data,
        )
        self.status_sub = self.create_subscription(
            VehicleStatus,
            self.vehicle_status_topic,
            self.vehicle_status_callback,
            qos_profile_sensor_data,
        )
        self.land_sub = self.create_subscription(
            VehicleLandDetected,
            self.land_detected_topic,
            self.land_detected_callback,
            qos_profile_sensor_data,
        )
        self.cmd_vel_sub = self.create_subscription(
            TwistStamped,
            "/controller/cmd_vel",
            self.cmd_vel_callback,
            10,
        )

        # ------------------------------------------------------------------
        # Services
        # ------------------------------------------------------------------
        self.request_land_srv = self.create_service(
            Trigger,
            "/flight_manager/request_land",
            self.request_land_callback,
        )

        # ------------------------------------------------------------------
        # Internal state
        # ------------------------------------------------------------------
        self.state = FlightState.WAIT_FOR_DATA
        self.state_start_time = self.now_sec()

        self.current_pose: Optional[PoseStamped] = None
        self.current_status: Optional[VehicleStatus] = None
        self.current_land_detected: Optional[VehicleLandDetected] = None

        self.last_pose_time = -math.inf
        self.last_cmd_vel: Optional[TwistStamped] = None
        self.last_cmd_vel_time = -math.inf

        self.land_requested = False

        self.last_command_time = -math.inf
        self.last_status_print_time = -math.inf

        self.timer = self.create_timer(0.02, self.control_timer)  # 50 Hz

        self.get_logger().info("PX4 flight manager node started.")
        self.get_logger().info(f"Ground-truth pose topic: {self.ground_truth_topic}")
        self.get_logger().info(f"Vehicle status topic: {self.vehicle_status_topic}")
        self.get_logger().info(f"Land-detected topic: {self.land_detected_topic}")

    # ----------------------------------------------------------------------
    # ROS callbacks
    # ----------------------------------------------------------------------

    def pose_callback(self, msg: PoseStamped):
        self.current_pose = msg
        self.last_pose_time = self.now_sec()

    def vehicle_status_callback(self, msg: VehicleStatus):
        self.current_status = msg

    def land_detected_callback(self, msg: VehicleLandDetected):
        self.current_land_detected = msg

    def cmd_vel_callback(self, msg: TwistStamped):
        self.last_cmd_vel = msg
        self.last_cmd_vel_time = self.now_sec()

    def request_land_callback(self, request, response):
        self.land_requested = True
        response.success = True
        response.message = "Land requested."
        return response

    # ----------------------------------------------------------------------
    # Time helpers
    # ----------------------------------------------------------------------

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1.0e-9

    def timestamp_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)

    def set_state(self, new_state: FlightState):
        if new_state != self.state:
            self.get_logger().info(f"State: {self.state.name} -> {new_state.name}")
            self.state = new_state
            self.state_start_time = self.now_sec()

    def time_in_state(self) -> float:
        return self.now_sec() - self.state_start_time

    # ----------------------------------------------------------------------
    # PX4 publishers
    # ----------------------------------------------------------------------

    def publish_offboard_control_mode(self):
        msg = OffboardControlMode()
        msg.timestamp = self.timestamp_us()

        msg.position = False
        msg.velocity = True
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False

        if hasattr(msg, "thrust_and_torque"):
            msg.thrust_and_torque = False
        if hasattr(msg, "direct_actuator"):
            msg.direct_actuator = False

        self.offboard_pub.publish(msg)

    def publish_velocity_setpoint(
        self,
        vx_ned: float,
        vy_ned: float,
        vz_ned: float,
        yaw_rate: float,
    ):
        msg = TrajectorySetpoint()
        msg.timestamp = self.timestamp_us()

        msg.position = [math.nan, math.nan, math.nan]
        msg.velocity = [float(vx_ned), float(vy_ned), float(vz_ned)]
        msg.acceleration = [math.nan, math.nan, math.nan]

        if hasattr(msg, "jerk"):
            msg.jerk = [math.nan, math.nan, math.nan]

        msg.yaw = math.nan
        msg.yawspeed = float(yaw_rate)

        self.trajectory_pub.publish(msg)

    def publish_vehicle_command(
        self,
        command: int,
        param1: float = 0.0,
        param2: float = 0.0,
        param3: float = 0.0,
        param4: float = 0.0,
        param5: float = 0.0,
        param6: float = 0.0,
        param7: float = 0.0,
    ):
        msg = VehicleCommand()
        msg.timestamp = self.timestamp_us()

        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.param3 = float(param3)
        msg.param4 = float(param4)
        msg.param5 = float(param5)
        msg.param6 = float(param6)
        msg.param7 = float(param7)

        msg.command = int(command)

        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True

        self.command_pub.publish(msg)

    def send_offboard_mode_command(self):
        self.publish_vehicle_command(
            self.VEHICLE_CMD_DO_SET_MODE,
            param1=1.0,
            param2=float(self.PX4_CUSTOM_MAIN_MODE_OFFBOARD),
        )

    def send_arm_command(self):
        self.publish_vehicle_command(
            self.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=1.0,
        )

    def send_disarm_command(self, force: bool = False):
        self.publish_vehicle_command(
            self.VEHICLE_CMD_COMPONENT_ARM_DISARM,
            param1=0.0,
            param2=21196.0 if force else 0.0,
        )

    def send_land_command(self):
        self.publish_vehicle_command(
            self.VEHICLE_CMD_NAV_LAND,
        )

    def maybe_send_command(self, period: float, fn):
        now = self.now_sec()
        if now - self.last_command_time >= period:
            self.last_command_time = now
            fn()

    # ----------------------------------------------------------------------
    # State checks
    # ----------------------------------------------------------------------

    def has_required_data(self) -> bool:
        return self.current_pose is not None and self.current_status is not None

    def is_armed(self) -> bool:
        if self.current_status is None:
            return False
        return self.current_status.arming_state == self.ARMING_STATE_ARMED

    def is_landed(self) -> bool:
        if self.current_land_detected is not None:
            if self.current_land_detected.landed:
                return True

        if self.current_pose is not None:
            z = self.current_pose.pose.position.z
            return z < 0.12

        return False

    def gazebo_height(self) -> float:
        if self.current_pose is None:
            return 0.0
        return float(self.current_pose.pose.position.z)

    def pose_is_fresh(self) -> bool:
        return (self.now_sec() - self.last_pose_time) <= self.pose_timeout

    def cmd_vel_is_fresh(self) -> bool:
        return (self.now_sec() - self.last_cmd_vel_time) <= self.cmd_timeout

    # ----------------------------------------------------------------------
    # Gazebo world -> PX4 NED conversion
    # ----------------------------------------------------------------------

    def world_to_ned(self, vx_world, vy_world, vz_world, yaw_rate_world):
        """
        Gazebo world (ENU: x=East, y=North) -> PX4 local NED conversion.

        Measured via velocity_calibration (flight_sim.md section 28):
            x_NED = y_world  (North)
            y_NED = x_world  (East)
            z_NED = -z_world (Down)
        """
        vx_ned = vy_world
        vy_ned = vx_world
        vz_ned = -vz_world
        yaw_rate_ned = self.yaw_rate_sign * yaw_rate_world
        return vx_ned, vy_ned, vz_ned, yaw_rate_ned

    # ----------------------------------------------------------------------
    # Main timer
    # ----------------------------------------------------------------------

    def control_timer(self):
        try:
            self._control_timer_impl()
        except Exception as exc:
            self.get_logger().error(f"Flight manager error: {exc}")
            self.set_state(FlightState.ERROR)

        self.publish_status()

    def publish_status(self):
        state_msg = String()
        state_msg.data = self.state.name
        self.state_pub.publish(state_msg)

        ready_msg = Bool()
        ready_msg.data = self.state == FlightState.HOLD
        self.ready_pub.publish(ready_msg)

    def _control_timer_impl(self):
        if self.state in {
            FlightState.PRESTREAM,
            FlightState.SET_OFFBOARD,
            FlightState.ARM,
            FlightState.TAKEOFF,
            FlightState.HOLD,
        }:
            self.publish_offboard_control_mode()

        # Pose loss during any active flight phase is unsafe - fail over to
        # ERROR (which lands) rather than continuing to fly blind.
        if self.state in {
            FlightState.TAKEOFF,
            FlightState.HOLD,
        } and not self.pose_is_fresh():
            self.get_logger().error(
                f"Ground-truth pose stale (> {self.pose_timeout:.2f}s). Landing."
            )
            self.set_state(FlightState.ERROR)

        if self.state == FlightState.WAIT_FOR_DATA:
            if self.has_required_data():
                self.set_state(FlightState.PRESTREAM)
            else:
                return

        elif self.state == FlightState.PRESTREAM:
            self.publish_velocity_setpoint(0.0, 0.0, 0.0, 0.0)

            if self.time_in_state() >= self.prestream_duration:
                self.set_state(FlightState.SET_OFFBOARD)

        elif self.state == FlightState.SET_OFFBOARD:
            self.publish_velocity_setpoint(0.0, 0.0, 0.0, 0.0)

            self.maybe_send_command(
                period=0.5,
                fn=self.send_offboard_mode_command,
            )

            if self.time_in_state() >= 1.0:
                self.set_state(FlightState.ARM)

        elif self.state == FlightState.ARM:
            self.publish_velocity_setpoint(0.0, 0.0, 0.0, 0.0)

            self.maybe_send_command(
                period=0.5,
                fn=self.send_arm_command,
            )

            if self.is_armed():
                self.set_state(FlightState.TAKEOFF)

            if self.time_in_state() > 5.0 and not self.is_armed():
                self.get_logger().error("Failed to arm within timeout.")
                self.set_state(FlightState.ERROR)

        elif self.state == FlightState.TAKEOFF:
            z = self.gazebo_height()

            if z >= self.takeoff_altitude:
                self.get_logger().info(
                    f"Takeoff complete at altitude {z:.2f} m. Holding."
                )
                self.set_state(FlightState.HOLD)
                return

            vz_ned = self.world_to_ned(0.0, 0.0, self.takeoff_speed, 0.0)[2]
            self.publish_velocity_setpoint(
                vx_ned=0.0,
                vy_ned=0.0,
                vz_ned=vz_ned,
                yaw_rate=0.0,
            )

        elif self.state == FlightState.HOLD:
            if self.land_requested:
                self.get_logger().info("Land requested. Landing.")
                self.set_state(FlightState.LAND)
                return

            if self.cmd_vel_is_fresh():
                cmd = self.last_cmd_vel.twist
                vx_world = cmd.linear.x
                vy_world = cmd.linear.y
                vz_world = cmd.linear.z
                yaw_rate_world = cmd.angular.z
            else:
                # No active controller: hold position and the takeoff
                # altitude as a safe default.
                z = self.gazebo_height()
                vx_world = 0.0
                vy_world = 0.0
                vz_world = self.hover_altitude_gain * (self.takeoff_altitude - z)
                yaw_rate_world = 0.0

            horizontal_speed = math.hypot(vx_world, vy_world)
            if horizontal_speed > self.max_horizontal_speed:
                scale = self.max_horizontal_speed / horizontal_speed
                vx_world *= scale
                vy_world *= scale

            vz_world = clamp(vz_world, -self.max_vertical_speed, self.max_vertical_speed)
            yaw_rate_world = clamp(
                yaw_rate_world, -self.max_yaw_rate, self.max_yaw_rate
            )

            vx_ned, vy_ned, vz_ned, yaw_rate_ned = self.world_to_ned(
                vx_world, vy_world, vz_world, yaw_rate_world
            )

            self.publish_velocity_setpoint(
                vx_ned=vx_ned,
                vy_ned=vy_ned,
                vz_ned=vz_ned,
                yaw_rate=yaw_rate_ned,
            )

            now = self.now_sec()
            if now - self.last_status_print_time > 1.0:
                self.last_status_print_time = now
                mode = "relaying controller" if self.cmd_vel_is_fresh() else "hovering"
                self.get_logger().info(
                    f"HOLD ({mode}): "
                    f"vx_ned={vx_ned:.2f}, vy_ned={vy_ned:.2f}, "
                    f"vz_ned={vz_ned:.2f}, yaw_rate={yaw_rate_ned:.2f}"
                )

        elif self.state == FlightState.LAND:
            self.land_requested = False
            self.maybe_send_command(
                period=1.0,
                fn=self.send_land_command,
            )

            if self.is_landed():
                self.set_state(FlightState.DISARM)

            if self.time_in_state() > 20.0:
                self.get_logger().warn("Landing timeout. Moving to DISARM.")
                self.set_state(FlightState.DISARM)

        elif self.state == FlightState.DISARM:
            self.maybe_send_command(
                period=0.5,
                fn=lambda: self.send_disarm_command(force=False),
            )

            if not self.is_armed():
                self.set_state(FlightState.DONE)

            if self.time_in_state() > 5.0:
                self.get_logger().warn(
                    "Normal disarm timeout. Force disarming for SITL."
                )
                self.send_disarm_command(force=True)
                self.set_state(FlightState.DONE)

        elif self.state == FlightState.ERROR:
            self.get_logger().error("Error state. Sending LAND command.")
            self.maybe_send_command(
                period=1.0,
                fn=self.send_land_command,
            )

            if self.is_landed():
                self.set_state(FlightState.DISARM)

        elif self.state == FlightState.DONE:
            pass

    # ----------------------------------------------------------------------
    # Shutdown behavior
    # ----------------------------------------------------------------------

    def destroy_node(self):
        try:
            self.get_logger().warn("Node shutting down. Sending LAND command.")
            for _ in range(3):
                self.send_land_command()
        except Exception:
            pass

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PX4FlightManagerNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn("Keyboard interrupt received.")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
