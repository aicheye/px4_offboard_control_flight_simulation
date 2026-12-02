"""
Take off, hover and land a PX4 multicopter with only a barometric height estimate.

PX4 refuses position and velocity setpoints without a horizontal position
estimate, so this node uses Offboard mode with attitude and thrust setpoints:
level attitude, the heading held at takeoff, and a thrust computed here from
the EKF height, which comes from the barometer when no GPS or external vision
is fused. Nothing holds horizontal position, so the vehicle drifts with wind
and trim errors.

Services:
    ~/takeoff (std_srvs/Trigger): arm, switch to Offboard and climb to
        takeoff_height.
    ~/land (std_srvs/Trigger): descend at land_speed and disarm on the ground.

The node stops publishing setpoints as soon as PX4 leaves Offboard mode, so a
pilot who switches modes on the transmitter takes over.
"""

import math
from enum import Enum, auto
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import String
from std_srvs.srv import Trigger
from px4_msgs.msg import OffboardControlMode
from px4_msgs.msg import VehicleAttitudeSetpoint
from px4_msgs.msg import VehicleCommand
from px4_msgs.msg import VehicleLocalPosition
from px4_msgs.msg import VehicleStatus

GRAVITY = 9.80665


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


class State(Enum):
    IDLE = auto()       # disarmed or not in Offboard: publishes nothing
    PRESTREAM = auto()  # streams zero-thrust setpoints before the mode switch
    ARMING = auto()     # requests Offboard and arm until PX4 reports both
    CLIMB = auto()      # height reference rises at climb_speed
    HOVER = auto()      # height reference held at takeoff_height
    LAND = auto()       # height reference falls at land_speed until on the ground
    DISARM = auto()     # landed: zero thrust and disarm requests


class BaroHoverNode(Node):
    VEHICLE_CMD_DO_SET_MODE = 176
    VEHICLE_CMD_COMPONENT_ARM_DISARM = 400
    PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
    ARMING_STATE_ARMED = 2
    NAVIGATION_STATE_OFFBOARD = 14

    def __init__(self):
        super().__init__("baro_hover")

        p = self.declare_parameter
        p("vehicle_status_topic", "/fmu/out/vehicle_status")
        p("takeoff_height", 1.0)       # m above the height when PX4 armed
        p("max_height", 2.5)           # m; above this the node lands
        p("climb_speed", 0.5)          # m/s
        p("land_speed", 0.3)           # m/s
        p("hover_thrust", 0.72)        # normalized; initial guess, measured on the Q-ball
        p("hover_thrust_range", 0.2)   # the integrator may move the guess by this much
        p("min_thrust", 0.10)          # lower limit while airborne
        p("max_thrust", 0.90)
        # Gains follow PX4's defaults MPC_Z_P, MPC_Z_VEL_P_ACC and MPC_Z_VEL_I_ACC.
        p("kp", 1.0)                   # (m/s) climb rate command per m of height error
        p("kv", 4.0)                   # (m/s^2) per m/s of climb rate error
        p("ki", 0.15)                  # hover thrust change per m of climb error integrated
        p("max_climb_rate", 1.0)       # m/s, limit on the climb rate command
        p("max_accel", 3.0)            # m/s^2, limit on the commanded acceleration
        p("integrator_min_height", 0.3)  # m; integrator frozen below this while landing
        p("prestream_duration", 1.0)   # s
        p("arm_timeout", 5.0)          # s
        p("height_timeout", 0.5)       # s without a valid height before landing
        p("land_floor", -0.5)          # m; height reference stops falling here
        p("touchdown_height", 0.3)     # m; on the ground below this height ...
        p("touchdown_speed", 0.1)      # m/s; ... with the climb rate under this ...
        p("touchdown_time", 1.0)       # s; ... for this long
        p("rate", 50.0)                # Hz

        g = lambda name: self.get_parameter(name).value  # noqa: E731
        self.takeoff_height = float(g("takeoff_height"))
        self.max_height = float(g("max_height"))
        self.climb_speed = float(g("climb_speed"))
        self.land_speed = float(g("land_speed"))
        self.hover_thrust = float(g("hover_thrust"))
        self.hover_thrust_range = float(g("hover_thrust_range"))
        self.min_thrust = float(g("min_thrust"))
        self.max_thrust = float(g("max_thrust"))
        self.kp = float(g("kp"))
        self.kv = float(g("kv"))
        self.ki = float(g("ki"))
        self.max_climb_rate = float(g("max_climb_rate"))
        self.max_accel = float(g("max_accel"))
        self.integrator_min_height = float(g("integrator_min_height"))
        self.prestream_duration = float(g("prestream_duration"))
        self.arm_timeout = float(g("arm_timeout"))
        self.height_timeout = float(g("height_timeout"))
        self.land_floor = float(g("land_floor"))
        self.touchdown_height = float(g("touchdown_height"))
        self.touchdown_speed = float(g("touchdown_speed"))
        self.touchdown_time = float(g("touchdown_time"))
        self.dt = 1.0 / float(g("rate"))

        self.offboard_pub = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.att_sp_pub = self.create_publisher(
            VehicleAttitudeSetpoint, "/fmu/in/vehicle_attitude_setpoint", 10)
        self.command_pub = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", 10)
        self.state_pub = self.create_publisher(String, "~/state", 10)

        self.create_subscription(
            VehicleStatus, g("vehicle_status_topic"), self.on_status,
            qos_profile_sensor_data)
        self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position",
            self.on_local_position, qos_profile_sensor_data)

        self.create_service(Trigger, "~/takeoff", self.on_takeoff)
        self.create_service(Trigger, "~/land", self.on_land)

        self.status: Optional[VehicleStatus] = None
        self.yaw: Optional[float] = None
        self.touchdown_since: Optional[float] = None

        # Height above the arming point, z-up, from the EKF (barometer-aided).
        self.z_ned: Optional[float] = None
        self.vz_ned = 0.0
        self.z_reset_counter: Optional[int] = None
        self.last_height_time = -math.inf
        self.z0_ned = 0.0

        self.state = State.IDLE
        self.state_start = self.now()
        self.last_command_time = -math.inf
        self.h_ref = 0.0
        self.yaw_sp = 0.0
        self.integral = 0.0
        self.thrust = 0.0

        self.create_timer(self.dt, self.step)
        self.get_logger().info("baro_hover ready. Call ~/takeoff and ~/land.")

    # ------------------------------------------------------------------
    # Subscriptions and services
    # ------------------------------------------------------------------

    def on_status(self, msg: VehicleStatus):
        self.status = msg

    def on_local_position(self, msg: VehicleLocalPosition):
        if math.isfinite(msg.heading):
            self.yaw = float(msg.heading)
        if not (msg.z_valid and msg.v_z_valid):
            return
        # The EKF shifts z when it resets its height; shift the reference too.
        if (self.z_reset_counter is not None
                and msg.z_reset_counter != self.z_reset_counter):
            self.z0_ned += msg.delta_z
        self.z_reset_counter = msg.z_reset_counter
        self.z_ned = float(msg.z)
        self.vz_ned = float(msg.vz)
        self.last_height_time = self.now()

    def on_takeoff(self, request, response):
        if self.state != State.IDLE:
            response.success = False
            response.message = f"Busy in state {self.state.name}."
        elif not self.height_is_fresh():
            response.success = False
            response.message = "No valid height from /fmu/out/vehicle_local_position."
        elif self.yaw is None or self.status is None:
            response.success = False
            response.message = "No heading or vehicle status yet."
        elif self.is_armed():
            response.success = False
            response.message = "Vehicle is already armed."
        else:
            self.z0_ned = self.z_ned
            self.yaw_sp = self.yaw
            self.h_ref = 0.0
            self.integral = 0.0
            self.set_state(State.PRESTREAM)
            response.success = True
            response.message = f"Taking off to {self.takeoff_height:.2f} m."
        return response

    def on_land(self, request, response):
        if self.state in (State.CLIMB, State.HOVER):
            self.start_landing("land requested")
            response.success = True
            response.message = "Landing."
        elif self.state in (State.PRESTREAM, State.ARMING):
            self.send_disarm()
            self.set_state(State.IDLE)
            response.success = True
            response.message = "Takeoff aborted."
        else:
            response.success = False
            response.message = f"Not flying (state {self.state.name})."
        return response

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def timestamp_us(self) -> int:
        return self.get_clock().now().nanoseconds // 1000

    def set_state(self, state: State):
        if state != self.state:
            self.get_logger().info(f"{self.state.name} -> {state.name}")
            self.state = state
            self.state_start = self.now()

    def time_in_state(self) -> float:
        return self.now() - self.state_start

    def height(self) -> float:
        return -(self.z_ned - self.z0_ned)

    def climb_rate(self) -> float:
        return -self.vz_ned

    def height_is_fresh(self) -> bool:
        return (self.z_ned is not None
                and self.now() - self.last_height_time <= self.height_timeout)

    def is_armed(self) -> bool:
        return (self.status is not None
                and self.status.arming_state == self.ARMING_STATE_ARMED)

    def in_offboard(self) -> bool:
        return (self.status is not None
                and self.status.nav_state == self.NAVIGATION_STATE_OFFBOARD)

    def on_ground(self) -> bool:
        """
        Return True once the vehicle has stayed low and still for touchdown_time.

        PX4 1.15 does not publish vehicle_land_detected over uXRCE-DDS by
        default, so touchdown is detected here from the height estimate.
        """
        still = (self.h_ref <= self.land_floor
                 and self.height() < self.touchdown_height
                 and abs(self.climb_rate()) < self.touchdown_speed)
        if not still:
            self.touchdown_since = None
            return False
        if self.touchdown_since is None:
            self.touchdown_since = self.now()
        return self.now() - self.touchdown_since >= self.touchdown_time

    def start_landing(self, reason: str):
        self.get_logger().info(f"Landing: {reason}.")
        self.h_ref = min(self.h_ref, self.height())
        self.touchdown_since = None
        self.set_state(State.LAND)

    # ------------------------------------------------------------------
    # PX4 messages
    # ------------------------------------------------------------------

    def publish_setpoint(self, thrust: float):
        mode = OffboardControlMode()
        mode.timestamp = self.timestamp_us()
        mode.position = False
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = True
        mode.body_rate = False
        self.offboard_pub.publish(mode)

        sp = VehicleAttitudeSetpoint()
        sp.timestamp = self.timestamp_us()
        half = 0.5 * self.yaw_sp
        sp.q_d = [math.cos(half), 0.0, 0.0, math.sin(half)]
        sp.yaw_sp_move_rate = 0.0
        sp.thrust_body = [0.0, 0.0, -float(thrust)]
        self.att_sp_pub.publish(sp)

    def send_command(self, command: int, param1: float = 0.0,
                     param2: float = 0.0):
        msg = VehicleCommand()
        msg.timestamp = self.timestamp_us()
        msg.command = command
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def send_disarm(self):
        self.send_command(self.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0)

    def every(self, period: float) -> bool:
        """Return True at most once per period, for repeated PX4 commands."""
        if self.now() - self.last_command_time >= period:
            self.last_command_time = self.now()
            return True
        return False

    # ------------------------------------------------------------------
    # Height controller
    # ------------------------------------------------------------------

    def height_thrust(self, v_ref: float) -> float:
        """
        Return the thrust that tracks h_ref, with v_ref as climb rate feedforward.

        A P loop on height commands a climb rate, and a PI loop on climb rate
        commands thrust, the same structure as PX4's altitude controller. The
        P term on climb rate gives an acceleration, which the hover thrust
        scales to thrust, so kv does not depend on the vehicle's mass. The
        integral term adjusts the hover thrust itself, within
        hover_thrust_range, so a wrong hover_thrust or a sagging battery does
        not limit the thrust available to the P term.

        The integrator runs on the ground during takeoff, so that a hover
        thrust guess that is too low still lifts off. It is frozen while
        landing below integrator_min_height, so that it does not hold the
        vehicle off the ground.
        """
        h = self.height()
        v_cmd = clamp(v_ref + self.kp * (self.h_ref - h),
                      -self.max_climb_rate, self.max_climb_rate)
        e_v = v_cmd - self.climb_rate()
        if not (self.state == State.LAND and h < self.integrator_min_height):
            self.integral = clamp(self.integral + self.ki * e_v * self.dt,
                                  -self.hover_thrust_range, self.hover_thrust_range)
        hover = self.hover_thrust + self.integral
        accel = clamp(self.kv * e_v, -self.max_accel, self.max_accel)
        thrust = hover * (1.0 + accel / GRAVITY)
        return clamp(thrust, self.min_thrust, self.max_thrust)

    # ------------------------------------------------------------------
    # State machine
    # ------------------------------------------------------------------

    def step(self):
        self.state_pub.publish(String(data=self.state.name))
        s = self.state

        if s == State.IDLE:
            return

        # A pilot who leaves Offboard takes over: stop commanding.
        if s in (State.CLIMB, State.HOVER, State.LAND) and not self.in_offboard():
            self.get_logger().warn("PX4 left Offboard mode. Pilot has control.")
            self.set_state(State.IDLE)
            return
        if s != State.PRESTREAM and s != State.ARMING and not self.is_armed():
            self.get_logger().info("Disarmed.")
            self.set_state(State.IDLE)
            return

        if s in (State.CLIMB, State.HOVER, State.LAND) and not self.height_is_fresh():
            # PX4's Land mode needs a local position estimate, so it cannot be
            # requested here. Stop streaming: after COM_OF_LOSS_T PX4 applies
            # its offboard-loss failsafe (COM_OBL_RC_ACT), which without a
            # position estimate selects Altitude, Stabilized or Descend.
            self.get_logger().error(
                "Height estimate lost. Stopped streaming; PX4 offboard-loss "
                "failsafe takes over.")
            self.set_state(State.IDLE)
            return

        if s == State.PRESTREAM:
            self.publish_setpoint(0.0)
            if self.time_in_state() >= self.prestream_duration:
                self.set_state(State.ARMING)

        elif s == State.ARMING:
            self.publish_setpoint(0.0)
            if self.in_offboard() and self.is_armed():
                # The height estimate drifts on the ground, so take the
                # reference at arming rather than when takeoff was requested.
                self.z0_ned = self.z_ned
                self.set_state(State.CLIMB)
            elif self.time_in_state() > self.arm_timeout:
                self.get_logger().error(
                    "PX4 did not arm in Offboard. Check the PX4 console for the "
                    "failed preflight check.")
                self.send_disarm()
                self.set_state(State.IDLE)
            elif self.every(0.5):
                if not self.in_offboard():
                    self.send_command(self.VEHICLE_CMD_DO_SET_MODE, 1.0,
                                      self.PX4_CUSTOM_MAIN_MODE_OFFBOARD)
                else:
                    self.send_command(self.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)

        elif s == State.CLIMB:
            self.h_ref = min(self.h_ref + self.climb_speed * self.dt,
                             self.takeoff_height)
            v_ref = self.climb_speed if self.h_ref < self.takeoff_height else 0.0
            self.thrust = self.height_thrust(v_ref)
            self.publish_setpoint(self.thrust)
            if self.h_ref >= self.takeoff_height:
                self.set_state(State.HOVER)

        elif s == State.HOVER:
            self.thrust = self.height_thrust(0.0)
            self.publish_setpoint(self.thrust)

        elif s == State.LAND:
            self.h_ref = max(self.h_ref - self.land_speed * self.dt, self.land_floor)
            v_ref = -self.land_speed if self.h_ref > self.land_floor else 0.0
            self.thrust = self.height_thrust(v_ref)
            self.publish_setpoint(self.thrust)
            if self.on_ground():
                self.set_state(State.DISARM)

        elif s == State.DISARM:
            # Without climb rate control, PX4's land detector reports landed
            # only while thrust <= MPC_MANTHR_MIN + 0.01, so command zero.
            # Touchdown needed |climb rate| < touchdown_speed for
            # touchdown_time with thrust below hover, which an airborne vehicle
            # cannot hold, and PX4 refuses the disarm until it agrees.
            self.thrust = 0.0
            self.publish_setpoint(0.0)
            if self.every(0.5):
                self.send_disarm()

        if (s in (State.CLIMB, State.HOVER) and self.height() > self.max_height):
            self.start_landing(f"height {self.height():.2f} m above max_height")


def main(args=None):
    rclpy.init(args=args)
    node = BaroHoverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
