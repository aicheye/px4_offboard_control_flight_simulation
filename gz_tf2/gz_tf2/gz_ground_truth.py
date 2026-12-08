import math
import threading
from typing import Optional

import rclpy
from rclpy.node import Node as RosNode

from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster

from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V


class GazeboGroundTruthNode(RosNode):
    """
    Republish a Gazebo ground-truth model pose as a ROS 2 PoseStamped and TF.

    Subscribes directly to Gazebo Transport, not through ros_gz_bridge.

    Gazebo input:
      /world/default/dynamic_pose/info    gz.msgs.Pose_V

    ROS output:
      /gazebo/<target_name>/ground_truth_pose    geometry_msgs/PoseStamped
      /tf: <parent_frame> -> <child_frame>
    """

    def __init__(self):
        super().__init__("gazebo_ground_truth_node")

        self.declare_parameter("gz_pose_topic", "/world/default/dynamic_pose/info")
        self.declare_parameter("target_name", "x500_0")
        self.declare_parameter("parent_frame", "world")
        self.declare_parameter("child_frame", "x500_0")
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("publish_pose", True)
        self.declare_parameter("print_available_names", True)

        self.gz_pose_topic = (
            self.get_parameter("gz_pose_topic").get_parameter_value().string_value
        )
        self.target_name = (
            self.get_parameter("target_name").get_parameter_value().string_value
        )
        self.parent_frame = (
            self.get_parameter("parent_frame").get_parameter_value().string_value
        )
        self.child_frame = (
            self.get_parameter("child_frame").get_parameter_value().string_value
        )
        self.publish_tf = (
            self.get_parameter("publish_tf").get_parameter_value().bool_value
        )
        self.publish_pose = (
            self.get_parameter("publish_pose").get_parameter_value().bool_value
        )
        self.print_available_names = (
            self.get_parameter("print_available_names").get_parameter_value().bool_value
        )

        self.pose_topic = f"/gazebo/{self.target_name}/ground_truth_pose"

        self.pose_pub = self.create_publisher(PoseStamped, self.pose_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.gz_node = GzNode()

        self.lock = threading.Lock()
        self.last_pose_msg: Optional[PoseStamped] = None
        self.last_tf_msg: Optional[TransformStamped] = None
        self.last_seen_names = []
        self.target_seen = False

        ok = self.gz_node.subscribe(Pose_V, self.gz_pose_topic, self.gz_callback)

        if not ok:
            raise RuntimeError(f"Failed to subscribe to Gazebo topic: {self.gz_pose_topic}")

        self.timer = self.create_timer(0.02, self.publish_latest)  # 50 Hz

        self.get_logger().info(f"Subscribed to Gazebo topic: {self.gz_pose_topic}")
        self.get_logger().info(f"Looking for Gazebo pose name: {self.target_name}")
        self.get_logger().info(f"Publishing ROS pose: {self.pose_topic}")
        self.get_logger().info(f"Publishing TF: {self.parent_frame} -> {self.child_frame}")

    def gz_callback(self, msg: Pose_V):
        """
        Handle one Gazebo pose batch.

        Gazebo Transport calls this, not the ROS executor, so it stays short
        and thread-safe.
        """
        names = []

        for pose in msg.pose:
            if pose.name:
                names.append(pose.name)

            if pose.name == self.target_name:
                now = self.get_clock().now().to_msg()

                pose_msg = PoseStamped()
                pose_msg.header.stamp = now
                pose_msg.header.frame_id = self.parent_frame

                pose_msg.pose.position.x = pose.position.x
                pose_msg.pose.position.y = pose.position.y
                pose_msg.pose.position.z = pose.position.z

                pose_msg.pose.orientation.x = pose.orientation.x
                pose_msg.pose.orientation.y = pose.orientation.y
                pose_msg.pose.orientation.z = pose.orientation.z
                pose_msg.pose.orientation.w = pose.orientation.w

                tf_msg = TransformStamped()
                tf_msg.header.stamp = now
                tf_msg.header.frame_id = self.parent_frame
                tf_msg.child_frame_id = self.child_frame

                tf_msg.transform.translation.x = pose.position.x
                tf_msg.transform.translation.y = pose.position.y
                tf_msg.transform.translation.z = pose.position.z

                tf_msg.transform.rotation.x = pose.orientation.x
                tf_msg.transform.rotation.y = pose.orientation.y
                tf_msg.transform.rotation.z = pose.orientation.z
                tf_msg.transform.rotation.w = pose.orientation.w

                with self.lock:
                    self.last_pose_msg = pose_msg
                    self.last_tf_msg = tf_msg
                    self.target_seen = True
                    self.last_seen_names = names

                return

        with self.lock:
            self.last_seen_names = names

    def publish_latest(self):
        with self.lock:
            pose_msg = self.last_pose_msg
            tf_msg = self.last_tf_msg
            target_seen = self.target_seen
            names = list(self.last_seen_names)

        if pose_msg is not None and self.publish_pose:
            # Update timestamp to current ROS time before publishing.
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            self.pose_pub.publish(pose_msg)

        if tf_msg is not None and self.publish_tf:
            # Update timestamp to current ROS time before publishing.
            tf_msg.header.stamp = self.get_clock().now().to_msg()
            self.tf_broadcaster.sendTransform(tf_msg)

        if not target_seen and self.print_available_names:
            # Print occasionally, not every timer cycle.
            current_time = self.get_clock().now().nanoseconds * 1e-9
            if not hasattr(self, "_last_name_print_time"):
                self._last_name_print_time = -math.inf

            if current_time - self._last_name_print_time > 2.0:
                self._last_name_print_time = current_time

                if names:
                    preview = ", ".join(names[:20])
                    self.get_logger().warn(
                        f"Target '{self.target_name}' not found yet. "
                        f"Available Gazebo pose names include: {preview}"
                    )
                else:
                    self.get_logger().warn(
                        f"Target '{self.target_name}' not found yet. "
                        "No pose names received."
                    )


def main(args=None):
    rclpy.init(args=args)
    node = GazeboGroundTruthNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
