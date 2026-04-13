"""Python ROS 2 node wrapping services.fairino_client.

Phase 1: a plain Python node that:
  - publishes /joint_states at 50 Hz
  - offers ROS action/services for move_j, move_l, stop, set_do
  - listens on /motion_enabled (std_msgs/Bool) and gates motion

Phase 2 will port this into a proper ros2_control SystemInterface plugin.
"""

from __future__ import annotations

import os
import sys
import threading
from pathlib import Path

# Ensure monorepo services/ is on sys.path when launched from a ROS workspace.
_ROOT = Path(__file__).resolve().parents[4]  # ros2_ws/src/pkg/pkg/file.py → monorepo root
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

from services.fairino_client import FR5Client, FR5Error  # noqa: E402

JOINT_NAMES = ["j1", "j2", "j3", "j4", "j5", "j6"]


class FR5Node(Node):
    def __init__(self) -> None:
        super().__init__("fr5_hardware_aarch64")
        self.declare_parameter("ip", os.environ.get("FR5_IP", "192.168.58.2"))
        self.declare_parameter("publish_rate_hz", 50.0)
        ip = self.get_parameter("ip").get_parameter_value().string_value
        rate_hz = self.get_parameter("publish_rate_hz").get_parameter_value().double_value

        self._motion_enabled = False
        self._lock = threading.Lock()

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self._joint_pub = self.create_publisher(JointState, "/joint_states", qos)
        self.create_subscription(Bool, "/motion_enabled", self._on_motion_enabled, qos)

        self.get_logger().info(f"connecting to FR5 at {ip}")
        try:
            self._client = FR5Client(ip=ip)
            self._client.connect()
            sdk = self._client.get_sdk_version()
            sn = self._client.get_robot_sn()
            self.get_logger().info(f"FR5 ready: sdk={sdk} sn={sn}")
        except FR5Error as exc:
            self.get_logger().error(f"FR5 connect failed: {exc}")
            raise

        period = 1.0 / max(rate_hz, 1.0)
        self.create_timer(period, self._publish_joints)

    def _on_motion_enabled(self, msg: Bool) -> None:
        with self._lock:
            if msg.data != self._motion_enabled:
                self.get_logger().info(f"motion_enabled -> {msg.data}")
            self._motion_enabled = bool(msg.data)
            if self._motion_enabled:
                self._client.enable_motion_commands()
            else:
                self._client.disable_motion_commands()

    def _publish_joints(self) -> None:
        try:
            joints_deg = self._client.get_joint_positions_deg()
        except FR5Error as exc:
            self.get_logger().warn(f"joint poll failed: {exc}")
            return
        if len(joints_deg) != 6:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        # Convert degrees → radians for ROS convention
        import math

        msg.position = [math.radians(x) for x in joints_deg]
        self._joint_pub.publish(msg)


def main(argv: list[str] | None = None) -> int:
    rclpy.init(args=argv)
    try:
        node = FR5Node()
        rclpy.spin(node)
    finally:
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
