"""Project 2: Synced digital twin trajectory sender & watchdog drop test."""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class TwinSyncNode(Node):
    def __init__(self) -> None:
        super().__init__("twin_sync_node")
        self.declare_parameter("drop_heartbeat_after_sec", 0.0)  # >0 simulates ROS freeze
        self.drop_after = float(self.get_parameter("drop_heartbeat_after_sec").value)

        self.pub_cmd = self.create_publisher(JointState, "/twin/joint_command", 10)
        self.sub_state = self.create_subscription(JointState, "/twin/joint_state", self._on_state, 10)
        self.t0 = time.perf_counter()
        self.latest_actual = [0.0, 0.0]
        self.timer = self.create_timer(0.02, self._tick)  # 50 Hz trajectory

    def _on_state(self, msg: JointState) -> None:
        if len(msg.position) >= 2:
            self.latest_actual = list(msg.position[:2])

    def _tick(self) -> None:
        t = time.perf_counter() - self.t0
        if self.drop_after > 0.0 and t >= self.drop_after:
            self.get_logger().warn("Simulating heartbeat drop for TwinCAT watchdog test")
            self.timer.cancel()
            return

        q1 = 0.8 * math.sin(0.5 * t)
        q2 = 0.6 * math.sin(0.8 * t)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["joint1", "joint2"]
        msg.position = [q1, q2]
        self.pub_cmd.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TwinSyncNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
