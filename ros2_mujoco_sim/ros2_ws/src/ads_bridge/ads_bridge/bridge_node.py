"""Shared ROS 2 <-> TwinCAT ADS command/status bridge node."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from ads_bridge.ads_client import RosCommand, TwinCatAdsClient


class AdsBridgeNode(Node):
    def __init__(self) -> None:
        super().__init__("ads_bridge_node")
        self.declare_parameter("target_net_id", "127.0.0.1.1.1")
        self.declare_parameter("target_port", 851)
        self.declare_parameter("mock_mode", True)
        self.declare_parameter("rate_hz", 100.0)

        self.client = TwinCatAdsClient(
            target_net_id=str(self.get_parameter("target_net_id").value),
            target_port=int(self.get_parameter("target_port").value),
            mock_mode=bool(self.get_parameter("mock_mode").value),
        )
        self.client.connect()

        self.seq = 0
        self.target_pos = [0.0, 0.0]
        self.sub_cmd = self.create_subscription(JointState, "/twin/joint_command", self._on_cmd, 10)
        self.pub_state = self.create_publisher(JointState, "/twin/joint_state", 10)
        self.timer = self.create_timer(1.0 / float(self.get_parameter("rate_hz").value), self._tick)

    def _on_cmd(self, msg: JointState) -> None:
        if len(msg.position) >= 2:
            self.target_pos = [float(msg.position[0]), float(msg.position[1])]

    def _tick(self) -> None:
        self.seq += 1
        cmd = RosCommand(
            sequence=self.seq,
            heartbeat=self.seq,
            requested_state=3,  # RUNNING
            enable=True,
            target_position=self.target_pos,
        )
        self.client.write_command(cmd)
        status = self.client.read_status()

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = ["joint1", "joint2"]
        out.position = status.actual_position
        out.velocity = status.actual_velocity
        self.pub_state.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AdsBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.client.close()
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
