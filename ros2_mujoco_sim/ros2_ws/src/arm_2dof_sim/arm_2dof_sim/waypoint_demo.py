"""Project 1 acceptance demo: move through 5 poses and log final position errors."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

POSES = [
    [0.0, 0.0],
    [0.7, 0.6],
    [1.2, -0.8],
    [-0.9, 1.0],
    [-0.4, -0.5],
]


class WaypointDemo(Node):
    def __init__(self) -> None:
        super().__init__("waypoint_demo")
        self.pub_cmd = self.create_publisher(JointState, "/arm/joint_command", 10)
        self.sub_state = self.create_subscription(JointState, "/arm/joint_state", self._on_state, 10)
        self.actual = [0.0, 0.0]
        self.pose_idx = 0
        self.ticks = 0
        self.timer = self.create_timer(0.1, self._tick)

    def _on_state(self, msg: JointState) -> None:
        if len(msg.position) >= 2:
            self.actual = list(msg.position[:2])

    def _tick(self) -> None:
        target = POSES[self.pose_idx]
        msg = JointState()
        msg.name = ["joint1", "joint2"]
        msg.position = target
        self.pub_cmd.publish(msg)

        self.ticks += 1
        if self.ticks >= 25:  # 2.5 s dwell per pose
            err = [abs(target[i] - self.actual[i]) for i in range(2)]
            self.get_logger().info(
                f"Pose {self.pose_idx + 1}/5 | target={target} | "
                f"actual={[round(x, 4) for x in self.actual]} | err={[round(e, 4) for e in err]}"
            )
            self.pose_idx += 1
            self.ticks = 0
            if self.pose_idx >= len(POSES):
                self.get_logger().info("Project 1 5-pose acceptance demo completed.")
                self.timer.cancel()
                rclpy.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WaypointDemo()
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
