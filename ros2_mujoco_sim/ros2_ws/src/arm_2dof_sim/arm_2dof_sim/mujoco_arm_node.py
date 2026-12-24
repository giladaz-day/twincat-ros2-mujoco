"""Project 1: MuJoCo 2DOF planar arm simulation node with limits and software E-stop."""
from pathlib import Path

import mujoco
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

LIMITS = [(-2.61799, 2.61799), (-2.35619, 2.35619)]


class MujocoArmNode(Node):
    def __init__(self) -> None:
        super().__init__("mujoco_arm_node")
        default_model = (
            Path(__file__).resolve().parents[4] / "mujoco" / "models" / "arm_2dof.xml"
        )
        self.declare_parameter("model_path", str(default_model))
        model_path = str(self.get_parameter("model_path").value)

        self.model = mujoco.MjModel.from_xml_path(model_path)
        self.data = mujoco.MjData(self.model)
        self.estop = False
        self.cmd_pos = np.zeros(2)

        self.sub_cmd = self.create_subscription(JointState, "/arm/joint_command", self._on_cmd, 10)
        self.sub_estop = self.create_subscription(Bool, "/arm/estop", self._on_estop, 10)
        self.pub_state = self.create_publisher(JointState, "/arm/joint_state", 10)
        self.timer = self.create_timer(0.01, self._step)  # 100 Hz ROS interface
        self.get_logger().info(f"Loaded MuJoCo 2DOF arm: {model_path}")

    def _on_estop(self, msg: Bool) -> None:
        self.estop = bool(msg.data)
        if self.estop:
            self.cmd_pos = self.data.qpos[:2].copy()
            self.get_logger().warn("Software E-STOP activated")

    def _on_cmd(self, msg: JointState) -> None:
        if self.estop or len(msg.position) < 2:
            return
        for i in range(2):
            self.cmd_pos[i] = float(np.clip(msg.position[i], LIMITS[i][0], LIMITS[i][1]))

    def _step(self) -> None:
        self.data.ctrl[:2] = self.cmd_pos
        for _ in range(5):  # 5 * 2ms = 10ms physics advance
            mujoco.mj_step(self.model, self.data)

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ["joint1", "joint2"]
        msg.position = self.data.qpos[:2].tolist()
        msg.velocity = self.data.qvel[:2].tolist()
        self.pub_state.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MujocoArmNode()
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
