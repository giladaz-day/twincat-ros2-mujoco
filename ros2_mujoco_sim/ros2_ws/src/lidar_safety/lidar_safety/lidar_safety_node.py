"""Project 4: Synthetic 2D LiDAR LaserScan generator & safety distance monitor.

ROS only requests slowdown/stop; final safety decision stays in TwinCAT (MAIN.TcPOU).
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32

STOP_DIST_M = 0.25
SLOW_DIST_M = 0.55


class LidarSafetyNode(Node):
    def __init__(self) -> None:
        super().__init__("lidar_safety_node")
        self.declare_parameter("obstacle_x", 0.52)
        self.declare_parameter("obstacle_y", 0.28)
        self.declare_parameter("obstacle_radius", 0.07)

        self.pub_scan = self.create_publisher(LaserScan, "/lidar/scan", 10)
        self.pub_min_dist = self.create_publisher(Float32, "/lidar/min_distance", 10)
        self.timer = self.create_timer(0.1, self._tick)  # 10 Hz

    def _tick(self) -> None:
        ox = float(self.get_parameter("obstacle_x").value)
        oy = float(self.get_parameter("obstacle_y").value)
        rad = float(self.get_parameter("obstacle_radius").value)

        n_beams = 180
        angles = np.linspace(-math.pi, math.pi, n_beams, endpoint=False)
        ranges = np.full(n_beams, 2.0, dtype=float)

        dist_center = math.hypot(ox, oy)
        obs_angle = math.atan2(oy, ox)
        half_ang = math.asin(min(0.99, rad / max(dist_center, 0.05)))

        for i, ang in enumerate(angles):
            diff = abs((ang - obs_angle + math.pi) % (2.0 * math.pi) - math.pi)
            if diff <= half_ang:
                ranges[i] = max(0.0, dist_center - rad)

        min_dist = float(np.min(ranges))
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "base_link"
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = (2.0 * math.pi) / n_beams
        scan.range_min = 0.02
        scan.range_max = 2.0
        scan.ranges = ranges.tolist()
        self.pub_scan.publish(scan)

        self.pub_min_dist.publish(Float32(data=min_dist))
        if min_dist <= STOP_DIST_M:
            self.get_logger().warn(f"STOP requested (min_dist={min_dist:.3f} m)")
        elif min_dist <= SLOW_DIST_M:
            self.get_logger().info(f"SLOWDOWN requested (min_dist={min_dist:.3f} m)")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LidarSafetyNode()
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
