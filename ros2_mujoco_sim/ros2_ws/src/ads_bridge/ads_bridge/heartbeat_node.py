"""Project 0: ADS heartbeat & RTT/jitter/loss measurement node."""
import csv
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node

from ads_bridge.ads_client import RosCommand, TwinCatAdsClient


class HeartbeatNode(Node):
    def __init__(self) -> None:
        super().__init__("ads_heartbeat_node")
        self.declare_parameter("target_net_id", "127.0.0.1.1.1")
        self.declare_parameter("target_port", 851)
        self.declare_parameter("mock_mode", True)
        self.declare_parameter("rate_hz", 100.0)
        self.declare_parameter("duration_sec", 10.0)
        self.declare_parameter("output_csv", "results/project0_ads_latency/heartbeat_log.csv")

        rate_hz = float(self.get_parameter("rate_hz").value)
        self.duration_sec = float(self.get_parameter("duration_sec").value)
        self.output_csv = Path(str(self.get_parameter("output_csv").value))

        self.client = TwinCatAdsClient(
            target_net_id=str(self.get_parameter("target_net_id").value),
            target_port=int(self.get_parameter("target_port").value),
            mock_mode=bool(self.get_parameter("mock_mode").value),
        )
        self.client.connect()

        self.seq = 0
        self.losses = 0
        self.rtts_ms = []
        self.rows = []
        self.t_start = time.perf_counter()
        self.timer = self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(
            f"Project 0 heartbeat started at {rate_hz:.1f} Hz for {self.duration_sec:.1f} s "
            f"(mock_mode={self.client.mock_mode})"
        )

    def _tick(self) -> None:
        if (time.perf_counter() - self.t_start) >= self.duration_sec:
            self._finish()
            return

        self.seq += 1
        cmd = RosCommand(sequence=self.seq, heartbeat=self.seq, requested_state=1, enable=False)

        t0 = time.perf_counter_ns()
        self.client.write_command(cmd)
        status = self.client.read_status()
        t1 = time.perf_counter_ns()

        rtt_ms = (t1 - t0) / 1e6
        if status.sequence_echo != self.seq:
            self.losses += 1
        self.rtts_ms.append(rtt_ms)
        self.rows.append((self.seq, status.sequence_echo, status.cycle_counter, rtt_ms))

    def _finish(self) -> None:
        self.timer.cancel()
        arr = np.array(self.rtts_ms, dtype=float) if self.rtts_ms else np.array([0.0])
        self.output_csv.parent.mkdir(parents=True, exist_ok=True)
        with self.output_csv.open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["seq_sent", "seq_echo", "plc_cycle", "rtt_ms"])
            writer.writerows(self.rows)

        self.get_logger().info(
            f"Done | samples={len(arr)} | loss={self.losses} | "
            f"mean={arr.mean():.4f} ms | p95={np.percentile(arr, 95):.4f} ms | "
            f"p99={np.percentile(arr, 99):.4f} ms | max={arr.max():.4f} ms | "
            f"csv={self.output_csv}"
        )
        self.client.close()
        rclpy.shutdown()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = HeartbeatNode()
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
