"""Exact port of GVL_Config.TcGVL constants (tunable for simulation)."""

from dataclasses import dataclass, field


@dataclass
class PlcConfig:
    num_axes: int = 2
    plc_cycle_sec: float = 0.001     # 1 ms (PlcTask)
    kalman_cycle_sec: float = 0.002  # 2 ms (KalmanTask)
    comms_cycle_sec: float = 0.010   # 10 ms (CommsTask)
    slow_cycle_sec: float = 0.100    # 100 ms (SlowTask)

    # Watchdog
    watchdog_timeout_ms: float = 250.0

    # Joint limits (rad, rad/s, rad/s^2)
    pos_min_rad: list[float] = field(default_factory=lambda: [-2.61799, -2.35619])
    pos_max_rad: list[float] = field(default_factory=lambda: [2.61799, 2.35619])
    max_vel_rad_s: float = 2.0
    max_acc_rad_s2: float = 4.0
    max_cmd_jump_rad: float = 0.5
    max_tracking_err_rad: float = 0.35

    # LiDAR safety thresholds (m)
    lidar_stop_dist_m: float = 0.25
    lidar_slow_dist_m: float = 0.55
    lidar_slow_factor: float = 0.35

    # Kalman gate (rad)
    cam_max_age_sec: float = 0.250
    cam_max_innovation_rad: float = 0.20

    # Fault codes
    fault_none: int = 0
    fault_watchdog: int = 1001
    fault_pos_limit: int = 2001
    fault_vel_limit: int = 2002
    fault_acc_limit: int = 2003
    fault_cmd_jump: int = 2004
    fault_tracking_err: int = 2005
    fault_lidar_stop: int = 3001
