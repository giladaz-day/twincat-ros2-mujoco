"""Exact port of TwinCAT DUTs (E_SystemState and ST_* structs)."""

from dataclasses import dataclass, field
from enum import IntEnum


class SystemState(IntEnum):
    INIT = 0
    DISABLED = 1
    READY = 2
    RUNNING = 3
    STOPPING = 4
    FAULT = 5


@dataclass
class CameraCorrection:
    valid: bool = False
    frame_sequence: int = 0
    timestamp_sec: float = 0.0
    measured_position: list[float] = field(default_factory=lambda: [0.0, 0.0])
    measurement_std_dev: float = 0.004


@dataclass
class LidarSafety:
    valid: bool = False
    min_obstacle_dist_m: float = 10.0
    slowdown_requested: bool = False
    stop_requested: bool = False


@dataclass
class Diagnostics:
    fault_code: int = 0
    last_state: SystemState = SystemState.INIT
    last_fault_time_ns: int = 0
    watchdog_age_ms: float = 0.0
    max_tracking_error: float = 0.0
    dropped_sequences: int = 0
    duplicate_sequences: int = 0
    cycle_counter: int = 0
    cpu_load_pct: float = 0.0


@dataclass
class AxisCommand:
    enable: bool = False
    halt: bool = False
    target_position: float = 0.0
    target_velocity: float = 0.0
    max_velocity: float = 2.0
    max_acceleration: float = 4.0


@dataclass
class AxisState:
    actual_position: float = 0.0
    actual_velocity: float = 0.0
    encoder_position: float = 0.0
    estimated_position: float = 0.0
    estimated_velocity: float = 0.0
    estimated_bias: float = 0.0
    tracking_error: float = 0.0
    at_target: bool = True
    limit_fault: bool = False


@dataclass
class RosCommand:
    sequence: int = 0
    heartbeat: int = 0
    requested_state: SystemState = SystemState.DISABLED
    enable: bool = False
    reset_fault: bool = False
    target_position: list[float] = field(default_factory=lambda: [0.0, 0.0])
    target_velocity: list[float] = field(default_factory=lambda: [0.0, 0.0])
    max_velocity: float = 2.0
    max_acceleration: float = 4.0
    camera_correction: CameraCorrection = field(default_factory=CameraCorrection)
    lidar_safety: LidarSafety = field(default_factory=LidarSafety)


@dataclass
class RosStatus:
    sequence_echo: int = 0
    cycle_counter: int = 0
    plc_time_ns: int = 0
    system_state: SystemState = SystemState.INIT
    ready: bool = False
    fault: bool = False
    fault_code: int = 0
    actual_position: list[float] = field(default_factory=lambda: [0.0, 0.0])
    actual_velocity: list[float] = field(default_factory=lambda: [0.0, 0.0])
    estimated_position: list[float] = field(default_factory=lambda: [0.0, 0.0])
    estimated_velocity: list[float] = field(default_factory=lambda: [0.0, 0.0])
    tracking_error: float = 0.0
    diagnostics: Diagnostics = field(default_factory=Diagnostics)
