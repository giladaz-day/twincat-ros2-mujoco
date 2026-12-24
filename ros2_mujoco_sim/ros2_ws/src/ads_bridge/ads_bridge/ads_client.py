"""TwinCAT ADS client with a local loopback/mock backend for simulation without hardware."""
import time
from dataclasses import dataclass, field

try:
    import pyads  # type: ignore
except ImportError:
    pyads = None

try:
    from twincat_sim import (
        CameraCorrection as SimCameraCorrection,
    )
    from twincat_sim import (
        LidarSafety as SimLidarSafety,
    )
    from twincat_sim import (
        RosCommand as SimRosCommand,
    )
    from twincat_sim import (
        SystemState as SimSystemState,
    )
    from twincat_sim import (
        TwinCatPlcSim,
    )
except ImportError:
    TwinCatPlcSim = None  # type: ignore[assignment]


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
class RosCommand:
    sequence: int = 0
    heartbeat: int = 0
    requested_state: int = 1  # E_SystemState.DISABLED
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
    system_state: int = 1
    ready: bool = False
    fault: bool = False
    fault_code: int = 0
    actual_position: list[float] = field(default_factory=lambda: [0.0, 0.0])
    actual_velocity: list[float] = field(default_factory=lambda: [0.0, 0.0])
    estimated_position: list[float] = field(default_factory=lambda: [0.0, 0.0])
    estimated_velocity: list[float] = field(default_factory=lambda: [0.0, 0.0])
    tracking_error: float = 0.0


class TwinCatAdsClient:
    """Thin wrapper over pyads for GVL_Interface.stCommand / stStatus."""

    def __init__(
        self,
        target_net_id: str = "127.0.0.1.1.1",
        target_port: int = 851,
        command_symbol: str = "GVL_Interface.stCommand",
        status_symbol: str = "GVL_Interface.stStatus",
        mock_mode: bool = True,
    ) -> None:
        self.target_net_id = target_net_id
        self.target_port = target_port
        self.command_symbol = command_symbol
        self.status_symbol = status_symbol
        self.mock_mode = mock_mode
        self._plc = None

        # Mock state: prefer full behavioral TwinCAT simulator when available
        self._plc_sim = TwinCatPlcSim() if TwinCatPlcSim is not None else None
        self._mock_cycle = 0
        self._mock_status = RosStatus()
        self._mock_t0 = time.perf_counter_ns()
        self._mock_last_hb_ns = self._mock_t0
        self._mock_last_hb = 0

    def connect(self) -> None:
        if self.mock_mode:
            return
        if pyads is None:
            raise RuntimeError("pyads is not installed. Use mock_mode=True or install pyads.")
        self._plc = pyads.Connection(self.target_net_id, self.target_port)
        self._plc.open()

    def close(self) -> None:
        if self._plc is not None:
            self._plc.close()
            self._plc = None

    def write_command(self, cmd: RosCommand) -> None:
        if self.mock_mode:
            if self._plc_sim is not None:
                sim_cmd = SimRosCommand(
                    sequence=cmd.sequence,
                    heartbeat=cmd.heartbeat,
                    requested_state=SimSystemState(cmd.requested_state),
                    enable=cmd.enable,
                    reset_fault=cmd.reset_fault,
                    target_position=list(cmd.target_position),
                    target_velocity=list(cmd.target_velocity),
                    max_velocity=cmd.max_velocity,
                    max_acceleration=cmd.max_acceleration,
                    camera_correction=SimCameraCorrection(
                        valid=cmd.camera_correction.valid,
                        frame_sequence=cmd.camera_correction.frame_sequence,
                        timestamp_sec=cmd.camera_correction.timestamp_sec,
                        measured_position=list(cmd.camera_correction.measured_position),
                        measurement_std_dev=cmd.camera_correction.measurement_std_dev,
                    ),
                    lidar_safety=SimLidarSafety(
                        valid=cmd.lidar_safety.valid,
                        min_obstacle_dist_m=cmd.lidar_safety.min_obstacle_dist_m,
                        slowdown_requested=cmd.lidar_safety.slowdown_requested,
                        stop_requested=cmd.lidar_safety.stop_requested,
                    ),
                )
                self._plc_sim.write_command(sim_cmd)
                self._plc_sim.step_ms(10)  # 1 CommsTask cycle (10 ms)
                return

            now_ns = time.perf_counter_ns()
            self._mock_cycle += 1
            if cmd.heartbeat != self._mock_last_hb:
                self._mock_last_hb = cmd.heartbeat
                self._mock_last_hb_ns = now_ns

            # Simple simulated echo & 1st-order response
            pos = [
                self._mock_status.actual_position[i]
                + 0.25 * (cmd.target_position[i] - self._mock_status.actual_position[i])
                for i in range(2)
            ]
            err = max(abs(cmd.target_position[i] - pos[i]) for i in range(2))
            self._mock_status = RosStatus(
                sequence_echo=cmd.sequence,
                cycle_counter=self._mock_cycle,
                plc_time_ns=now_ns - self._mock_t0,
                system_state=cmd.requested_state if cmd.enable else 1,
                ready=cmd.enable,
                fault=False,
                fault_code=0,
                actual_position=pos,
                actual_velocity=[0.0, 0.0],
                estimated_position=pos,
                estimated_velocity=[0.0, 0.0],
                tracking_error=err,
            )
            return

        # Write individual fields matching ST_RosCommand in GVL_Interface
        base = self.command_symbol
        self._plc.write_by_name(f"{base}.nSequence", cmd.sequence, pyads.PLCTYPE_UDINT)
        self._plc.write_by_name(f"{base}.nHeartbeat", cmd.heartbeat, pyads.PLCTYPE_UDINT)
        self._plc.write_by_name(f"{base}.eRequestedState", cmd.requested_state, pyads.PLCTYPE_INT)
        self._plc.write_by_name(f"{base}.bEnable", cmd.enable, pyads.PLCTYPE_BOOL)
        self._plc.write_by_name(f"{base}.bResetFault", cmd.reset_fault, pyads.PLCTYPE_BOOL)
        self._plc.write_by_name(f"{base}.arTargetPosition[1]", cmd.target_position[0], pyads.PLCTYPE_LREAL)
        self._plc.write_by_name(f"{base}.arTargetPosition[2]", cmd.target_position[1], pyads.PLCTYPE_LREAL)

    def read_status(self) -> RosStatus:
        if self.mock_mode:
            if self._plc_sim is not None:
                st = self._plc_sim.read_status()
                return RosStatus(
                    sequence_echo=st.sequence_echo,
                    cycle_counter=st.cycle_counter,
                    plc_time_ns=st.plc_time_ns,
                    system_state=int(st.system_state),
                    ready=st.ready,
                    fault=st.fault,
                    fault_code=st.fault_code,
                    actual_position=list(st.actual_position),
                    actual_velocity=list(st.actual_velocity),
                    estimated_position=list(st.estimated_position),
                    estimated_velocity=list(st.estimated_velocity),
                    tracking_error=st.tracking_error,
                )
            return self._mock_status

        base = self.status_symbol
        return RosStatus(
            sequence_echo=self._plc.read_by_name(f"{base}.nSequenceEcho", pyads.PLCTYPE_UDINT),
            cycle_counter=self._plc.read_by_name(f"{base}.nCycleCounter", pyads.PLCTYPE_UDINT),
            plc_time_ns=self._plc.read_by_name(f"{base}.tPlcTime", pyads.PLCTYPE_ULINT),
            system_state=self._plc.read_by_name(f"{base}.eSystemState", pyads.PLCTYPE_INT),
            ready=self._plc.read_by_name(f"{base}.bReady", pyads.PLCTYPE_BOOL),
            fault=self._plc.read_by_name(f"{base}.bFault", pyads.PLCTYPE_BOOL),
            fault_code=self._plc.read_by_name(f"{base}.nFaultCode", pyads.PLCTYPE_UDINT),
            actual_position=[
                self._plc.read_by_name(f"{base}.arActualPosition[1]", pyads.PLCTYPE_LREAL),
                self._plc.read_by_name(f"{base}.arActualPosition[2]", pyads.PLCTYPE_LREAL),
            ],
            actual_velocity=[
                self._plc.read_by_name(f"{base}.arActualVelocity[1]", pyads.PLCTYPE_LREAL),
                self._plc.read_by_name(f"{base}.arActualVelocity[2]", pyads.PLCTYPE_LREAL),
            ],
            estimated_position=[
                self._plc.read_by_name(f"{base}.arEstimatedPosition[1]", pyads.PLCTYPE_LREAL),
                self._plc.read_by_name(f"{base}.arEstimatedPosition[2]", pyads.PLCTYPE_LREAL),
            ],
            estimated_velocity=[
                self._plc.read_by_name(f"{base}.arEstimatedVelocity[1]", pyads.PLCTYPE_LREAL),
                self._plc.read_by_name(f"{base}.arEstimatedVelocity[2]", pyads.PLCTYPE_LREAL),
            ],
            tracking_error=self._plc.read_by_name(f"{base}.fTrackingError", pyads.PLCTYPE_LREAL),
        )
