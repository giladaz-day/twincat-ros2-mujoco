"""Pure-Python multi-rate TwinCAT 3 MAIN runtime simulator.

Mirrors the exact 4-task schedule in twincat_rt/MotionRT/POUs/MAIN.TcPOU:
  - PlcTask    :   1 ms (safety, state machine, watchdog, limits, interpolator, virtual axes)
  - KalmanTask :   2 ms (fast encoder prediction/update + gated slow camera correction)
  - CommsTask  :  10 ms (ADS sequence validation, command latch, status update)
  - SlowTask   : 100 ms (diagnostics & statistics snapshot)
"""

from copy import deepcopy

from twincat_sim.ads_interface import FBAdsInterface
from twincat_sim.axis_virtual import FBAxisVirtual
from twincat_sim.config import PlcConfig
from twincat_sim.diagnostics import FBDiagnostics
from twincat_sim.kalman_axis import FBKalmanAxis
from twincat_sim.limit_checker import FBLimitChecker
from twincat_sim.state_machine import FBStateMachine
from twincat_sim.trajectory_interpolator import FBTrajectoryInterpolator
from twincat_sim.types import (
    AxisCommand,
    Diagnostics,
    RosCommand,
    RosStatus,
    SystemState,
)
from twincat_sim.watchdog import FBWatchdog


class TwinCatPlcSim:
    """In-process TwinCAT 3 PLC simulator matching GVL_Interface.stCommand/stStatus."""

    def __init__(self, cfg: PlcConfig | None = None) -> None:
        self.cfg = cfg if cfg is not None else PlcConfig()

        # GVL_Interface
        self.gvl_command = RosCommand()
        self.gvl_status = RosStatus()

        # GVL_Diagnostics
        self.diag = Diagnostics()
        self.plc_cycles: int = 0
        self.kalman_cycles: int = 0
        self.comms_cycles: int = 0
        self.slow_cycles: int = 0

        # Function blocks
        self.fb_ads = FBAdsInterface()
        self.fb_watchdog = FBWatchdog()
        self.fb_state_machine = FBStateMachine()
        self.fb_diagnostics = FBDiagnostics(self.cfg)

        self.fb_interpolator = [FBTrajectoryInterpolator() for _ in range(self.cfg.num_axes)]
        self.fb_limit = [FBLimitChecker(self.cfg) for _ in range(self.cfg.num_axes)]
        self.fb_axis = [FBAxisVirtual(self.cfg) for _ in range(self.cfg.num_axes)]
        self.fb_kalman = [FBKalmanAxis() for _ in range(self.cfg.num_axes)]

        # Internal MAIN state
        self._active_cmd = RosCommand()
        self._actual_pos = [0.0] * self.cfg.num_axes
        self._actual_vel = [0.0] * self.cfg.num_axes
        self._est_pos = [0.0] * self.cfg.num_axes
        self._est_vel = [0.0] * self.cfg.num_axes
        self._max_track_err: float = 0.0
        self._active_fault: int = self.cfg.fault_none
        self._fault_active: bool = False
        self._sim_time_ns: int = 0

        # Derived task divisors relative to 1 ms base tick
        self._kalman_div = max(1, round(self.cfg.kalman_cycle_sec / self.cfg.plc_cycle_sec))
        self._comms_div = max(1, round(self.cfg.comms_cycle_sec / self.cfg.plc_cycle_sec))
        self._slow_div = max(1, round(self.cfg.slow_cycle_sec / self.cfg.plc_cycle_sec))

    def write_command(self, cmd: RosCommand) -> None:
        """Equivalent to ROS writing GVL_Interface.stCommand over ADS."""
        self.gvl_command = deepcopy(cmd)

    def read_status(self) -> RosStatus:
        """Equivalent to ROS reading GVL_Interface.stStatus over ADS."""
        return deepcopy(self.gvl_status)

    def step_ms(self, n_ms: int = 1) -> RosStatus:
        """Advance simulated PLC time by `n_ms` 1 ms base ticks."""
        for _ in range(n_ms):
            self._call_plc_task()
            if self.plc_cycles % self._kalman_div == 0:
                self._call_kalman_task()
            if self.plc_cycles % self._comms_div == 0:
                self._call_comms_task()
            if self.plc_cycles % self._slow_div == 0:
                self._call_slow_task()
        return self.read_status()

    def _call_plc_task(self) -> None:
        self.plc_cycles += 1
        self._sim_time_ns += round(self.cfg.plc_cycle_sec * 1e9)

        # 1) Watchdog check against ROS heartbeat
        self.fb_watchdog.call(
            heartbeat=self._active_cmd.heartbeat,
            cycle_time_ms=self.cfg.plc_cycle_sec * 1000.0,
            timeout_ms=self.cfg.watchdog_timeout_ms,
            reset=self._active_cmd.reset_fault,
            armed=(self.fb_state_machine.state == SystemState.RUNNING),
        )

        # 2) LiDAR environmental safety scaling (TwinCAT makes final decision)
        vel_scale = 1.0
        lidar_stop = False
        lidar = self._active_cmd.lidar_safety
        if lidar.valid:
            if lidar.stop_requested or (lidar.min_obstacle_dist_m <= self.cfg.lidar_stop_dist_m):
                vel_scale = 0.0
                lidar_stop = True
            elif lidar.slowdown_requested or (
                lidar.min_obstacle_dist_m <= self.cfg.lidar_slow_dist_m
            ):
                vel_scale = self.cfg.lidar_slow_factor

        # 3) Check motion stopped
        motion_stopped = all(abs(ax.state.actual_velocity) < 0.01 for ax in self.fb_axis)

        # 4) Collect and latch faults until explicit reset
        if self._active_cmd.reset_fault:
            self._active_fault = self.cfg.fault_none
            self._fault_active = False

        if self.fb_watchdog.timeout:
            self._active_fault = self.cfg.fault_watchdog
            self._fault_active = True
        elif lidar_stop and (self.fb_state_machine.state == SystemState.RUNNING):
            self._active_fault = self.cfg.fault_lidar_stop
            self._fault_active = True

        # 5) State machine
        self.fb_state_machine.call(
            config_ok=True,
            enable=self._active_cmd.enable,
            reset_fault=self._active_cmd.reset_fault,
            fault_active=self._fault_active,
            stop_requested=lidar_stop,
            motion_stopped=motion_stopped,
            requested_state=self._active_cmd.requested_state,
        )

        # 6) Per-axis interpolation, limit checks, virtual plant
        max_track_err = 0.0
        for i in range(self.cfg.num_axes):
            cmd_pos, cmd_vel, _ = self.fb_interpolator[i].call(
                enable=self.fb_state_machine.allow_motion,
                reset=(not self.fb_state_machine.allow_motion) or self._active_cmd.reset_fault,
                current_pos=self.fb_axis[i].state.actual_position,
                goal_pos=self._active_cmd.target_position[i],
                max_vel=self.cfg.max_vel_rad_s,
                max_acc=self.cfg.max_acc_rad_s2,
                vel_scale=vel_scale,
                cycle_time_sec=self.cfg.plc_cycle_sec,
            )

            self.fb_limit[i].call(
                target_pos=cmd_pos,
                target_vel=cmd_vel,
                actual_pos=self.fb_axis[i].state.actual_position,
                actual_vel=self.fb_axis[i].state.actual_velocity,
                pos_min=self.cfg.pos_min_rad[i],
                pos_max=self.cfg.pos_max_rad[i],
                max_vel=self.cfg.max_vel_rad_s,
                max_cmd_jump=self.cfg.max_cmd_jump_rad,
                max_tracking_error=self.cfg.max_tracking_err_rad,
                check_jump=self.fb_state_machine.allow_motion,
                reset=self._active_cmd.reset_fault,
            )

            if self.fb_limit[i].fault and (self._active_fault == self.cfg.fault_none):
                self._active_fault = self.fb_limit[i].fault_code
                self._fault_active = True

            axis_cmd = AxisCommand(
                enable=self.fb_state_machine.ready,
                halt=(not self.fb_state_machine.allow_motion) or self._fault_active,
                target_position=cmd_pos,
                target_velocity=cmd_vel,
                max_velocity=self.cfg.max_vel_rad_s,
                max_acceleration=self.cfg.max_acc_rad_s2,
            )
            st = self.fb_axis[i].call(
                cmd=axis_cmd,
                cycle_time_sec=self.cfg.plc_cycle_sec,
                pos_min=self.cfg.pos_min_rad[i],
                pos_max=self.cfg.pos_max_rad[i],
            )
            self._actual_pos[i] = st.actual_position
            self._actual_vel[i] = st.actual_velocity
            if abs(st.tracking_error) > max_track_err:
                max_track_err = abs(st.tracking_error)

        self._max_track_err = max_track_err

    def _call_kalman_task(self) -> None:
        self.kalman_cycles += 1
        cam = self._active_cmd.camera_correction
        for i in range(self.cfg.num_axes):
            est_pos, est_vel, est_bias = self.fb_kalman[i].call(
                dt=self.cfg.kalman_cycle_sec,
                encoder_pos=self.fb_axis[i].state.encoder_position,
                cam_pos=cam.measured_position[i],
                cam_valid=cam.valid,
                cam_frame_seq=cam.frame_sequence,
                max_cam_innovation=self.cfg.cam_max_innovation_rad,
                reset=self._active_cmd.reset_fault,
                initial_pos=self.fb_axis[i].state.actual_position,
            )
            self._est_pos[i] = est_pos
            self._est_vel[i] = est_vel
            self.fb_axis[i].state.estimated_position = est_pos
            self.fb_axis[i].state.estimated_velocity = est_vel
            self.fb_axis[i].state.estimated_bias = est_bias

    def _call_comms_task(self) -> None:
        self.comms_cycles += 1
        self.gvl_status = self.fb_ads.call(
            raw_cmd=self.gvl_command,
            cycle_counter=self.plc_cycles,
            plc_time_ns=self._sim_time_ns,
            system_state=self.fb_state_machine.state,
            ready=self.fb_state_machine.ready,
            fault=self.fb_state_machine.fault,
            fault_code=self._active_fault,
            actual_pos=self._actual_pos,
            actual_vel=self._actual_vel,
            est_pos=self._est_pos,
            est_vel=self._est_vel,
            tracking_error=self._max_track_err,
            diagnostics=self.diag,
        )
        self._active_cmd = deepcopy(self.fb_ads.active_cmd)

    def _call_slow_task(self) -> None:
        self.slow_cycles += 1
        self.diag = self.fb_diagnostics.call(
            fault_code=self._active_fault,
            state=self.fb_state_machine.state,
            now_ns=self._sim_time_ns,
            watchdog_age_ms=self.fb_watchdog.age_ms,
            tracking_error=self._max_track_err,
            dropped_sequences=self.fb_ads.dropped_sequences,
            duplicate_sequences=self.fb_ads.duplicate_sequences,
            cycle_counter=self.plc_cycles,
            reset_max_error=self._active_cmd.reset_fault,
        )
