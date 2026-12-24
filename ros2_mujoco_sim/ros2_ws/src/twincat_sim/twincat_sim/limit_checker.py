"""Exact port of FB_LimitChecker.TcPOU."""

from twincat_sim.config import PlcConfig


class FBLimitChecker:
    def __init__(self, cfg: PlcConfig) -> None:
        self._cfg = cfg
        self.fault: bool = False
        self.fault_code: int = cfg.fault_none
        self._prev_target_pos: float = 0.0
        self._initialized: bool = False

    def call(
        self,
        *,
        target_pos: float,
        target_vel: float,
        actual_pos: float,
        actual_vel: float,
        pos_min: float,
        pos_max: float,
        max_vel: float,
        max_cmd_jump: float,
        max_tracking_error: float,
        check_jump: bool,
        reset: bool,
    ) -> bool:
        del actual_vel  # kept for signature parity with FB_LimitChecker
        if reset:
            self.fault = False
            self.fault_code = self._cfg.fault_none
            self._initialized = False
            return self.fault

        if not self._initialized:
            self._prev_target_pos = target_pos
            self._initialized = True

        self.fault = False
        self.fault_code = self._cfg.fault_none

        if (target_pos < pos_min) or (target_pos > pos_max):
            self.fault = True
            self.fault_code = self._cfg.fault_pos_limit
        elif abs(target_vel) > max_vel:
            self.fault = True
            self.fault_code = self._cfg.fault_vel_limit
        elif check_jump and (abs(target_pos - self._prev_target_pos) > max_cmd_jump):
            self.fault = True
            self.fault_code = self._cfg.fault_cmd_jump
        elif abs(target_pos - actual_pos) > max_tracking_error:
            self.fault = True
            self.fault_code = self._cfg.fault_tracking_err

        self._prev_target_pos = target_pos
        return self.fault
