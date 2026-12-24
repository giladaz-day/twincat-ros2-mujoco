"""Exact port of FB_Diagnostics.TcPOU."""

from twincat_sim.config import PlcConfig
from twincat_sim.types import Diagnostics, SystemState


class FBDiagnostics:
    def __init__(self, cfg: PlcConfig) -> None:
        self._cfg = cfg
        self.diag = Diagnostics()
        self._prev_fault_code: int = cfg.fault_none
        self._max_err: float = 0.0

    def call(
        self,
        *,
        fault_code: int,
        state: SystemState,
        now_ns: int,
        watchdog_age_ms: float,
        tracking_error: float,
        dropped_sequences: int,
        duplicate_sequences: int,
        cycle_counter: int,
        reset_max_error: bool = False,
    ) -> Diagnostics:
        if reset_max_error:
            self._max_err = 0.0

        if abs(tracking_error) > self._max_err:
            self._max_err = abs(tracking_error)

        if (fault_code != self._cfg.fault_none) and (
            self._prev_fault_code == self._cfg.fault_none
        ):
            self.diag.last_fault_time_ns = now_ns
        self._prev_fault_code = fault_code

        self.diag.fault_code = fault_code
        self.diag.last_state = state
        self.diag.watchdog_age_ms = watchdog_age_ms
        self.diag.max_tracking_error = self._max_err
        self.diag.dropped_sequences = dropped_sequences
        self.diag.duplicate_sequences = duplicate_sequences
        self.diag.cycle_counter = cycle_counter
        self.diag.cpu_load_pct = 0.0
        return self.diag
