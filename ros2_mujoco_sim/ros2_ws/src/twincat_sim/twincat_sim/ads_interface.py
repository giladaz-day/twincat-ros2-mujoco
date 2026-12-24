"""Exact port of FB_AdsInterface.TcPOU."""

from copy import deepcopy

from twincat_sim.types import Diagnostics, RosCommand, RosStatus, SystemState


class FBAdsInterface:
    def __init__(self) -> None:
        self.active_cmd = RosCommand()
        self.status_out = RosStatus()
        self.new_command: bool = False
        self.dropped_sequences: int = 0
        self.duplicate_sequences: int = 0
        self._last_seq: int = 0
        self._first_seen: bool = False

    def call(
        self,
        *,
        raw_cmd: RosCommand,
        cycle_counter: int,
        plc_time_ns: int,
        system_state: SystemState,
        ready: bool,
        fault: bool,
        fault_code: int,
        actual_pos: list[float],
        actual_vel: list[float],
        est_pos: list[float],
        est_vel: list[float],
        tracking_error: float,
        diagnostics: Diagnostics,
    ) -> RosStatus:
        self.new_command = False

        if not self._first_seen:
            if raw_cmd.sequence != 0:
                self._first_seen = True
                self._last_seq = raw_cmd.sequence
                self.active_cmd = deepcopy(raw_cmd)
                self.new_command = True
        elif raw_cmd.sequence > self._last_seq:
            if raw_cmd.sequence > (self._last_seq + 1):
                self.dropped_sequences += raw_cmd.sequence - self._last_seq - 1
            self._last_seq = raw_cmd.sequence
            self.active_cmd = deepcopy(raw_cmd)
            self.new_command = True
        elif raw_cmd.sequence == self._last_seq:
            self.duplicate_sequences += 1
        # else: out-of-order / old command ignored

        self.status_out = RosStatus(
            sequence_echo=self._last_seq,
            cycle_counter=cycle_counter,
            plc_time_ns=plc_time_ns,
            system_state=system_state,
            ready=ready,
            fault=fault,
            fault_code=fault_code,
            actual_position=list(actual_pos),
            actual_velocity=list(actual_vel),
            estimated_position=list(est_pos),
            estimated_velocity=list(est_vel),
            tracking_error=tracking_error,
            diagnostics=deepcopy(diagnostics),
        )
        return self.status_out
