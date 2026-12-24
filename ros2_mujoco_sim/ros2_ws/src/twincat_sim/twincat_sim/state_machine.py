"""Exact port of FB_StateMachine.TcPOU."""

from twincat_sim.types import SystemState


class FBStateMachine:
    def __init__(self) -> None:
        self.state: SystemState = SystemState.INIT
        self.prev_state: SystemState = SystemState.INIT
        self.ready: bool = False
        self.allow_motion: bool = False
        self.fault: bool = False

    def call(
        self,
        *,
        config_ok: bool,
        enable: bool,
        reset_fault: bool,
        fault_active: bool,
        stop_requested: bool,
        motion_stopped: bool,
        requested_state: SystemState,
    ) -> SystemState:
        self.prev_state = self.state

        # Any state -> FAULT on active safety fault
        if fault_active:
            self.state = SystemState.FAULT

        if self.state == SystemState.INIT:
            if config_ok:
                self.state = SystemState.DISABLED
        elif self.state == SystemState.DISABLED:
            if enable:
                self.state = SystemState.READY
        elif self.state == SystemState.READY:
            if not enable:
                self.state = SystemState.DISABLED
            elif stop_requested:
                self.state = SystemState.STOPPING
            elif requested_state == SystemState.RUNNING:
                self.state = SystemState.RUNNING
        elif self.state == SystemState.RUNNING:
            if (not enable) or stop_requested or (requested_state == SystemState.STOPPING):
                self.state = SystemState.STOPPING
            elif requested_state == SystemState.READY and motion_stopped:
                self.state = SystemState.READY
        elif self.state == SystemState.STOPPING:
            if motion_stopped:
                self.state = SystemState.READY if enable else SystemState.DISABLED
        elif self.state == SystemState.FAULT:
            # Explicit reset required AND fault source must be cleared
            if reset_fault and (not fault_active):
                self.state = SystemState.DISABLED

        self.ready = self.state in (SystemState.READY, SystemState.RUNNING)
        self.allow_motion = self.state == SystemState.RUNNING
        self.fault = self.state == SystemState.FAULT
        return self.state
