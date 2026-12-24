"""Exact port of FB_Watchdog.TcPOU."""


class FBWatchdog:
    def __init__(self) -> None:
        self.timeout: bool = False
        self.age_ms: float = 0.0
        self._last_heartbeat: int = 0
        self._seen_first: bool = False

    def call(
        self,
        *,
        heartbeat: int,
        cycle_time_ms: float = 1.0,
        timeout_ms: float = 250.0,
        reset: bool = False,
        armed: bool = True,
    ) -> bool:
        if reset:
            self.age_ms = 0.0
            self.timeout = False
            self._last_heartbeat = heartbeat
            return self.timeout

        if not armed:
            self.age_ms = 0.0
            self.timeout = False
            self._last_heartbeat = heartbeat
            return self.timeout

        if not self._seen_first:
            if heartbeat != 0:
                self._seen_first = True
                self._last_heartbeat = heartbeat
                self.age_ms = 0.0
            self.timeout = False
            return self.timeout

        if heartbeat != self._last_heartbeat:
            self._last_heartbeat = heartbeat
            self.age_ms = 0.0
            self.timeout = False
        else:
            self.age_ms += cycle_time_ms
            if self.age_ms >= timeout_ms:
                self.timeout = True

        return self.timeout
