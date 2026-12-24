"""Exact port of FB_AxisVirtual.TcPOU."""

from twincat_sim.config import PlcConfig
from twincat_sim.types import AxisCommand, AxisState


class FBAxisVirtual:
    def __init__(
        self,
        cfg: PlcConfig,
        *,
        encoder_bias: float = 0.004,
        noise_amp: float = 0.0015,
        kp: float = 25.0,
        kd: float = 10.0,
    ) -> None:
        self._cfg = cfg
        self.encoder_bias = encoder_bias
        self.noise_amp = noise_amp
        self.kp = kp
        self.kd = kd

        self.state = AxisState()
        self._pos: float = 0.0
        self._vel: float = 0.0
        self._lcg_state: int = 1234567

    def call(
        self,
        *,
        cmd: AxisCommand,
        cycle_time_sec: float = 0.001,
        pos_min: float = -2.61799,
        pos_max: float = 2.61799,
    ) -> AxisState:
        # Match TwinCAT UDINT (32-bit unsigned) LCG noise [-1, +1]
        self._lcg_state = (self._lcg_state * 1664525 + 1013904223) & 0xFFFFFFFF
        rand = ((self._lcg_state & 0xFFFF) / 32767.5) - 1.0

        max_vel = cmd.max_velocity
        if max_vel <= 0.0 or max_vel > self._cfg.max_vel_rad_s:
            max_vel = self._cfg.max_vel_rad_s

        max_acc = cmd.max_acceleration
        if max_acc <= 0.0 or max_acc > self._cfg.max_acc_rad_s2:
            max_acc = self._cfg.max_acc_rad_s2

        if (not cmd.enable) or cmd.halt:
            # Controlled deceleration to stop
            if abs(self._vel) <= (max_acc * cycle_time_sec):
                self._vel = 0.0
            elif self._vel > 0.0:
                self._vel -= max_acc * cycle_time_sec
            else:
                self._vel += max_acc * cycle_time_sec
        else:
            # Simple PD position/velocity tracking
            accel = self.kp * (cmd.target_position - self._pos) + self.kd * (
                cmd.target_velocity - self._vel
            )
            if accel > max_acc:
                accel = max_acc
            elif accel < -max_acc:
                accel = -max_acc

            self._vel += accel * cycle_time_sec
            if self._vel > max_vel:
                self._vel = max_vel
            elif self._vel < -max_vel:
                self._vel = -max_vel

        self._pos += self._vel * cycle_time_sec

        # Clamp virtual plant and flag limit fault if exceeded
        self.state.limit_fault = False
        if self._pos < pos_min:
            self._pos = pos_min
            self._vel = 0.0
            self.state.limit_fault = True
        elif self._pos > pos_max:
            self._pos = pos_max
            self._vel = 0.0
            self.state.limit_fault = True

        self.state.actual_position = self._pos
        self.state.actual_velocity = self._vel
        self.state.encoder_position = self._pos + self.encoder_bias + rand * self.noise_amp
        self.state.tracking_error = cmd.target_position - self._pos
        self.state.at_target = (abs(self.state.tracking_error) < 0.005) and (
            abs(self._vel) < 0.01
        )
        return self.state
