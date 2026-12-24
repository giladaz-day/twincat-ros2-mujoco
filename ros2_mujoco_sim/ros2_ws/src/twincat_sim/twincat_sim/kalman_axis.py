"""Exact port of FB_KalmanAxis.TcPOU."""


class FBKalmanAxis:
    def __init__(
        self,
        *,
        q_pos: float = 1e-5,
        q_vel: float = 5e-4,
        q_bias: float = 1e-7,
        r_enc: float = 2e-4,
        r_cam: float = 5e-5,
    ) -> None:
        self.est_pos: float = 0.0
        self.est_vel: float = 0.0
        self.est_bias: float = 0.0
        self.cam_accepted: bool = False

        self._x0: float = 0.0
        self._x1: float = 0.0
        self._x2: float = 0.0
        self._p00: float = 0.05
        self._p11: float = 0.05
        self._p22: float = 0.01
        self.q_pos: float = q_pos
        self.q_vel: float = q_vel
        self.q_bias: float = q_bias
        self.r_enc: float = r_enc
        self.r_cam: float = r_cam
        self._last_cam_seq: int = 0
        self._init: bool = False

    def call(
        self,
        *,
        dt: float = 0.002,
        encoder_pos: float,
        cam_pos: float,
        cam_valid: bool,
        cam_frame_seq: int,
        max_cam_innovation: float = 0.20,
        reset: bool = False,
        initial_pos: float = 0.0,
    ) -> tuple[float, float, float]:
        if reset or (not self._init):
            self._x0 = initial_pos
            self._x1 = 0.0
            self._x2 = 0.0
            self._p00 = 0.05
            self._p11 = 0.05
            self._p22 = 0.01
            self._init = True
            self.cam_accepted = False
            self.est_pos = self._x0
            self.est_vel = self._x1
            self.est_bias = self._x2
            return self.est_pos, self.est_vel, self.est_bias

        # 1) Prediction step: x_k|k-1 = F * x_{k-1}
        self._x0 = self._x0 + self._x1 * dt
        self._p00 = self._p00 + self._p11 * dt * dt + self.q_pos
        self._p11 = self._p11 + self.q_vel
        self._p22 = self._p22 + self.q_bias

        # 2) Fast encoder update: z_enc = pos + bias
        innov = encoder_pos - (self._x0 + self._x2)
        denom = self._p00 + self._p22 + self.r_enc
        k0 = self._p00 / denom
        k1 = (self._p11 * dt) / denom
        k2 = self._p22 / denom

        self._x0 += k0 * innov
        self._x1 += k1 * innov
        self._x2 += k2 * innov
        self._p00 = (1.0 - k0) * self._p00
        self._p22 = (1.0 - k2) * self._p22

        # 3) Slow camera update (if new & passes innovation gate)
        self.cam_accepted = False
        if cam_valid and (cam_frame_seq != self._last_cam_seq):
            self._last_cam_seq = cam_frame_seq
            innov = cam_pos - self._x0
            if abs(innov) <= max_cam_innovation:
                k0 = self._p00 / (self._p00 + self.r_cam)
                self._x0 += k0 * innov
                self._p00 = (1.0 - k0) * self._p00
                self._x2 += 0.15 * ((encoder_pos - self._x0) - self._x2)
                self.cam_accepted = True

        self.est_pos = self._x0
        self.est_vel = self._x1
        self.est_bias = self._x2
        return self.est_pos, self.est_vel, self.est_bias
