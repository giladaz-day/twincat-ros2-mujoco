"""Exact port of FB_TrajectoryInterpolator.TcPOU."""

import math


class FBTrajectoryInterpolator:
    def __init__(self) -> None:
        self.cmd_pos: float = 0.0
        self.cmd_vel: float = 0.0
        self.done: bool = True

    def call(
        self,
        *,
        enable: bool,
        reset: bool,
        current_pos: float,
        goal_pos: float,
        max_vel: float = 1.0,
        max_acc: float = 2.0,
        vel_scale: float = 1.0,
        cycle_time_sec: float = 0.001,
    ) -> tuple[float, float, bool]:
        if reset or (not enable):
            self.cmd_pos = current_pos
            self.cmd_vel = 0.0
            self.done = True
            return self.cmd_pos, self.cmd_vel, self.done

        eff_max_vel = max(0.0, max_vel * vel_scale)
        error = goal_pos - self.cmd_pos

        if abs(error) < 1e-5 and abs(self.cmd_vel) < 1e-4:
            self.cmd_pos = goal_pos
            self.cmd_vel = 0.0
            self.done = True
            return self.cmd_pos, self.cmd_vel, self.done

        self.done = False
        desired_vel = math.sqrt(2.0 * max_acc * abs(error)) if max_acc > 0.0 else eff_max_vel
        if desired_vel > eff_max_vel:
            desired_vel = eff_max_vel
        if error < 0.0:
            desired_vel = -desired_vel

        max_dv = max_acc * cycle_time_sec
        dv = desired_vel - self.cmd_vel
        if dv > max_dv:
            self.cmd_vel += max_dv
        elif dv < -max_dv:
            self.cmd_vel -= max_dv
        else:
            self.cmd_vel = desired_vel

        self.cmd_pos += self.cmd_vel * cycle_time_sec
        return self.cmd_pos, self.cmd_vel, self.done
