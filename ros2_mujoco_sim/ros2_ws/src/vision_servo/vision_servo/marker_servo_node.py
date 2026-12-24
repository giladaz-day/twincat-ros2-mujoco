"""Project 5: Synthetic marker camera outer-loop correction demo."""
import math

import numpy as np

L1, L2 = 0.45, 0.35


def fk(q1: float, q2: float) -> np.ndarray:
    x = L1 * math.cos(q1) + L2 * math.cos(q1 + q2)
    y = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)
    return np.array([x, y])


def run_comparison(seed: int = 7) -> None:
    rng = np.random.default_rng(seed)
    target_q = np.array([0.8, 0.5])
    target_xy = fk(*target_q)
    encoder_bias = np.array([0.03, -0.025])

    # Without camera correction: inner loop settles to biased joint position
    actual_no_cam = target_q - encoder_bias
    err_no_cam = float(np.linalg.norm(target_xy - fk(*actual_no_cam)))

    # With slow outer-loop camera correction
    q_cmd = target_q.copy()
    gain = 0.35
    for _ in range(15):
        actual_q = q_cmd - encoder_bias
        cam_err = (target_q - actual_q) + rng.normal(0.0, 0.002, size=2)
        q_cmd = q_cmd + gain * cam_err

    actual_with_cam = q_cmd - encoder_bias
    err_with_cam = float(np.linalg.norm(target_xy - fk(*actual_with_cam)))

    print(
        f"Project 5 Vision Servo | EE error WITHOUT camera={err_no_cam*1000:.2f} mm | "
        f"WITH camera={err_with_cam*1000:.2f} mm"
    )


def main() -> None:
    run_comparison()


if __name__ == "__main__":
    main()
