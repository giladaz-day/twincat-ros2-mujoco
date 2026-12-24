"""Project 3: Dual-source Kalman filter simulation (fast biased encoder + delayed noisy camera)."""
import math

import numpy as np


def run_benchmark(duration_sec: float = 20.0, dt: float = 0.002, seed: int = 42) -> None:
    rng = np.random.default_rng(seed)
    steps = int(duration_sec / dt)

    true_pos = np.zeros(steps)
    enc_pos = np.zeros(steps)
    cam_pos = np.full(steps, np.nan)
    kf_pos = np.zeros(steps)

    enc_bias = 0.025
    enc_noise = 0.0025
    cam_noise = 0.004
    cam_period_steps = int(1.0 / (15.0 * dt))  # 15 Hz camera
    dropout_prob = 0.15

    # Kalman state x = [pos, vel, bias]
    x = np.array([0.0, 0.0, 0.0])
    P = np.diag([0.05, 0.05, 0.01])
    Q = np.diag([1e-5, 5e-4, 1e-7])
    F = np.array([[1.0, dt, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    H_enc = np.array([[1.0, 0.0, 1.0]])
    R_enc = np.array([[enc_noise**2]])
    H_cam = np.array([[1.0, 0.0, 0.0]])
    R_cam = np.array([[cam_noise**2]])

    cam_queue = []

    for k in range(steps):
        t = k * dt
        p = 0.8 * math.sin(0.6 * t) + 0.2 * math.sin(1.4 * t)
        true_pos[k] = p
        enc_pos[k] = p + enc_bias + rng.normal(0.0, enc_noise)

        # Predict
        x = F @ x
        P = F @ P @ F.T + Q

        # Fast encoder update
        y_enc = enc_pos[k] - (H_enc @ x)[0]
        S = (H_enc @ P @ H_enc.T + R_enc)[0, 0]
        K = (P @ H_enc.T) / S
        x = x + (K[:, 0] * y_enc)
        P = (np.eye(3) - K @ H_enc) @ P

        # Schedule delayed camera frame (80–150 ms) with dropouts
        if k % cam_period_steps == 0 and rng.random() > dropout_prob:
            delay_steps = int(rng.uniform(0.080, 0.150) / dt)
            z_cam = p + rng.normal(0.0, cam_noise)
            cam_queue.append((k + delay_steps, z_cam))

        # Apply arrived camera measurements
        arrived = [item for item in cam_queue if item[0] <= k]
        cam_queue = [item for item in cam_queue if item[0] > k]
        for _, z_cam in arrived:
            cam_pos[k] = z_cam
            y_cam = z_cam - (H_cam @ x)[0]
            if abs(y_cam) <= 0.20:
                S_c = (H_cam @ P @ H_cam.T + R_cam)[0, 0]
                K_c = (P @ H_cam.T) / S_c
                x = x + (K_c[:, 0] * y_cam)
                P = (np.eye(3) - K_c @ H_cam) @ P

        kf_pos[k] = x[0]

    enc_rmse = float(np.sqrt(np.mean((enc_pos - true_pos) ** 2)))
    valid_cam = ~np.isnan(cam_pos)
    cam_rmse = float(np.sqrt(np.mean((cam_pos[valid_cam] - true_pos[valid_cam]) ** 2)))
    kf_rmse = float(np.sqrt(np.mean((kf_pos - true_pos) ** 2)))

    print(
        f"Project 3 Kalman RMSE | encoder={enc_rmse:.5f} rad | "
        f"camera(delayed)={cam_rmse:.5f} rad | kalman={kf_rmse:.5f} rad | "
        f"est_bias={x[2]:.5f} rad (true={enc_bias:.5f})"
    )


def main() -> None:
    run_benchmark()


if __name__ == "__main__":
    main()
