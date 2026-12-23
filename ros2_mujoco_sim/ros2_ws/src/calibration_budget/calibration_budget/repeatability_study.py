"""Project 6: Calibration, error budget & 30-cycle repeatability study."""
import numpy as np


def run_study(cycles: int = 30, seed: int = 123) -> None:
    rng = np.random.default_rng(seed)

    # Error sources (rad)
    encoder_offset = 0.0080       # systematic bias
    backlash = 0.0035             # +/- direction-dependent
    compliance = 0.0018           # load-induced deflection
    sensor_noise_std = 0.0012     # random repeatability noise
    thermal_drift_per_cycle = 0.00015

    errors = []
    for i in range(cycles):
        direction = 1.0 if (i % 2 == 0) else -1.0
        err = (
            encoder_offset
            + direction * backlash
            + compliance
            + thermal_drift_per_cycle * i
            + rng.normal(0.0, sensor_noise_std)
        )
        errors.append(err)

    arr = np.array(errors)
    print(f"Project 6 Repeatability ({cycles} cycles)")
    print(f"  mean={arr.mean():.5f} rad | std={arr.std():.5f} rad | max={np.max(np.abs(arr)):.5f} rad")
    print("Error budget contributions:")
    print(f"  1. Encoder offset (dominant) : {encoder_offset:.5f} rad")
    print(f"  2. Thermal drift (total)     : {thermal_drift_per_cycle * (cycles - 1):.5f} rad")
    print(f"  3. Backlash (+/-)            : {backlash:.5f} rad")
    print(f"  4. Compliance                : {compliance:.5f} rad")
    print(f"  5. Sensor noise (1-sigma)    : {sensor_noise_std:.5f} rad")


def main() -> None:
    run_study()


if __name__ == "__main__":
    main()
