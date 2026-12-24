"""Scenario test suite verifying exact TwinCAT MotionRT behavior in pure simulation."""

from twincat_sim.config import PlcConfig
from twincat_sim.plc_runtime import TwinCatPlcSim
from twincat_sim.types import CameraCorrection, LidarSafety, RosCommand, SystemState


def test_state_machine_and_motion() -> None:
    sim = TwinCatPlcSim()
    sim.step_ms(20)
    assert sim.gvl_status.system_state == SystemState.DISABLED

    # Enable -> READY
    sim.write_command(RosCommand(sequence=1, heartbeat=1, enable=True, requested_state=SystemState.READY))
    sim.step_ms(20)
    assert sim.gvl_status.system_state == SystemState.READY

    # Request RUNNING with target [0.5, -0.4]
    seq = 2
    for _ in range(150):
        seq += 1
        sim.write_command(
            RosCommand(
                sequence=seq,
                heartbeat=seq,
                enable=True,
                requested_state=SystemState.RUNNING,
                target_position=[0.5, -0.4],
            )
        )
        sim.step_ms(10)

    assert sim.gvl_status.system_state == SystemState.RUNNING
    assert abs(sim.gvl_status.actual_position[0] - 0.5) < 0.02
    assert abs(sim.gvl_status.actual_position[1] + 0.4) < 0.02
    print("[PASS] State machine & trajectory tracking")


def test_watchdog_timeout_safe_stop() -> None:
    cfg = PlcConfig(watchdog_timeout_ms=250.0)
    sim = TwinCatPlcSim(cfg)
    sim.write_command(
        RosCommand(
            sequence=1,
            heartbeat=1,
            enable=True,
            requested_state=SystemState.RUNNING,
            target_position=[0.4, 0.3],
        )
    )
    sim.step_ms(50)
    assert sim.gvl_status.system_state == SystemState.RUNNING

    # Stop updating heartbeat for 300 ms -> FAULT_WATCHDOG (1001)
    sim.step_ms(300)
    assert sim.gvl_status.system_state == SystemState.FAULT
    assert sim.gvl_status.fault_code == cfg.fault_watchdog

    # Reset fault while sending fresh heartbeat
    sim.write_command(
        RosCommand(
            sequence=2,
            heartbeat=2,
            enable=False,
            reset_fault=True,
            requested_state=SystemState.DISABLED,
        )
    )
    sim.step_ms(30)
    sim.write_command(
        RosCommand(
            sequence=3,
            heartbeat=3,
            enable=False,
            reset_fault=False,
            requested_state=SystemState.DISABLED,
        )
    )
    sim.step_ms(30)
    assert sim.gvl_status.system_state == SystemState.DISABLED
    print("[PASS] Watchdog timeout (250 ms) & explicit fault reset")


def test_lidar_stop_decision() -> None:
    cfg = PlcConfig()
    sim = TwinCatPlcSim(cfg)
    seq = 1
    sim.write_command(
        RosCommand(
            sequence=seq,
            heartbeat=seq,
            enable=True,
            requested_state=SystemState.RUNNING,
            target_position=[0.6, 0.0],
        )
    )
    sim.step_ms(50)
    assert sim.gvl_status.system_state == SystemState.RUNNING

    # Obstacle enters stop zone (0.20 m <= 0.25 m)
    seq += 1
    sim.write_command(
        RosCommand(
            sequence=seq,
            heartbeat=seq,
            enable=True,
            requested_state=SystemState.RUNNING,
            target_position=[0.6, 0.0],
            lidar_safety=LidarSafety(valid=True, min_obstacle_dist_m=0.20, stop_requested=True),
        )
    )
    sim.step_ms(30)
    assert sim.gvl_status.system_state == SystemState.FAULT
    assert sim.gvl_status.fault_code == cfg.fault_lidar_stop
    print("[PASS] LiDAR safety stop decision in PLC")


def test_sequence_tracking_and_kalman() -> None:
    sim = TwinCatPlcSim()
    # Jump from seq 1 -> seq 4 (2 dropped) then duplicate seq 4
    sim.write_command(RosCommand(sequence=1, heartbeat=1, enable=True, requested_state=SystemState.RUNNING))
    sim.step_ms(20)
    sim.write_command(
        RosCommand(
            sequence=4,
            heartbeat=4,
            enable=True,
            requested_state=SystemState.RUNNING,
            target_position=[0.3, 0.2],
            camera_correction=CameraCorrection(
                valid=True,
                frame_sequence=1,
                measured_position=[0.3, 0.2],
            ),
        )
    )
    sim.step_ms(30)  # triggers duplicate reads across 10 ms CommsTask ticks
    assert sim.fb_ads.dropped_sequences == 2
    assert sim.fb_ads.duplicate_sequences >= 1
    assert sim.gvl_status.sequence_echo == 4
    assert sim.kalman_cycles > 0
    print("[PASS] ADS sequence drop/duplicate tracking & KalmanTask execution")


def run_all() -> None:
    test_state_machine_and_motion()
    test_watchdog_timeout_safe_stop()
    test_lidar_stop_decision()
    test_sequence_tracking_and_kalman()
    print("All TwinCAT pure-simulation scenarios passed.")


def main() -> None:
    run_all()


if __name__ == "__main__":
    main()
