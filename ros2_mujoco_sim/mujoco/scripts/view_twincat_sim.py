"""Interactive MuJoCo viewer driven directly by the pure-Python TwinCAT MotionRT PLC twin."""

import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
MODEL_PATH = REPO_ROOT / "mujoco" / "models" / "arm_2dof.xml"
TWINCAT_SIM_SRC = REPO_ROOT / "ros2_ws" / "src" / "twincat_sim"
if str(TWINCAT_SIM_SRC) not in sys.path:
    sys.path.insert(0, str(TWINCAT_SIM_SRC))

import mujoco  # noqa: E402
import mujoco.viewer  # noqa: E402
from twincat_sim.plc_runtime import TwinCatPlcSim  # noqa: E402
from twincat_sim.types import RosCommand, SystemState  # noqa: E402

POSES = [
    [0.0, 0.0],
    [0.7, 0.6],
    [1.2, -0.8],
    [-0.9, 1.0],
    [-0.4, -0.5],
]


def main() -> None:
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    plc = TwinCatPlcSim()
    seq = 1
    plc.write_command(
        RosCommand(sequence=seq, heartbeat=seq, enable=True, requested_state=SystemState.READY)
    )
    plc.step_ms(20)

    pose_idx = 0
    pose_start = time.perf_counter()
    last_print = 0.0
    print("Launching MuJoCo viewer driven by TwinCatPlcSim (close window to exit)...")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            now = time.perf_counter()
            if (now - pose_start) >= 3.0:
                pose_idx = (pose_idx + 1) % len(POSES)
                pose_start = now

            target = POSES[pose_idx]
            seq += 1
            plc.write_command(
                RosCommand(
                    sequence=seq,
                    heartbeat=seq,
                    enable=True,
                    requested_state=SystemState.RUNNING,
                    target_position=target,
                )
            )
            status = plc.step_ms(10)  # advance 1 CommsTask cycle (10 ms)

            # Drive MuJoCo joint positions from TwinCAT's virtual axes
            data.qpos[0] = status.actual_position[0]
            data.qpos[1] = status.actual_position[1]
            data.qvel[0] = status.actual_velocity[0]
            data.qvel[1] = status.actual_velocity[1]
            mujoco.mj_forward(model, data)
            viewer.sync()

            if (now - last_print) >= 0.5:
                last_print = now
                print(
                    f"pose {pose_idx + 1}/{len(POSES)} target={target} | "
                    f"state={status.system_state.name} fault={status.fault_code} | "
                    f"pos={[round(x, 3) for x in status.actual_position]} "
                    f"err={status.tracking_error:.4f} rad"
                )

            time.sleep(0.01)


if __name__ == "__main__":
    main()
