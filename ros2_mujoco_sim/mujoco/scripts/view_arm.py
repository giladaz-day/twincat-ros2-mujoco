"""Quick interactive MuJoCo viewer for the 2DOF planar arm model."""
import time
from pathlib import Path

import mujoco
import mujoco.viewer

MODEL_PATH = Path(__file__).resolve().parent.parent / "models" / "arm_2dof.xml"


def main() -> None:
    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        t0 = time.time()
        while viewer.is_running():
            t = time.time() - t0
            data.ctrl[0] = 0.8 * (t % 6.0 > 1.5) - 0.8 * (t % 6.0 > 4.0)
            data.ctrl[1] = 0.6 * (t % 6.0 > 2.0) - 0.6 * (t % 6.0 > 4.5)
            mujoco.mj_step(model, data)
            viewer.sync()
            time.sleep(model.opt.timestep)


if __name__ == "__main__":
    main()
