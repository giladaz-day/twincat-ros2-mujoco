"""Interactive MuJoCo viewer showing TwinCAT encoders, camera + FOV, 2D grid, HUD & live error plot.

Color Legend (3D end-effector spheres & live plot):
  - Red    : TRUE end-effector (ground truth)
  - Orange : ENCODER-perceived EE (fast, biased, noisy)
  - Yellow : CAMERA-measured EE (slow 15 Hz, delayed, noisy, dropouts)
  - Green  : KALMAN estimate (fuses fast encoder + slow camera)

Keyboard shortcuts inside the MuJoCo viewer window:
  1 / 2   : decrease / increase r_cam  (camera noise trust)
  3 / 4   : decrease / increase r_enc  (encoder noise trust)
  5 / 6   : decrease / increase q_bias (how fast KF adapts encoder bias)
  7 / 8   : decrease / increase camera latency (ms)
  Space   : cycle presets (default -> trust_cam -> trust_enc -> fast_bias)
  R       : reset KF, RMSE & live error plot
"""

import argparse
import collections
import math
import sys
import time
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
MODEL_PATH = REPO_ROOT / "mujoco" / "models" / "arm_2dof_camera.xml"
TWINCAT_SIM_SRC = REPO_ROOT / "ros2_ws" / "src" / "twincat_sim"
if str(TWINCAT_SIM_SRC) not in sys.path:
    sys.path.insert(0, str(TWINCAT_SIM_SRC))

import mujoco  # noqa: E402
import mujoco.viewer  # noqa: E402
from twincat_sim.plc_runtime import TwinCatPlcSim  # noqa: E402
from twincat_sim.types import CameraCorrection, RosCommand, SystemState  # noqa: E402

L1, L2 = 0.45, 0.35
MAX_REACH_M = L1 + L2  # 0.80 m (used to normalize end-effector position error)
Z_EE = 0.13
PLOT_WINDOW = 200

PRESETS = [
    ("default", 1e-5, 5e-4, 1e-7, 2e-4, 5e-5),
    ("trust_cam", 1e-5, 5e-4, 5e-6, 5e-4, 1e-5),
    ("trust_enc", 1e-5, 5e-4, 1e-8, 5e-5, 1e-3),
    ("fast_bias", 1e-5, 5e-4, 2e-5, 2e-4, 5e-5),
]


def fk(q1: float, q2: float) -> np.ndarray:
    x = L1 * math.cos(q1) + L2 * math.cos(q1 + q2)
    y = L1 * math.sin(q1) + L2 * math.sin(q1 + q2)
    return np.array([x, y, Z_EE], dtype=float)


def add_segment(
    scn: mujoco.MjvScene,
    p1: np.ndarray,
    p2: np.ndarray,
    rgba: list[float],
    width: float = 0.004,
) -> None:
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(
        g,
        mujoco.mjtGeom.mjGEOM_LINE,
        np.zeros(3),
        np.zeros(3),
        np.zeros(9),
        np.array(rgba, dtype=np.float32),
    )
    mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_LINE, width, p1, p2)
    scn.ngeom += 1


def add_label(scn: mujoco.MjvScene, pos: np.ndarray, text: str, rgba: list[float]) -> None:
    if scn.ngeom >= scn.maxgeom:
        return
    g = scn.geoms[scn.ngeom]
    mujoco.mjv_initGeom(
        g,
        mujoco.mjtGeom.mjGEOM_SPHERE,
        np.array([0.003, 0.003, 0.003]),
        pos,
        np.eye(3).flatten(),
        np.array(rgba, dtype=np.float32),
    )
    g.label = text
    scn.ngeom += 1


def draw_workspace_grid(
    scn: mujoco.MjvScene,
    half_size: float = 1.0,
    step: float = 0.2,
    z_grid: float = 0.002,
) -> None:
    """Draw a 2D coordinate grid with numeric meter labels on the workspace floor."""
    n_steps = round(half_size / step)
    minor_rgba = [0.55, 0.58, 0.62, 0.45]
    x_axis_rgba = [0.90, 0.25, 0.25, 0.85]
    y_axis_rgba = [0.20, 0.78, 0.35, 0.85]
    label_rgba = [0.15, 0.15, 0.15, 0.9]

    for i in range(-n_steps, n_steps + 1):
        coord = round(i * step, 2)
        is_zero = i == 0
        # Line parallel to Y (constant X)
        add_segment(
            scn,
            np.array([coord, -half_size, z_grid]),
            np.array([coord, half_size, z_grid]),
            y_axis_rgba if is_zero else minor_rgba,
            width=0.004 if is_zero else 0.002,
        )
        # Line parallel to X (constant Y)
        add_segment(
            scn,
            np.array([-half_size, coord, z_grid]),
            np.array([half_size, coord, z_grid]),
            x_axis_rgba if is_zero else minor_rgba,
            width=0.004 if is_zero else 0.002,
        )
        # Edge coordinate labels every 0.4 m to avoid visual clutter
        if i % 2 == 0:
            add_label(scn, np.array([coord, -half_size - 0.06, z_grid]), f"{coord:+.1f}m", label_rgba)
            if not is_zero:
                add_label(scn, np.array([-half_size - 0.08, coord, z_grid]), f"{coord:+.1f}m", label_rgba)


def draw_camera_fov(
    scn: mujoco.MjvScene,
    cam_pos: np.ndarray,
    fov_y_deg: float = 52.0,
    aspect: float = 1.333,
    z_plane: float = 0.10,
) -> tuple[float, float]:
    """Draw the camera's 3D FOV frustum rays and footprint rectangle on z_plane."""
    height_dist = cam_pos[2] - z_plane
    half_y = height_dist * math.tan(math.radians(fov_y_deg * 0.5))
    half_x = half_y * aspect
    cx, cy = cam_pos[0], cam_pos[1]
    corners = [
        np.array([cx - half_x, cy - half_y, z_plane]),
        np.array([cx + half_x, cy - half_y, z_plane]),
        np.array([cx + half_x, cy + half_y, z_plane]),
        np.array([cx - half_x, cy + half_y, z_plane]),
    ]
    ray_color = [0.2, 0.65, 1.0, 0.65]
    box_color = [0.2, 0.85, 1.0, 0.9]
    for c in corners:
        add_segment(scn, cam_pos, c, ray_color, width=0.003)
    for i in range(4):
        add_segment(scn, corners[i], corners[(i + 1) % 4], box_color, width=0.005)
    return half_x, half_y


def create_error_figure() -> mujoco.MjvFigure:
    """Create the real-time normalized tip error figure rendered inside MuJoCo."""
    fig = mujoco.MjvFigure()
    mujoco.mjv_defaultFigure(fig)
    fig.title = "Norm. Tip Error (% of 0.80m reach)"
    fig.xlabel = "samples"
    fig.flg_extend = 1
    fig.flg_legend = 1
    fig.flg_ticklabel[0] = 1
    fig.flg_ticklabel[1] = 1
    fig.gridsize[0] = 5
    fig.gridsize[1] = 5
    fig.range[0] = [0.0, float(PLOT_WINDOW)]
    fig.range[1] = [0.0, 15.0]
    fig.linename[0] = "Encoder"
    fig.linename[1] = "Camera"
    fig.linename[2] = "Kalman"
    fig.linergb[0] = [1.0, 0.48, 0.0]   # orange
    fig.linergb[1] = [1.0, 0.92, 0.1]   # yellow
    fig.linergb[2] = [0.1, 0.95, 0.35]  # green
    fig.linepnt[0] = 0
    fig.linepnt[1] = 0
    fig.linepnt[2] = 0
    return fig


def update_error_figure(
    fig: mujoco.MjvFigure,
    enc_hist: collections.deque,
    cam_hist: collections.deque,
    kf_hist: collections.deque,
) -> None:
    """Copy rolling normalized tip errors (%) into the MjvFigure buffers."""
    for idx, hist in enumerate((enc_hist, cam_hist, kf_hist)):
        n = min(len(hist), PLOT_WINDOW)
        fig.linepnt[idx] = n
        for i in range(n):
            fig.linedata[idx][2 * i] = float(i)
            fig.linedata[idx][2 * i + 1] = float(hist[i])

    # Auto-scale Y axis cleanly with a sensible floor of 5%
    peak = max(
        max(enc_hist, default=0.0),
        max(cam_hist, default=0.0),
        max(kf_hist, default=0.0),
        5.0,
    )
    fig.range[1] = [0.0, min(50.0, math.ceil(peak * 1.2 / 2.0) * 2.0)]


def main() -> None:
    parser = argparse.ArgumentParser(
        description="MuJoCo viewer with 2D grid, encoders, camera FOV, live KF HUD & error plot"
    )
    parser.add_argument("--q-pos", type=float, default=1e-5)
    parser.add_argument("--q-vel", type=float, default=5e-4)
    parser.add_argument("--q-bias", type=float, default=1e-7)
    parser.add_argument("--r-enc", type=float, default=2e-4)
    parser.add_argument("--r-cam", type=float, default=5e-5)
    parser.add_argument("--enc-bias", type=float, default=0.06, help="Synthetic encoder bias in rad")
    parser.add_argument("--enc-noise", type=float, default=0.008, help="Encoder noise amplitude in rad")
    parser.add_argument("--cam-noise", type=float, default=0.006, help="Camera measurement std dev in rad")
    parser.add_argument("--cam-latency-ms", type=float, default=100.0, help="Camera delay in ms")
    parser.add_argument("--cam-dropout", type=float, default=0.15, help="Camera dropout probability [0..1]")
    parser.add_argument("--cam-rate-hz", type=float, default=15.0)
    args = parser.parse_args()

    model = mujoco.MjModel.from_xml_path(str(MODEL_PATH))
    data = mujoco.MjData(model)

    mocap_enc = model.body("vis_encoder").mocapid[0]
    mocap_cam = model.body("vis_camera").mocapid[0]
    mocap_kf = model.body("vis_kalman").mocapid[0]
    cam_origin = model.body("ext_camera_body").pos.copy() - np.array([0.0, 0.0, 0.07])

    plc = TwinCatPlcSim()
    for ax in plc.fb_axis:
        ax.encoder_bias = args.enc_bias
        ax.noise_amp = args.enc_noise
    for kf in plc.fb_kalman:
        kf.q_pos = args.q_pos
        kf.q_vel = args.q_vel
        kf.q_bias = args.q_bias
        kf.r_enc = args.r_enc
        kf.r_cam = args.r_cam

    state = {
        "preset_idx": 0,
        "preset_name": "default",
        "cam_latency_ms": args.cam_latency_ms,
        "reset_req": False,
    }
    stats = {"enc": [], "cam": [], "kf": []}
    err_hist = {
        "enc": collections.deque(maxlen=PLOT_WINDOW),
        "cam": collections.deque(maxlen=PLOT_WINDOW),
        "kf": collections.deque(maxlen=PLOT_WINDOW),
    }

    def on_key(keycode: int) -> None:
        kf0, kf1 = plc.fb_kalman[0], plc.fb_kalman[1]
        if keycode == ord("1"):
            kf0.r_cam = kf1.r_cam = max(1e-7, kf0.r_cam / 2.0)
            state["preset_name"] = "custom"
        elif keycode == ord("2"):
            kf0.r_cam = kf1.r_cam = min(1e-1, kf0.r_cam * 2.0)
            state["preset_name"] = "custom"
        elif keycode == ord("3"):
            kf0.r_enc = kf1.r_enc = max(1e-7, kf0.r_enc / 2.0)
            state["preset_name"] = "custom"
        elif keycode == ord("4"):
            kf0.r_enc = kf1.r_enc = min(1e-1, kf0.r_enc * 2.0)
            state["preset_name"] = "custom"
        elif keycode == ord("5"):
            kf0.q_bias = kf1.q_bias = max(1e-9, kf0.q_bias / 3.0)
            state["preset_name"] = "custom"
        elif keycode == ord("6"):
            kf0.q_bias = kf1.q_bias = min(1e-3, kf0.q_bias * 3.0)
            state["preset_name"] = "custom"
        elif keycode == ord("7"):
            state["cam_latency_ms"] = max(0.0, state["cam_latency_ms"] - 20.0)
        elif keycode == ord("8"):
            state["cam_latency_ms"] = min(400.0, state["cam_latency_ms"] + 20.0)
        elif keycode == ord(" "):
            state["preset_idx"] = (state["preset_idx"] + 1) % len(PRESETS)
            name, qp, qv, qb, re_, rc = PRESETS[state["preset_idx"]]
            state["preset_name"] = name
            for kf in plc.fb_kalman:
                kf.q_pos, kf.q_vel, kf.q_bias, kf.r_enc, kf.r_cam = qp, qv, qb, re_, rc
        elif keycode in (ord("R"), ord("r")):
            state["reset_req"] = True

    rng = np.random.default_rng(7)
    cam_queue: collections.deque = collections.deque()
    cam_seq = 0
    last_cam_meas = [0.0, 0.0]
    last_cam_status = "WAITING"
    last_cam_uv = (0.0, 0.0)
    last_cam_gen = 0.0

    seq = 1
    plc.write_command(RosCommand(sequence=seq, heartbeat=seq, enable=True, requested_state=SystemState.READY))
    plc.step_ms(20)

    fig = create_error_figure()
    t0 = time.perf_counter()
    print(__doc__)

    with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
        while viewer.is_running():
            now = time.perf_counter()
            t = now - t0

            if state["reset_req"]:
                state["reset_req"] = False
                for kf in plc.fb_kalman:
                    kf.call(dt=0.002, encoder_pos=0.0, cam_pos=0.0, cam_valid=False, cam_frame_seq=0, reset=True)
                for k in ("enc", "cam", "kf"):
                    stats[k].clear()
                    err_hist[k].clear()

            # Smooth sinusoidal target inside camera FOV
            target = [0.55 * math.sin(0.55 * t) + 0.15, 0.55 * math.sin(0.9 * t)]
            true_pos = plc.fb_axis[0].state.actual_position, plc.fb_axis[1].state.actual_position
            true_ee = fk(*true_pos)

            # Check camera FOV bounds & generate delayed noisy camera frame
            half_x = (cam_origin[2] - 0.10) * math.tan(math.radians(52.0 * 0.5)) * 1.333
            half_y = (cam_origin[2] - 0.10) * math.tan(math.radians(52.0 * 0.5))
            u = (true_ee[0] - cam_origin[0]) / max(half_x, 1e-6)
            v = (true_ee[1] - cam_origin[1]) / max(half_y, 1e-6)
            in_fov = abs(u) <= 1.0 and abs(v) <= 1.0

            if (now - last_cam_gen) >= (1.0 / args.cam_rate_hz):
                last_cam_gen = now
                if not in_fov:
                    last_cam_status = "OUT_OF_FOV"
                elif rng.random() < args.cam_dropout:
                    last_cam_status = "DROPPED"
                else:
                    cam_seq += 1
                    meas = [
                        true_pos[0] + float(rng.normal(0.0, args.cam_noise)),
                        true_pos[1] + float(rng.normal(0.0, args.cam_noise)),
                    ]
                    deliver_t = now + (state["cam_latency_ms"] / 1000.0)
                    cam_queue.append((deliver_t, cam_seq, meas, (u, v)))
                    last_cam_status = "IN_FOV"

            cam_corr = CameraCorrection(valid=False)
            while cam_queue and cam_queue[0][0] <= now:
                _, cseq, meas, uv = cam_queue.popleft()
                last_cam_meas = meas
                last_cam_uv = uv
                cam_corr = CameraCorrection(
                    valid=True,
                    frame_sequence=cseq,
                    timestamp_sec=t,
                    measured_position=meas,
                    measurement_std_dev=args.cam_noise,
                )

            seq += 1
            plc.write_command(
                RosCommand(
                    sequence=seq,
                    heartbeat=seq,
                    enable=True,
                    requested_state=SystemState.RUNNING,
                    target_position=target,
                    camera_correction=cam_corr,
                )
            )
            status = plc.step_ms(10)

            enc_q = [ax.state.encoder_position for ax in plc.fb_axis]
            kf_q = status.estimated_position
            true_q = status.actual_position

            ee_true = fk(true_q[0], true_q[1])
            ee_enc = fk(enc_q[0], enc_q[1])
            ee_cam = fk(last_cam_meas[0], last_cam_meas[1])
            ee_kf = fk(kf_q[0], kf_q[1])

            # Normalized tip position error (% of max reach L1 + L2 = 0.80 m)
            enc_err_pct = 100.0 * float(np.linalg.norm(ee_enc[:2] - ee_true[:2])) / MAX_REACH_M
            cam_err_pct = 100.0 * float(np.linalg.norm(ee_cam[:2] - ee_true[:2])) / MAX_REACH_M
            kf_err_pct = 100.0 * float(np.linalg.norm(ee_kf[:2] - ee_true[:2])) / MAX_REACH_M
            err_hist["enc"].append(enc_err_pct)
            err_hist["cam"].append(cam_err_pct)
            err_hist["kf"].append(kf_err_pct)

            # Rolling joint-1 RMSE
            stats["enc"].append((enc_q[0] - true_q[0]) ** 2)
            stats["cam"].append((last_cam_meas[0] - true_q[0]) ** 2)
            stats["kf"].append((kf_q[0] - true_q[0]) ** 2)

            # Update arm and 3 ghost markers
            data.qpos[0], data.qpos[1] = true_q[0], true_q[1]
            data.qvel[0], data.qvel[1] = status.actual_velocity[0], status.actual_velocity[1]
            data.mocap_pos[mocap_enc] = ee_enc
            data.mocap_pos[mocap_cam] = ee_cam
            data.mocap_pos[mocap_kf] = ee_kf
            mujoco.mj_forward(model, data)

            # Draw 2D workspace grid, camera FOV frustum & active sight ray
            viewer.user_scn.ngeom = 0
            draw_workspace_grid(viewer.user_scn, half_size=1.0, step=0.2, z_grid=0.002)
            draw_camera_fov(viewer.user_scn, cam_origin, fov_y_deg=52.0, aspect=1.333, z_plane=0.10)
            if last_cam_status == "IN_FOV":
                add_segment(viewer.user_scn, cam_origin, ee_cam, [1.0, 0.92, 0.1, 0.85], width=0.004)

            # Update live KF parameters & position readout overlay INSIDE the viewer
            kf0 = plc.fb_kalman[0]
            enc_rmse = math.sqrt(sum(stats["enc"][-200:]) / max(1, len(stats["enc"][-200:])))
            cam_rmse = math.sqrt(sum(stats["cam"][-200:]) / max(1, len(stats["cam"][-200:])))
            kf_rmse = math.sqrt(sum(stats["kf"][-200:]) / max(1, len(stats["kf"][-200:])))

            param_labels = (
                "KF Preset\n"
                "q_pos\n"
                "q_vel\n"
                "q_bias  [5/6]\n"
                "r_enc   [3/4]\n"
                "r_cam   [1/2]\n"
                "cam_dly [7/8]\n"
                "dropout"
            )
            param_values = (
                f"{state['preset_name']}  [Space/R]\n"
                f"{kf0.q_pos:.2e}\n"
                f"{kf0.q_vel:.2e}\n"
                f"{kf0.q_bias:.2e}\n"
                f"{kf0.r_enc:.2e}\n"
                f"{kf0.r_cam:.2e}\n"
                f"{state['cam_latency_ms']:.0f} ms\n"
                f"{args.cam_dropout * 100:.0f} %"
            )

            pos_labels = (
                "Camera\n"
                "True XY (Red)\n"
                "Enc  XY (Org)\n"
                "Cam  XY (Yel)\n"
                "KF   XY (Grn)\n"
                "Norm Err %\n"
                "J1 RMSE (rad)\n"
                "Bias est/true"
            )
            pos_values = (
                f"{last_cam_status}  uv=({last_cam_uv[0]:+.2f},{last_cam_uv[1]:+.2f})\n"
                f"({ee_true[0]:+.3f}, {ee_true[1]:+.3f}) m\n"
                f"({ee_enc[0]:+.3f}, {ee_enc[1]:+.3f}) m\n"
                f"({ee_cam[0]:+.3f}, {ee_cam[1]:+.3f}) m\n"
                f"({ee_kf[0]:+.3f}, {ee_kf[1]:+.3f}) m\n"
                f"enc={enc_err_pct:4.1f}%  cam={cam_err_pct:4.1f}%  kf={kf_err_pct:4.1f}%\n"
                f"enc={enc_rmse:.4f}  cam={cam_rmse:.4f}  kf={kf_rmse:.4f}\n"
                f"{kf0.est_bias:+.4f} / {args.enc_bias:+.4f} rad"
            )

            viewer.set_texts([
                (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_TOPLEFT, param_labels, param_values),
                (mujoco.mjtFontScale.mjFONTSCALE_100, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, pos_labels, pos_values),
            ])

            # Update live normalized tip-error graph inside the bottom-right corner
            update_error_figure(fig, err_hist["enc"], err_hist["cam"], err_hist["kf"])
            vp = viewer.viewport
            fig_w = max(240, int(vp.width * 0.34))
            fig_h = max(160, int(vp.height * 0.28))
            fig_rect = mujoco.MjrRect(vp.width - fig_w - 10, 10, fig_w, fig_h)
            viewer.set_figures([(fig_rect, fig)])

            viewer.sync()
            time.sleep(0.01)


if __name__ == "__main__":
    main()
