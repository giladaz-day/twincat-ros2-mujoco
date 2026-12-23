# ROS 2 Jazzy + MuJoCo Simulation Portfolio (`ros2_mujoco_sim`)

Companion simulation, perception, estimation, and analysis workspace for the Beckhoff **C6030-0060** TwinCAT RT project ([../twincat_rt](../twincat_rt)), based on [example-projects.md](../example-projects.md).

## Role Split

- **TwinCAT (C6030-0060)**: real-time loops, state machine, watchdog, limits, trajectory interpolation, fast encoder Kalman filter, final safety decisions.
- **ROS 2 + MuJoCo (Dell Latitude 5440, WSL2)**: physics simulation, trajectory planning, synthetic camera & LiDAR, slow camera Kalman correction, logging, plots, and acceptance tests.

## Folder Layout

```text
ros2_mujoco_sim/
├─ config/
│  ├─ ads_config.yaml          # AMS NetID, port, symbol names, mock mode toggle
│  ├─ arm_2dof.yaml            # 2DOF link lengths, limits, controller gains
│  └─ kalman_params.yaml       # Noise, bias, latency & dropout settings
├─ mujoco/
│  ├─ models/
│  │  ├─ arm_2dof.xml          # 2DOF planar arm with end-effector marker
│  │  └─ arm_2dof_lidar.xml    # Scene with movable obstacle for LiDAR tests
│  └─ scripts/
│     └─ view_arm.py           # Quick interactive viewer for the 2DOF model
├─ ros2_ws/
│  └─ src/
│     ├─ ads_bridge/           # Project 0: ADS heartbeat, latency/jitter + shared bridge
│     ├─ arm_2dof_sim/         # Project 1: MuJoCo 2DOF arm + 5-pose acceptance demo
│     ├─ digital_twin_sync/    # Project 2: TwinCAT digital twin + watchdog safe-stop test
│     ├─ kalman_fusion/        # Project 3: Dual-source Kalman (fast enc + slow cam)
│     ├─ lidar_safety/         # Project 4: Synthetic 2D LiDAR + slowdown/stop scenarios
│     ├─ vision_servo/         # Project 5: External marker camera outer-loop correction
│     └─ calibration_budget/   # Project 6: 30-cycle repeatability & error budget
└─ results/                    # Generated CSV logs, plots & acceptance summaries
```

## Portfolio Execution Order

| # | Package | Goal | Acceptance Metric |
|---:|---|---|---|
| 0 | `ads_bridge` | Heartbeat & round-trip latency @ 10/50/100/250 Hz | 10 min run, 0 sequence loss; mean, p95, p99, max reported |
| 1 | `arm_2dof_sim` | 2DOF planar arm, pos/vel control, limits, E-stop | 5 poses without limit violation; settling time & overshoot logged |
| 2 | `digital_twin_sync` | ROS plans, TwinCAT enforces limits/watchdog, MuJoCo visualizes | Watchdog triggers safe stop when ROS heartbeat stops |
| 3 | `kalman_fusion` | Fast encoder + delayed/noisy camera with dropouts | Kalman RMSE beats encoder-only & camera-only @ 80–150 ms delay |
| 4 | `lidar_safety` | Synthetic 2D LaserScan & obstacle safety requests | 3 obstacle scenarios with 0 contact; reaction time & stop dist logged |
| 5 | `vision_servo` | Marker-based outer-loop position correction | Lower final tip error with camera than without, no oscillation |
| 6 | `calibration_budget` | Offset, backlash, noise & thermal drift error budget | 30 repeated cycles; mean, std, max error & dominant source report |

## Quick Start (WSL2 / Ubuntu 24.04 + ROS 2 Jazzy)

See [wsl_setup.md](wsl_setup.md) for full setup instructions.

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash

# Project 0 (starts in mock/loopback mode by default; flip mock_mode: false for real C6030)
ros2 run ads_bridge heartbeat_node --ros-args -p rate_hz:=100.0 -p duration_sec:=10.0 -p mock_mode:=true
```
