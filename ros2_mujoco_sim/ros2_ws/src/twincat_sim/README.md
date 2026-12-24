# `twincat_sim` — Pure-Python TwinCAT 3 Behavioral Twin

Run and tune the exact same logic as [`twincat_rt/MotionRT`](../../../../twincat_rt/MotionRT) **without** a Beckhoff C6030-0060 connected.

## What Matches TwinCAT

| TwinCAT Source | Python Port | Schedule / Role |
|---|---|---|
| `GVL_Config.TcGVL` | `config.py` | Limits, watchdog (250 ms), LiDAR thresholds, fault codes |
| `E_SystemState` / `ST_*` | `types.py` | Exact command/status/diagnostic structs |
| `FB_StateMachine.TcPOU` | `state_machine.py` | `INIT -> DISABLED -> READY -> RUNNING -> STOPPING -> READY`, `FAULT` reset |
| `FB_Watchdog.TcPOU` | `watchdog.py` | Heartbeat edge tracker & timeout |
| `FB_AxisVirtual.TcPOU` | `axis_virtual.py` | 32-bit LCG encoder noise, bias, PD loop, limits |
| `FB_TrajectoryInterpolator.TcPOU` | `trajectory_interpolator.py` | Stopping-distance-limited velocity ramp + `vel_scale` |
| `FB_LimitChecker.TcPOU` | `limit_checker.py` | Position, velocity, jump, and tracking error faults |
| `FB_KalmanAxis.TcPOU` | `kalman_axis.py` | 3-state `[pos, vel, bias]` fast encoder + slow camera gate |
| `FB_AdsInterface.TcPOU` | `ads_interface.py` | Sequence echo, drop/duplicate counters |
| `FB_Diagnostics.TcPOU` | `diagnostics.py` | Max tracking error, fault timestamp latch |
| `MAIN.TcPOU` | `plc_runtime.py` | `PlcTask` (1 ms), `KalmanTask` (2 ms), `CommsTask` (10 ms), `SlowTask` (100 ms) |

## Usage

### Standalone scenario suite (no ROS 2 or PLC required)
```bash
PYTHONPATH=ros2_mujoco_sim/ros2_ws/src/twincat_sim python -m twincat_sim.sim_runner
```

### Inside ROS 2
```bash
ros2 run twincat_sim run_scenarios
```

### Through `ads_bridge` (`mock_mode:=true`)
`TwinCatAdsClient` automatically uses `TwinCatPlcSim` whenever `mock_mode=True` and `twincat_sim` is importable, so Projects 0–6 exercise the real state machine, watchdog, limits, interpolator, and Kalman filter before switching to hardware (`mock_mode=False`).
