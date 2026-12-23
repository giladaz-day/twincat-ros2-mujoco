# TwinCAT 3 RT Project — C6030-0060 (`MotionRT`)

Real-time PLC project for the Beckhoff **C6030-0060**, based on [twincat-project-spec.md](../twincat-project-spec.md).

## Architecture & Design Constraints

- **PLC license only** — no NC axes, no MoveIt inside TwinCAT, no ROS on the C6030.
- **ADS interface** — `GVL_Interface.stCommand` (written by ROS 2) and `GVL_Interface.stStatus` (read by ROS 2).
- **Safety ownership** — TwinCAT owns limits, state machine, watchdog, and safe stop.
- **Virtual axes first** — `FB_AxisVirtual` simulates 2 axes with encoder noise and bias; swap for EtherCAT drives in phase 6.

## Project Structure

```text
twincat_rt/
├─ C6030_MotionRT.sln
├─ C6030_MotionRT.tsproj
├─ MotionRT/
│  ├─ MotionRT.plcproj
│  ├─ DUTs/
│  │  ├─ E_SystemState.TcDUT
│  │  ├─ ST_AxisCommand.TcDUT
│  │  ├─ ST_AxisState.TcDUT
│  │  ├─ ST_CameraCorrection.TcDUT
│  │  ├─ ST_Diagnostics.TcDUT
│  │  ├─ ST_LidarSafety.TcDUT
│  │  ├─ ST_RosCommand.TcDUT
│  │  ├─ ST_RosStatus.TcDUT
│  │  └─ ST_TrajectoryPoint.TcDUT
│  ├─ GVLs/
│  │  ├─ GVL_Config.TcGVL
│  │  ├─ GVL_Diagnostics.TcGVL
│  │  └─ GVL_Interface.TcGVL
│  ├─ POUs/
│  │  ├─ MAIN.TcPOU
│  │  ├─ FB_AdsInterface.TcPOU
│  │  ├─ FB_AxisVirtual.TcPOU
│  │  ├─ FB_Diagnostics.TcPOU
│  │  ├─ FB_KalmanAxis.TcPOU
│  │  ├─ FB_LimitChecker.TcPOU
│  │  ├─ FB_StateMachine.TcPOU
│  │  ├─ FB_TrajectoryInterpolator.TcPOU
│  │  └─ FB_Watchdog.TcPOU
│  └─ Tasks/
│     ├─ PlcTask.TcTTO      (1 ms)
│     ├─ KalmanTask.TcTTO   (2 ms)
│     ├─ CommsTask.TcTTO    (10 ms)
│     └─ SlowTask.TcTTO     (100 ms)
```

## Task Rates

| Task | Cycle Time | Responsibility |
|---|---:|---|
| `PlcTask` | 1 ms | State machine, watchdog, limit checks, trajectory interpolation, virtual axes |
| `KalmanTask` | 2 ms | Encoder-rate Kalman prediction & update (`[position, velocity, bias]`) |
| `CommsTask` | 10 ms | ADS command validation, sequence echo, status preparation |
| `SlowTask` | 100 ms | Diagnostics, statistics, fault/event snapshot |

> Measure CPU load and jitter on the C6030-0060 before increasing task rates.

## Build Phases

1. **Comms only**: `GVL_Interface` command/status, heartbeat, sequence echo, latency/jitter test.
2. **Safety & virtual axes**: `FB_StateMachine`, `FB_Watchdog` (250 ms timeout), 2× `FB_AxisVirtual` with limits.
3. **Trajectory**: `FB_TrajectoryInterpolator` with velocity/acceleration/jerk limits.
4. **Kalman**: `FB_KalmanAxis` prediction/update + delayed camera correction.
5. **Environmental safety**: LiDAR minimum distance input from ROS → slowdown/stop in TwinCAT.
6. **Real hardware (later)**: Replace `FB_AxisVirtual` with EtherCAT drive interface while keeping the same ADS contract.

## Opening in TwinCAT XAE

1. Open `C6030_MotionRT.sln` in TwinCAT XAE (Visual Studio).
2. In **SYSTEM → Choose Target**, select your `C6030-0060` (or `Local` for initial testing).
3. Verify no NC license is requested under **SYSTEM → License**.
4. Build the PLC project, assign task priorities/core affinities if needed, activate configuration, and switch to Run Mode.
5. Update `ros2_mujoco_sim/config/ads_config.yaml` with the target AMS NetID and PLC port (`851`).
