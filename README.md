# TwinCAT C6030-0060 + ROS 2 Jazzy + MuJoCo

Monorepo containing both the real-time Beckhoff TwinCAT 3 PLC project and the ROS 2 Jazzy + MuJoCo simulation portfolio (Projects 0–6).

Keeping both projects in one repository ensures the shared ADS interface (`GVL_Interface.stCommand` / `stStatus`) stays synchronized across PRs and CI checks.

## Layout

| Path | Description |
|---|---|
| [`twincat_rt/`](twincat_rt) | TwinCAT 3 RT PLC project for C6030-0060 (PLC only, no NC dependency) |
| [`ros2_mujoco_sim/`](ros2_mujoco_sim) | ROS 2 Jazzy workspace, MuJoCo 2DOF arm models, configs, and Projects 0–6 |
| [`twincat-project-spec.md`](twincat-project-spec.md) | TwinCAT architecture specification |
| [`example-projects.md`](example-projects.md) | Portfolio roadmap & acceptance criteria |

## CI/CD

- **CI** ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) runs on every push and pull request to `main`:
  - Validates all TwinCAT XML artifacts (`.tsproj`, `.plcproj`, `.TcDUT`, `.TcGVL`, `.TcPOU`, `.TcTTO`) and checks for duplicate GUIDs.
  - Validates MuJoCo XML models and ROS 2 `package.xml` manifests.
  - Lints Python code with `ruff`, compiles all `.py` files, and runs smoke tests for `kalman_fusion`, `vision_servo`, and `calibration_budget`.
  - Builds the ROS 2 workspace inside `ros:jazzy` with `colcon build`.
- **CD / Releases** ([`.github/workflows/release.yml`](.github/workflows/release.yml)) triggers on version tags (`v*.*.*`) and attaches clean release archives for both `twincat_rt` and `ros2_mujoco_sim`.

## Workflow

1. Create a feature branch from `main` (e.g. `feat/project0-plots` or `fix/watchdog-timeout`).
2. Make changes and open a Pull Request — CI must pass before merging.
3. Tag releases with `git tag v0.1.0 && git push origin v0.1.0` to trigger a GitHub Release.
