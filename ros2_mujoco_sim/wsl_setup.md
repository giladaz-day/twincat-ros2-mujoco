# WSL2 + ROS 2 Jazzy + MuJoCo Setup

Recommended environment on the **Dell Latitude 5440**:

1. **WSL2** with Ubuntu 24.04 LTS.
2. **ROS 2 Jazzy Jalisco** (`ros-jazzy-desktop`).
3. **Python dependencies**:
   ```bash
   pip install --break-system-packages mujoco pyads numpy matplotlib pyyaml
   ```
4. **Build the workspace**:
   ```bash
   cd /mnt/c/Dev/ros2_mujoco_sim/ros2_ws
   colcon build --symlink-install
   source install/setup.bash
   ```
5. **Connecting to the real C6030-0060**:
   - Add an ADS route between the WSL2/Windows host and the C6030-0060 in TwinCAT XAE.
   - Set `target_net_id` and `mock_mode: false` in `../config/ads_config.yaml`.
