# ADR 0001: ROS 2 Jazzy + Gazebo Harmonic

- **Status:** accepted (2026-12-03)
- **Context:** the stack must be long-term supported, match what industry and Nav2 target, and run on a CPU-only laptop (i5-10310U, Intel UHD) inside WSL2.
- **Decision:** ROS 2 **Jazzy Jalisco** (LTS, supported until May 2029) with **Gazebo Harmonic**, its officially paired simulator, installed through `ros_gz` vendor packages.
- **Alternatives:**
  - Humble + Classic Gazebo: Classic Gazebo has reached end of life.
  - Rolling: an unstable API.
  - Isaac Sim: needs an NVIDIA RTX GPU.
- **Consequences:**
  - Up-to-date Nav2, ros2_control and slam_toolbox.
  - Gazebo renders through WSLg D3D12 on Intel UHD. Measured: headless real-time factor 0.97×, GUI about 94 % on `shapes.sdf`.
  - Heavy benchmarks run headless (`gz sim -s`).
