# Software Test Report (**PRE-HARDWARE RELEASE**)

## Automated Regression Suites (Local Development Host)
- **ROS 2 Backend Suite** (`src/backend`): **185 passed, 3 skipped** (3 skipped pending physical Hailo-8L, LiDAR/optical flow/SLAM loop closure, and Pixhawk 6C / T-Motor ESC).
- **Task 09 E2E Simulation Suite** (`NIDAR-AIR-Mouse-GCS/tests/test_task09_e2e_simulation.py`): **3 passed, 1 skipped** (1 skipped: ArduPilot SITL not installed on local Windows host).
- **Pixhawk Parameter Validation** (`config/ardupilot_params.param`): **21 parameters** syntax-validated (`ARMING_CHECK=1`, `BATT_MONITOR=4`, `EK3_ENABLE=1`).
- **MAVROS Bridge Compatibility** (`src/backend/mavros_bridge/test_mavros_bridge.py`): **11 passed**.
- **Read-Only Hardware Verifier** (`scripts/verify_hardware_sensors.py`): Executed cleanly; reported all physical devices `DISCONNECTED` and `flight_ready: false`.
