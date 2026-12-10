# Task 26 Final Software Validation Summary

- **Environment:** Windows development host, Python `3.13.8` in project-local `.venv`, `aiohttp` (`3.14.5`) web GCS on `127.0.0.1:8080`, SQLite schema `v3`.
- **Integration Checker (`scripts/check_gcs_integration.py`):** `24/24` passed.
- **Automated Pytest Suite (non-PySide6):** `127 passed, 0 failed, 1 skipped` (`42.07s`).
  - `3` legacy desktop UI test files (`test_safety_manager.py`, `test_simulation_integration.py`, `test_state_machine.py`) require optional `PySide6` (`3` collection errors); non-Qt headless equivalents were added in `NIDAR-AIR-Mouse-GCS/tests/test_task26_system_qa.py`.
  - ArduPilot SITL (`test_task09_e2e_simulation.py::test_ardupilot_sitl_live_mission_validation`) remains explicitly `SKIPPED` (`sim_vehicle.py` / `arducopter` unavailable on Windows).
- **Queue & RF Conflation Fix:** Separated intentional drop-oldest camera frame ring-buffer evictions (`ws_dropped_video_frames`) from RF/command/telemetry queue drops (`rf_dropped_tx_packets`), gated simulated video encoding when `client_count == 0`, and protected `SAFETY_ALERT`, `SURVIVOR_DETECTED`, `SURVIVOR_UPDATE`, `COMMAND_ACK`, and `MISSION_STATUS` against non-critical log overflow (`critical_delivery_failures` tracked explicitly).
- **Benchmark (`127.0.0.1:8080`, `SIMULATION`):**
  - Idle `0` WS clients (`2.0s`): `ws_dropped_video_frames = 0`, `rf_dropped_tx_packets = 0`.
  - Active mission (`~3.8s`): `simulated_throughput_bps = 40100.8`, `packets_received = 136`, `rf_dropped_tx_packets = 0`, `critical_delivery_failures = 0`, `queue_depth = 2`, replay `/snapshot` p50 `4.22 ms` (max `28.2 ms`), RSS `59.81 MB -> 68.70 MB`.
  - Multi-cycle sustained test (`test_sustained_simulation_endurance_and_repeated_cycles`): `>= 5.0s` executed across `2` full mission cycles with clean survivor resets and shutdown.
- **Security & Offline Controls:** Added HTTP response headers (`X-Content-Type-Options: nosniff`, `X-Frame-Options: SAMEORIGIN`, `Referrer-Policy: no-referrer`, `Cache-Control: no-store` on `/api/`), enforced Token/Origin/Rate/Size/Validation checks, and verified zero external CDN links in `NIDAR-AIR-Mouse-GCS/frontend/`.
- **Hardware Boundaries:** All physical hardware interfaces (Pixhawk 6C, PM02, T-Motor ESC, 6S battery, 433 MHz SiK radio, Raspberry Pi 5 onboard, Hailo-8L, MLX90640, and optional unconfirmed sensors) remain **not physically verified**.
