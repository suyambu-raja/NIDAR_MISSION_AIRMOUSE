# Task 27 Final Deployment & Readiness Report

> **Flight Readiness Statement:** This repository delivers verified **ground-station Web GCS software and simulation deployment packaging**, **NOT 100% physical flight readiness**. Physical Raspberry Pi 5 (8GB), Hailo-8L, MLX90640, Pixhawk 6C / PM02 / DShot600 ESC, 433 MHz SiK radio, and optional ROS 2 sensor validation remain **pending physical hardware arrival and bench tests**.

---

## 1. Environment & Dependency Separation
1. **Windows Ground-Station Laptop (`SIMULATION` / Ground Telemetry):**
   - Requirements: `deployment/requirements/requirements-windows-gcs.txt` (verified on Python `3.13.8`, headless OpenCV `opencv-python-headless==5.1.0.95`, `aiohttp==3.14.5`, `numpy==2.5.5`, `psutil==7.2.2`, `pymavlink==2.4.50`, `pyserial==3.5`, `PyYAML==6.0.4`).
   - Startup: `.\scripts\start_nidar_gcs.ps1` (default `SIMULATION`, `127.0.0.1:8080`, `allow_physical_commands: false`).
   - Offline staging: `.\deployment\windows\install_windows_offline.ps1` after downloading `.whl` packages to `deployment\wheelhouse\windows\`.
2. **Raspberry Pi 5 (8GB ARM64) Onboard Target:**
   - Target OS: **Ubuntu 22.04 LTS ARM64 (`aarch64`) + ROS 2 Humble (`Python 3.10`)** natively via native `apt`, or **Raspberry Pi OS Bookworm 64-bit** + Docker (`docker-compose.yml`).
   - Requirements: `deployment/requirements/requirements-rpi5-arm64.txt` (excludes Windows/NVIDIA/Jetson/CUDA/`PySide6` and conflicting GUI `opencv-python`).
   - Setup/Run: `deployment/raspberry_pi/prepare_rpi5_env.sh`, `start_rpi5_gcs.sh`, `stop_rpi5_gcs.sh`, and `deployment/diagnostics/rpi5_preflight_diag.py`.
3. **Development & Testing Environment:** `deployment/requirements/requirements-windows-dev.txt` (adds `pytest==9.2.0`, `pytest-asyncio==1.5.0`).
4. **Optional Legacy Desktop GUI:** `deployment/requirements/requirements-legacy-desktop.txt` (`PySide6>=6.6.0` kept isolated in a separate optional venv).

---

## 2. Docker & Offline Deployment Audit
- Hardened `docker-compose.yml` (`nidar_gcs` service): switched default bind from `0.0.0.0` to `${NIDAR_GCS_HOST:-127.0.0.1}`, mounted persistent `./NIDAR-AIR-Mouse-GCS/logs`, mounted `nidar_install` overlay read-only, and sourced `/opt/ros/humble/setup.bash` + workspace overlay if built.
- Added `deployment/config/Dockerfile.gcs` for standalone web-GCS execution without ROS 2 dependencies or NVIDIA CUDA extras.
- Verified **100% offline runtime capability**: blocking all non-loopback sockets confirmed zero outbound external CDN/font/API calls across all 6 views, WebSocket telemetry, mission logging, exports, and replay.
- **Offline Installation Package vs. Complete Wheelhouse:** `deployment/nidar_gcs_source_bundle.zip` packages clean source, templates, scripts, docs, manifests, model inventory, and `SHA256SUMS.txt` (excluding `.venv`, `__pycache__`, `.pytest_cache`, `logs/`, `*.db`, and `.env` secrets). Pre-downloaded `.whl` binaries (`win_amd64` / `aarch64`), `apt` ROS/Hailo packages, and `yolov8n.hef` remain excluded and documented in `deployment/wheelhouse/WHEELHOUSE_STATUS.md`.

---

## 3. Model, Thermal, DB & Hardware Handoff Summary
- **Hailo-8L Model Inventory (`deployment/models/model_manifest.json`):** `yolov8n.hef` (`640x640`, COCO `class_id=0`) is documented with `validation_status: "MISSING_UNVERIFIED"` (`sha256: null`). Obtain `/usr/share/hailo-models/yolov8n_h8l.hef` via `hailo-all` or compile using `scripts/convert_yolov8_to_hailo_hef.sh`.
- **MLX90640 (`32×24` I2C `0x33` @ `8Hz`):** Candidate-only thermal detector (`confirmed_human=False`) implemented in `mlx90640_thermal.py`; physical I2C/thermal calibration pending Pi 5 arrival.
- **Pixhawk 6C & SiK RF Handoff (`docs/HARDWARE_INTEGRATION_HANDOFF.md`):** Documents `ReadOnlyAirsideTelemetryAdapter`, port ownership conflict (`$N1` vs binary MAVLink cannot share `/dev/ttyUSB0`), and missing standalone air-side SiK daemon pending ROS/hardware topology sign-off.
- **Unresolved Coordinate Discrepancy:** GCS `20m × 20m` (`2.5m` sectors) vs onboard ROS 2 `corridor_classifier` (`1.0m` cells) remains preserved and documented (`grid_discrepancy_note`).
- **SQLite Backup & Restore (`deployment/scripts/db_backup_restore.py`):** Verified hot backup, `PRAGMA integrity_check`, and restoration on isolated temporary databases (`v3` schema).

---

## 4. Verification & Endurance Status
- **Extended Simulation Endurance:** Controlled sustained offline runtime check (`test_task27_runtime_offline_and_sustained_simulation_check`) executed for **`>= 10.0s`** (`20.07s` total module duration) inside automated pytest verification with non-loopback sockets blocked, `0` critical delivery failures, and bounded memory growth; full continuous `>= 10 minute` (`600s+`) hardware/SITL endurance testing remains **pending**.
- **Interactive Browser Testing:** Headless HTTP/WS routing and Node.js VM DOM/canvas tests passed; manual live desktop Chrome verification checklist is documented in `docs/FINAL_TESTING_CHECKLIST.md`.
