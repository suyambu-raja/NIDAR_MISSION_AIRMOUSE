# TASK 34 — NIDAR AIRMOUSE FINAL OFFLINE DEPLOYMENT, DEPENDENCY LOCKING AND AI MODEL PREPARATION REPORT

**Date:** 2026-12-10  
**Project:** NIDAR Mission 2 — AirMouse (Team HANTRAMANAV)  
**Verified Development Environment:** Windows 11 x86_64, Python `3.13.8`, project-local `.venv`, `http://127.0.0.1:8080`, SQLite schema v5  

> **Deployment Readiness Classification:**  
> - **Clean Transferable Source & Configuration Deployment Package:** **COMPLETE (VERIFIED)**  
> - **Offline Runtime Execution (within `.venv` / staged runtime):** **VERIFIED** (`127.0.0.1` loopback HTTP/WebSocket, zero CDN/external network calls)  
> - **Complete Offline Windows Wheelhouse Installer (`--no-index`):** **`BLOCKED`** (sandbox network disabled and local pip cache lacks `cp313-win_amd64` GCS wheels; exact 17-package lock provided)  
> - **Raspberry Pi 5 ARM64 Target & Hailo-8L HEF Hardware Execution:** **`PENDING / UNVERIFIED ON TARGET HARDWARE`**

---

## 1. Windows Dependency Audit & Locked Manifest (`Python 3.13.8`, `win_amd64`)

Derived from direct imports across `NIDAR-AIR-Mouse-GCS/` (`aiohttp`, `asyncio`, `numpy`, `cv2`, `serial`, `pymavlink`, `psutil`, `yaml`, `sqlite3`) and `.venv` package closure (`deployment/requirements/requirements-windows-gcs.lock.txt`):

| Role | Package | Locked Version | Notes |
| --- | --- | --- | --- |
| Direct Runtime | `aiohttp` | `3.14.5` | Compiled Cython (`cp313-win_amd64`) |
| Direct Runtime | `numpy` | `2.5.5` | Compiled C/SIMD (`cp313-win_amd64`) |
| Direct Runtime | `opencv-python-headless` | `5.1.0.95` | Headless only (`opencv-python` excluded) |
| Direct Runtime | `psutil` | `7.2.2` | Compiled C (`cp313-win_amd64`) |
| Direct Runtime | `pymavlink` | `2.4.50` | MAVLink v2 dialects |
| Direct Runtime | `pyserial` | `3.5` | Pure Python |
| Direct Runtime | `PyYAML` | `6.0.4` | Safe YAML parsing |
| Transitive Closure | `aiohappyeyeballs` | `2.7.1` | Required by `aiohttp` |
| Transitive Closure | `aiosignal` | `1.4.0` | Required by `aiohttp` |
| Transitive Closure | `attrs` | `26.1.0` | Required by `aiohttp` |
| Transitive Closure | `fastcrc` | `0.5.0` | Required by `pymavlink` (compiled) |
| Transitive Closure | `frozenlist` | `1.8.0` | Required by `aiohttp` (compiled) |
| Transitive Closure | `idna` | `3.21` | Required by `yarl` |
| Transitive Closure | `lxml` | `6.2.1` | Required by `pymavlink` (compiled) |
| Transitive Closure | `multidict` | `7.2.1` | Required by `aiohttp` (compiled) |
| Transitive Closure | `propcache` | `0.5.4` | Required by `aiohttp`/`yarl` (compiled) |
| Transitive Closure | `yarl` | `1.25.1` | Required by `aiohttp` (compiled) |

Separated into standalone files:
- Production lock: [`deployment/requirements/requirements-windows-gcs.lock.txt`](../deployment/requirements/requirements-windows-gcs.lock.txt)
- Test-only extras: [`deployment/requirements/requirements-windows-dev.txt`](../deployment/requirements/requirements-windows-dev.txt) (`pytest==9.2.0`, `pytest-asyncio==1.5.0`)
- Legacy optional PySide6: [`deployment/requirements/requirements-legacy-desktop.txt`](../deployment/requirements/requirements-legacy-desktop.txt) (excluded from active web bundles)
- Licensing notices: [`deployment/notices/THIRD_PARTY_NOTICES.md`](../deployment/notices/THIRD_PARTY_NOTICES.md)

---

## 2. Windows Wheelhouse & Offline Installation Status

- **Pip Cache & Index Audit:** Local `%LOCALAPPDATA%\pip\Cache` contains only unrelated GUI/other-ABI wheels (`cp314`); outbound PyPI network access is unavailable in the sandbox (`pip download` returns no matching distribution).
- **Offline Installer Behavior:** [`deployment/windows/install_windows_offline.ps1`](../deployment/windows/install_windows_offline.ps1) validates `.whl` presence before running `pip install --no-index --find-links` and cleanly exits non-zero if empty.
- **Clean Offline Installation Test:** **`BLOCKED`** due to zero staged `cp313-win_amd64` `.whl` files. **Do not claim full offline installation until staged on an internet-connected host:**
  ```powershell
  pip download -r deployment\requirements\requirements-windows-gcs.lock.txt -d deployment\wheelhouse\windows
  .\deployment\windows\install_windows_offline.ps1 -TargetVenv .venv_gcs_windows
  ```

---

## 3. Raspberry Pi 5 (ARM64) Target Preparation Status

- **Authoritative Hardware Baseline:** Raspberry Pi 5 (8GB) + Active Cooler, Raspberry Pi AI HAT+ 13 TOPS (`Hailo-8L`, `/dev/hailo0`), `MLX90640` 32x24 I2C (`0x33`), Holybro Pixhawk 6C (`/dev/ttyACM0`), `PM02`, `433 MHz 100mW SiK` (`/dev/ttyUSB0`), `T-Motor F55A Pro III` (`DShot600`), `T-Motor F90 2806.5 KV1300`, `6S 10000mAh LiPo`. Optional sensors (`lidar`, `rgb_camera`, `stereo_camera`, `optical_flow`, `downward_rangefinder`) stay `UNCONFIRMED` and `enabled=false`.
- **Unresolved Target OS / Python ABI Decision:** Target ROS 2 stack (`src/`) targets **Ubuntu 22.04 LTS `aarch64` (ROS 2 Humble / Python 3.10)**, whereas official Hailo AI HAT+ packages ship first-class via **Raspberry Pi OS Bookworm 64-bit (`Python 3.11`)** or `docker-compose.yml` (`ros:humble-ros-base-jammy`). Windows Python `3.13.8` wheels must NEVER be mixed with ARM64 Linux wheels.
- **Prepared Scripts & Diagnostics:**
  - [`deployment/requirements/requirements-rpi5-arm64.txt`](../deployment/requirements/requirements-rpi5-arm64.txt) (pins `<2.0.0` NumPy on Python `<3.13` for `ros-humble-cv-bridge` ABI compatibility; lists `apt` system packages separately)
  - [`deployment/raspberry_pi/prepare_rpi5_env.sh`](../deployment/raspberry_pi/prepare_rpi5_env.sh), [`start_rpi5_gcs.sh`](../deployment/raspberry_pi/start_rpi5_gcs.sh), [`stop_rpi5_gcs.sh`](../deployment/raspberry_pi/stop_rpi5_gcs.sh)
  - [`deployment/diagnostics/rpi5_preflight_diag.py`](../deployment/diagnostics/rpi5_preflight_diag.py) (read-only checks; no automatic boot/I2C/serial edits)

---

## 4. AI Model Inventory, Hailo-8L Readiness & MLX90640 Thermal Handoff

- **Repository Scan (`*.pt`, `*.pth`, `*.onnx`, `*.hef`, `*.tflite`, `*.torchscript`):** **`0` model binaries present in repository** (`hef_ready_for_hailo8l = false`, `pt_weights_present = false`, `onnx_export_present = false`).
- **Hailo-8L Conversion Workflow:** Documented in [`docs/hailo8l_model_workflow.md`](hailo8l_model_workflow.md) and [`scripts/convert_yolov8_to_hailo_hef.sh`](../scripts/convert_yolov8_to_hailo_hef.sh) targeting `--hw-arch hailo8l`, `640x640x3` RGB uint8 letterboxed input, `opset=11`, INT8 calibration (`64–128` representative frames), and COCO class `0: person` (`HailoInferenceBackend` in `src/backend/detection_node/detection_node/inference_backend.py`). Arbitrary Hailo-8 `.hef` artifacts are explicitly warned incompatible unless compiled/verified for `hailo8l`.
- **Read-Only Model Validation Utility:** [`deployment/models/verify_model_artifacts.py`](../deployment/models/verify_model_artifacts.py) validates file existence, non-empty size, safe binary headers (never deserializes untrusted pickle `.pt` weights), SHA-256 checksums, `640x640x3` specs, and class label mappings (`0 -> person`).
- **MLX90640 Thermal Preparation:** `MLX90640Processor` (`src/backend/detection_node/detection_node/mlx90640_thermal.py`) uses non-ML `24x32` Celsius matrix adaptive thresholding over Linux `/dev/i2c-1` (`0x33`, `8 Hz`, `smbus2` / `adafruit-circuitpython-mlx90640` / `adafruit-blinka`) and enforces `confirmed_human=False` (candidate observations only).

---

## 5. Multi-Stream Configuration, Rulebook V2.2, Video Transport & SQLite Persistence

- **Templates Synchronized:** [`deployment/config/config.simulation.template.json`](../deployment/config/config.simulation.template.json) and [`deployment/config/config.hardware.template.json`](../deployment/config/config.hardware.template.json) now align with Task 33 `ConfigManager` schema (`telemetry_source`, `sitl_endpoint`, `sitl_frame_transform_verified=false`, `auxiliary_ros_mapping=false`, `sqlite_wal_auto_checkpoint_writes=250`, `allow_physical_commands=false`, `host="127.0.0.1"`, `port=8080`).
- **Rulebook V2.2 Preserved:** `15m x 15m` max arena, `1m x 1m` competition grid (`225` cells max), max `6` survivors, `300s` setup / `1800s` flight / `900s` fast completion, strict `COMPETITION` mode isolation of reference maze fixtures, and SHA-256 frozen evidence.
- **Camera Transport Handoff:** Continuous video over 433 MHz SiK RF remains disabled (`allow_video_over_rf=false`); metadata-only heartbeats cannot mask `NO_LIVE_FRAME` / `STALE` states, frames undergo Base64 length bounds + JPEG/PNG magic check + `cv2.imdecode` dimension validation (`<= 4096px`), and dedicated physical RF/companion video link remains an open hardware integration dependency.
- **SQLite Recovery & Backups:** Schema `v5`, automatic `PASSIVE` WAL checkpoints every `250` telemetry/event writes, clean `TRUNCATE` on shutdown, `INCOMPLETE_INTERRUPTED` crash recovery, and [`deployment/scripts/db_backup_restore.py`](../deployment/scripts/db_backup_restore.py) enforcing `PRAGMA wal_checkpoint(TRUNCATE)`, `PRAGMA integrity_check`, and `PRAGMA foreign_key_check`. Zero `.db` user records or `.env` secrets are included in archives.

---

## 6. Startup Commands, Endurance Handoff & Separated Deployment Archives

### Windows Verified Startup (`SIMULATION` Default, Localhost Only)
```powershell
.\scripts\start_nidar_gcs.ps1
# Headless / no browser auto-launch:
.\deployment\windows\start_windows_gcs.ps1 -NoBrowser
```
Browser URL: `http://127.0.0.1:8080`

### Endurance Handoff (`scripts/run_gcs_endurance_test.py`)
- **Stage A (`60s`):** **COMPLETED (`60.055s`)** — sanitized report included in QA bundle (`NIDAR-AIR-Mouse-GCS/logs/endurance/endurance_60s_mock_ros_interface_c2.json`).
- **Stages B (`300s`), C (`600s`), D (`1800s`):** **PENDING** (run manually offline using `.venv\Scripts\python.exe scripts\run_gcs_endurance_test.py --stage B|C|D ...`).

### Separated Deployment Archives & Checksum Verification
Generated cleanly by [`deployment/scripts/build_deployment_bundle.py`](../deployment/scripts/build_deployment_bundle.py):
1. `deployment/nidar_gcs_source_bundle.zip` — Clean application source, config templates, manifests, checksums, notices, and docs (excludes `.venv`, `__pycache__`, `.db`, `.log`, `.env`, `wheelhouse`).
2. `deployment/bundles/nidar_windows_runtime_prep_bundle.zip` — Windows runtime locks, simulation template, startup/installer/DB scripts, notices (labeled **`INCOMPLETE_OFFLINE_INSTALLER_PREP_ONLY`**).
3. `deployment/bundles/nidar_rpi5_arm64_prep_bundle.zip` — ARM64 dependency manifest, prep/start/stop/diag scripts, hardware config template, Hailo/thermal docs, notices.
4. `deployment/bundles/nidar_ai_model_handoff_bundle.zip` — Model manifest, read-only `verify_model_artifacts.py`, conversion script, Hailo-8L workflow doc, notices (zero `.hef`/`.pt`/`.onnx` binaries bundled).
5. `deployment/bundles/nidar_qa_evidence_bundle.zip` — Endurance benchmark script + Stage A `60.055s` result, integration checker, Tasks 26–34 reports, notices.

Authoritative SHA-256 digests are recorded in [`deployment/checksums/SHA256SUMS.txt`](../deployment/checksums/SHA256SUMS.txt) (per-file source manifest) and [`deployment/checksums/ARCHIVES_SHA256SUMS.txt`](../deployment/checksums/ARCHIVES_SHA256SUMS.txt) (per-archive verification).
