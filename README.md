# NIDAR AirMouse — Final Deployment Release (**PRE-HARDWARE RELEASE**)

> **STATUS: PRE-HARDWARE RELEASE — NOT FLIGHT-READY**
> Physical hardware (Raspberry Pi 5, AI HAT+ Hailo-8L, MLX90640, Pixhawk 6C, PM02, 433 MHz SiK radio, T-Motor F55A Pro III ESC) has not arrived. Do **not** arm motors, flash firmware, or attempt physical flight until bench validation is completed.

## 1. Three-Category Deployment Organization
1. **Raspberry Pi Autonomy Software**: `src/backend/`, `scripts/start_nidar_ros2.sh`, `scripts/stop_nidar_ros2.sh`, `scripts/verify_hardware_sensors.py`, `scripts/collect_diagnostics.py`, `setup.sh`, `requirements.txt`, `pyproject.toml`, `airmouse_autonomy.zip`.
2. **Pixhawk Firmware & Parameter Configuration**: `config/ardupilot_params.param` (review-required candidate), `docs/pixhawk_6c_configuration_guide.md`.
3. **GCS Monitoring & Communication Software**: `NIDAR-AIR-Mouse-GCS/` (`backend/server.py`, `communication/`, `frontend/`).

## 2. Software Architecture & Updated Hardwarehttp://127.0.0.1:8080/
- **Compute**: Raspberry Pi 5 (8GB RAM) + Raspberry Pi AI HAT+ (Hailo-8L, 13 TOPS)
- **Thermal**: MLX90640 (`32x24` I2C `0x33` on bus `1`)
- **Flight Controller & Power**: Holybro Pixhawk 6C + PM02 + 6S 10000mAh LiPo + T-Motor F55A Pro III 4-in-1 ESC
- **Telemetry**: 433 MHz 100mW SiK Telemetry Radio (`57600` baud)
- **OS & Dependencies**: 64-bit Raspberry Pi OS / Ubuntu 22.04 ARM64, ROS 2 Humble, Python 3.10+, `hailort`, `smbus2`, `pymavlink`, `pyserial`, `aiohttp`.

## 3. Raspberry Pi Installation & File Transfer
- **USB Transfer**: Copy `airmouse_autonomy.zip` to USB drive, mount on Pi 5, `unzip airmouse_autonomy.zip -d ~/nidar_airmouse`.
- **SCP Transfer**: `scp airmouse_autonomy.zip pi@<PI_IP>:~/`
- **VS Code Remote SSH**: Install *Remote - SSH*, connect to `pi@<PI_IP>`, open `~/nidar_airmouse`.
- **Initial Internet Setup**: `./setup.sh` creates `.venv` and installs `requirements.txt`.
- **Offline Mission Operation**: Once `.venv`, ROS 2 Humble, and `.hef` model are installed, no internet is required.

## 4. Model Artifact Requirements
- Convert YOLOv8n to Hailo HEF using `scripts/convert_yolov8_to_hailo_hef.sh` (see `docs/hailo8l_model_workflow.md`).

## 5. Pixhawk Configuration (Mission Planner)
- Follow `docs/pixhawk_6c_configuration_guide.md` to back up factory parameters, compare against `config/ardupilot_params.param`, and calibrate `BATT_VOLT_MULT`, `BATT_AMP_PERVLT`, accelerometer, compass, and ESCs with **props removed**.

## 6. Verification, Simulation & Diagnostics
- **Read-Only Sensor Diagnostics**: `python3 scripts/verify_hardware_sensors.py`
- **Log Collection**: `python3 scripts/collect_diagnostics.py`
- **Simulation Testing**: `NIDAR_PROFILE=SIMULATION ./scripts/start_nidar_ros2.sh`
- **Emergency Shutdown**: `./scripts/stop_nidar_ros2.sh`

## 7. Guides & Checklists
- [HARDWARE_CONNECTION_GUIDE.md](docs/HARDWARE_CONNECTION_GUIDE.md)
- [BENCH_TEST_CHECKLIST.md](docs/BENCH_TEST_CHECKLIST.md)
- [DEPLOYMENT_GUIDE.md](docs/DEPLOYMENT_GUIDE.md)
- [SOFTWARE_TEST_REPORT.md](docs/SOFTWARE_TEST_REPORT.md)
- [HARDWARE_VALIDATION_PENDING.md](docs/HARDWARE_VALIDATION_PENDING.md)
