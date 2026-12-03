# Raspberry Pi 5 (8GB ARM64) OS & ROS 2 Installation Guide

## 1. Supported Operating Systems

| Deployment Mode | Recommended OS | Architecture | Notes |
|---|---|---|---|
| **Native ROS 2 Humble (Recommended)** | **Ubuntu 22.04.5 LTS Server/Desktop** | `aarch64` (`arm64`) | Native `apt` packages for ROS 2 Humble Hawksbill (`ros-humble-ros-base`) |
| **Containerized (Alternative)** | **Raspberry Pi OS Bookworm (64-bit)** + Docker | `aarch64` (`arm64`) | Run ROS 2 Humble inside `ros:humble-ros-base-jammy` via `docker compose` |

> [!NOTE]
> Physical Raspberry Pi 5 + AI HAT+ (Hailo-8L) + MLX90640 hardware validation is **pending** hardware arrival. Do not install Raspberry Pi-specific kernel/I2C/Hailo drivers on x86_64/Windows development machines.

---

## 2. ROS 2 Humble & System Dependencies (On Raspberry Pi 5)

```bash
# 1. Install ROS 2 Humble base & CycloneDDS middleware
sudo apt update && sudo apt install -y \
  ros-humble-ros-base \
  ros-humble-rmw-cyclonedds-cpp \
  ros-humble-mavros \
  ros-humble-mavros-extras \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-rosbridge-suite \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs \
  ros-humble-cv-bridge \
  ros-humble-image-transport \
  ros-humble-compressed-image-transport \
  ros-humble-vision-msgs \
  ros-humble-diagnostic-msgs \
  python3-colcon-common-extensions \
  python3-psutil \
  python3-smbus \
  i2c-tools

# 2. Install GeographicLib datasets for MAVROS (required even in GPS-denied mode)
wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh
sudo bash install_geographiclib_datasets.sh

# 3. Install ARM64 Python dependencies (no Jetson/CUDA/TensorRT packages)
pip3 install -r src/backend/requirements.txt
pip3 install -r NIDAR-AIR-Mouse-GCS/requirements.txt
```

### Optional NVIDIA / Jetson / PyTorch Dependencies
`nvidia-ml-py`, `torch`, `torchvision`, `ultralytics`, and Jetson `L4T` / `CUDA` / `TensorRT` wheels are **excluded** from the Raspberry Pi 5 production profile (`src/backend/requirements.txt`). If needed on a separate GPU development workstation, install `src/backend/requirements-nvidia.txt` explicitly.

---

## 3. Raspberry Pi 5 Hardware Peripheral Setup (When Hardware Arrives)

- **AI HAT+ (13 TOPS Hailo-8L)**: Install `hailo-all` / `hailort` PCIe driver and verify `/dev/hailo0` via `hailortcli fw-control identify`.
- **MLX90640 (32×24 Thermal Array)**: Enable I2C (`dtparam=i2c_arm=on`, `dtparam=i2c_arm_baudrate=400000` or `1000000`) and verify `0x33` on `/dev/i2c-1` via `i2cdetect -y 1`.
- **Holybro Pixhawk 6C + PM02 + T-Motor F55A Pro III ESC**: Connect UART/USB (`/dev/ttyACM0` or `/dev/ttyAMA0` at `921600` baud); configure ArduPilot `BATT_CAPACITY=10000`, `BATT_MONITOR=4` (PM02), 6S voltage thresholds (`21.3V` warn / `20.4V` critical), and DShot600 ESC output.
- **433 MHz 100mW SiK Telemetry Radio**: Ground link at `57600` baud (`/dev/ttyUSB0` on Linux, `COMx` on Windows).
- **Unconfirmed Sensors**: `lidar`, `rgb_camera`, `stereo_camera`, `optical_flow`, and `downward_rangefinder` default to `availability: "UNCONFIRMED"` (`enabled: false`) in `NIDAR-AIR-Mouse-GCS/config/config.json` and `.env.example`.

---

## 4. Offline ROS 2 Build, Startup & Shutdown

```bash
# Build workspace offline
colcon build --symlink-install --base-paths src/backend --parallel-workers 2

# Start offline (SIMULATION or HARDWARE profile)
./scripts/start_nidar_ros2.sh --profile HARDWARE --with-gcs

# Graceful shutdown
./scripts/stop_nidar_ros2.sh
```

---

## 5. Resource Monitoring Thresholds

Configurable via `resource_monitor` in `NIDAR-AIR-Mouse-GCS/config/config.json` and `mission_manager_node` ROS parameters:
- **CPU:** Warn `80%`, Critical `95%`
- **RAM (8GB):** Warn `80%`, Critical `92%`
- **SoC Temperature (`/sys/class/thermal/thermal_zone0/temp`):** Warn `75°C`, Critical `82°C`
- **Storage (`/`):** Warn `85%`, Critical `95%`

