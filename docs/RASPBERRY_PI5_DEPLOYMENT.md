# Raspberry Pi 5 (8GB ARM64) Deployment Guide

> [!IMPORTANT]
> Physical Raspberry Pi 5, AI HAT+ (Hailo-8L), and MLX90640 validation has **NOT** been executed on target hardware yet. All scripts prepare directories and configs cleanly without modifying boot configuration or enabling interfaces automatically.

## 1. Authoritative Hardware Baseline
- **Compute & Cooling:** Raspberry Pi 5 (8GB RAM) + Official Active Cooler
- **AI Accelerator:** Raspberry Pi AI HAT+ 13 TOPS (`Hailo-8L`, `/dev/hailo0`)
- **Thermal Array:** `MLX90640` 32×24 I2C (`/dev/i2c-1`, address `0x33`, `8 Hz`)
- **Flight Controller & Power:** Holybro Pixhawk 6C (`/dev/ttyACM0` @ `921600`), PM02 power module, T-Motor F55A Pro III 4-in-1 ESC (`DShot600`), T-Motor F90 2806.5 KV1300 motors, `6S 10000mAh LiPo`
- **RF Telemetry Link:** 433 MHz 100 mW SiK radio (`/dev/ttyUSB0` @ `57600`)
- **Unconfirmed Optional Sensors:** LiDAR, RGB camera, stereo camera, optical flow, downward rangefinder (`availability: "UNCONFIRMED"`, `enabled: false`).

## 2. Target OS & Python Support
- **Native ROS 2 Target:** Ubuntu 22.04 LTS Server/Desktop `aarch64` + ROS 2 Humble (`Python 3.10`), OR Raspberry Pi OS Bookworm 64-bit (`aarch64`) + `docker-compose.yml` (`ros:humble-ros-base-jammy`).
- **Windows Dev Python 3.13.8** packages are separate (`deployment/requirements/requirements-rpi5-arm64.txt` pins ARM64-compatible Python dependencies).

## 3. Target Preparation Commands (Execute Only on Physical Pi 5)
```bash
# 1. OS & ROS 2 / I2C / Hailo runtime packages
sudo apt update && sudo apt install -y \
  ros-humble-ros-base ros-humble-rmw-cyclonedds-cpp ros-humble-mavros ros-humble-mavros-extras \
  ros-humble-cv-bridge python3-smbus i2c-tools hailo-all

# 2. Prepare ARM64 virtualenv (with --system-site-packages for rclpy / hailo_platform)
bash deployment/raspberry_pi/prepare_rpi5_env.sh

# 3. Verify MLX90640 & Hailo hardware (read-only)
sudo i2cdetect -y 1                 # expect 0x33
hailortcli fw-control identify      # expect Hailo-8L device info
python3 deployment/diagnostics/rpi5_preflight_diag.py
```

## 4. GCS Service Startup & Graceful Shutdown (On Pi 5)
```bash
# Defaults to SIMULATION on 127.0.0.1:8080; pass HARDWARE only after bench checks pass:
./deployment/raspberry_pi/start_rpi5_gcs.sh SIMULATION
./deployment/raspberry_pi/stop_rpi5_gcs.sh
```

## 5. Hailo HEF & MLX90640 Deployment Readiness
- **Hailo Model:** See `deployment/models/model_manifest.json`. Currently **no `.hef` binary is bundled**. Obtain `/usr/share/hailo-models/yolov8n_h8l.hef` via `hailo-all` or compile on x86_64 Ubuntu Linux via `scripts/convert_yolov8_to_hailo_hef.sh --mode custom-dfc` with `640x640` calibration images.
- **MLX90640 Thermal:** Configured via `ThermalConfig` (`i2c_bus=1`, `i2c_address=0x33`). Requires `smbus2` and `adafruit-circuitpython-mlx90640` / `adafruit-blinka` on Linux. Thermal candidates strictly preserve `confirmed_human=False`.
