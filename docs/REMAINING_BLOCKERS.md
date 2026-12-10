# NIDAR AirMouse — Remaining Software, Packaging & Hardware Blockers

All local Antigravity software development for `AIRMOUSE-GCS-SOFTWARE-RC1` is complete. The following concrete external dependencies and validations remain open and must **never** be misreported as complete:

## 1. Missing Binary Deployment Dependencies
1. **Windows Offline Wheelhouse (`deployment/wheelhouse/windows`):** Empty (0 `.whl` files). Staging all 17 locked `cp313-win_amd64` packages from `deployment/requirements/requirements-windows-gcs.lock.txt` requires an internet-connected Windows host before `install_windows_offline.ps1` can pass offline.
2. **Raspberry Pi 5 ARM64 Wheelhouse (`deployment/wheelhouse/arm64`):** Empty. Staging requires a matching `aarch64` Linux host plus system `apt` packages (`ros-humble-*`, `python3-smbus`, `i2c-tools`, `hailo-all`).
3. **Unresolved Pi 5 OS / Python ABI Decision:** Ubuntu 22.04 LTS `aarch64` (`Python 3.10`, native ROS 2 Humble) vs. Raspberry Pi OS Bookworm 64-bit (`Python 3.11` + `ros:humble-ros-base-jammy` Docker).

## 2. Missing AI Model & Simulator Geometry Artifacts
4. **Hailo-8L `.hef` Binary (`yolov8n.hef`):** Zero `.pt`, `.onnx`, or `.hef` binaries exist in workspace (`MISSING_UNVERIFIED`). Requires x86_64 Linux Hailo DFC compilation (`--hw-arch hailo8l`, `640x640` INT8 calibration set) or `/usr/share/hailo-models/yolov8n_h8l.hef`.
5. **Blender V8 & Gazebo Simulation Assets (`MISSING_IN_WORKSPACE`):** Missing `AirMouse_V8_Plane_Wall_Conversion*.py`, `AirMouse_V8_Plane_Final_Geometry*.json`, `.blend`, `.dae`/`.stl` meshes, Gazebo maze `.world`/`.sdf`, and drone `.sdf`/`.urdf` with real inertial/thrust parameters.

## 3. Pending Runtime, Endurance & Hardware Execution
6. **Extended Wall-Clock Endurance (`Stage B: 5m`, `Stage C: 10m`, `Stage D: 30m`):** Stage A (`60.055s`) completed; Stages B/C/D remain `PENDING` offline host execution (`scripts/run_gcs_endurance_test.py`).
7. **Live ArduPilot SITL, Gazebo & Native ROS 2 Runtime:** `test_task09_e2e_simulation.py` remains explicitly skipped; `Wsl/E_ACCESSDENIED` blocked WSL/Ubuntu execution in the Antigravity sandbox.
8. **Missing Physical Communications Components:** Air-side Raspberry Pi 433 MHz SiK RF relay daemon unbuilt; serial ownership (`mavros_bridge` vs direct MAVLink) undecided; dedicated physical non-SiK video link hardware unapproved.
9. **Unconfirmed Optional Sensors & Physical Hardware Verification:** Raspberry Pi 5, Hailo-8L, MLX90640 (`0x33`), Pixhawk 6C, PM02, ESC/motors, 6S LiPo, and optional sensors (LiDAR, RGB camera, stereo depth, optical flow, downward rangefinder) have not been powered or bench-tested (`physical_flight_ready=false`, `gps_denied_verified=false`).
10. **Interactive Browser Walkthrough & AUW Compliance:** Automated Chrome DevTools click-through was unavailable (`DevToolsActivePort` missing); aircraft measured AUW (`<= 10kg`) and physical propeller guards remain unverified.
