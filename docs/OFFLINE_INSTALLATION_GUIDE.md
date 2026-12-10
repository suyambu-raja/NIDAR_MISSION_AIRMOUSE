# Offline Installation & Deployment Guide

## 1. Runtime Offline Operation vs. Offline Installation
- **Runtime Offline Operation (Verified):** Once installed, the NIDAR Web GCS runs **100% offline** with zero external CDN scripts, stylesheets, Google Fonts, cloud APIs, or external map tile servers (`test_offline_zero_external_cdn_and_grid_consistency` + live `127.0.0.1:8080` execution verified). OpenStreetMap / Bing / Google map sources are disabled offline in the PLAN view.
- **Offline Installation Bundle:** The source bundle (`deployment/nidar_gcs_source_bundle.zip`) contains application code, configs, manifests, docs, and SHA-256 checksums, **excluding** binary `.whl` caches, `.venv`, `__pycache__`, logs, SQLite `.db` files, `.env` secrets, and missing `.hef` model weights.

## 2. Building Complete Offline Wheelhouses (Requires Connected Staging Machine)

### Windows 10/11 (`win_amd64`, Python 3.13.8)
```powershell
pip download -r deployment\requirements\requirements-windows-gcs.txt -d deployment\wheelhouse\windows
# Optional test tools:
pip download -r deployment\requirements\requirements-windows-dev.txt -d deployment\wheelhouse\windows
```
Install on air-gapped Windows ground-station laptop without modifying existing `.venv`:
```powershell
.\deployment\windows\install_windows_offline.ps1 -TargetVenv .venv_gcs_windows
```

### Raspberry Pi 5 (`aarch64` Ubuntu 22.04 / Debian Bookworm)
On an internet-connected `aarch64` staging host (matching Pi 5 Python version):
```bash
pip3 download -r deployment/requirements/requirements-rpi5-arm64.txt -d deployment/wheelhouse/arm64
```
Install on offline Raspberry Pi 5:
```bash
bash deployment/raspberry_pi/prepare_rpi5_env.sh
```

## 3. Standalone Docker GCS (Optional)
- Use `deployment/config/Dockerfile.gcs` for a lightweight Python 3.11 web-GCS container without ROS 2 or NVIDIA extras.
- Use `docker-compose.yml` (`nidar_ros` + `nidar_gcs`) when co-locating ROS 2 Humble nodes with persistent `./NIDAR-AIR-Mouse-GCS/logs` and `127.0.0.1:8080` binding. Docker is **not** required natively on Raspberry Pi 5 if using Ubuntu 22.04 + `apt` ROS 2 Humble.
- **Missing Offline Artifacts Documented:** Binary Windows `.whl`, ARM64 `.whl`, `apt` ROS/Hailo packages, GeographicLib datasets, and `yolov8n.hef` remain external until staged on connected hardware.

## 4. Checksum Verification
Before deploying `deployment/nidar_gcs_source_bundle.zip`:
```bash
sha256sum -c deployment/checksums/SHA256SUMS.txt
```
