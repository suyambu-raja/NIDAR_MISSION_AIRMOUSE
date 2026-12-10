# Windows GCS Installation & Operations Guide

## 1. Prerequisites
- Windows 10/11 (x86_64)
- Python `3.10+` (verified in this workspace with **Python `3.13.8`**)
- No Raspberry Pi kernel drivers, I2C libraries (`smbus2`), `hailo_platform`, ROS 2, or `PySide6` are needed on the ground-station laptop.

## 2. Verified Environment & Dependencies
Runtime dependencies (`deployment/requirements/requirements-windows-gcs.txt`):
- `aiohttp==3.14.5`, `numpy==2.5.5`, `opencv-python-headless==5.1.0.95`, `psutil==7.2.2`, `pymavlink==2.4.50`, `pyserial==3.5`, `PyYAML==6.0.4`.
- Automated testing adds `pytest==9.2.0` and `pytest-asyncio==1.5.0` (`deployment/requirements/requirements-windows-dev.txt`).
- **OpenCV note:** Use `opencv-python-headless` only; do not co-install `opencv-python` in the same environment.

## 3. Startup & Shutdown (Default SIMULATION, Localhost)
```powershell
.\scripts\start_nidar_gcs.ps1
# Or headless (without opening browser automatically):
.\deployment\windows\start_windows_gcs.ps1 -NoBrowser
```
- **Local URL:** `http://127.0.0.1:8080` (`NIDAR_PROFILE=SIMULATION`, `allow_physical_commands: false`).
- **Graceful Shutdown:** Press `Ctrl+C` once in the PowerShell terminal so `GCSServer.stop_server()` checkpoints SQLite (`logs/nidar_missions.db`) cleanly.

## 4. Database Initialization, Backup, Restore & Recovery
SQLite (`NIDAR-AIR-Mouse-GCS/logs/nidar_missions.db`, schema `v5`) initializes automatically on startup and recovers interrupted runs (`INCOMPLETE_INTERRUPTED`) on restart.
```powershell
# Verify SQLite integrity
.\.venv\Scripts\python.exe deployment\scripts\db_backup_restore.py check
# Create hot timestamped backup under NIDAR-AIR-Mouse-GCS\logs\backups
.\.venv\Scripts\python.exe deployment\scripts\db_backup_restore.py backup
# Restore from verified backup
.\.venv\Scripts\python.exe deployment\scripts\db_backup_restore.py restore --backup <path-to-backup.db>
```

## 5. Read-Only Diagnostics
```powershell
.\.venv\Scripts\python.exe scripts\verify_hardware_sensors.py
.\.venv\Scripts\python.exe deployment\diagnostics\rpi5_preflight_diag.py
```

## 6. Security & Token Configuration
- Local default binds strictly to `127.0.0.1:8080` with `auth_token: ""`.
- To enable authentication locally, set `NIDAR_GCS_TOKEN=<secret>` before starting; browser report/export downloads (`<a download>`, printable summary) use `?token=` query fallback protected locally by `127.0.0.1` binding and `Referrer-Policy: no-referrer`. Do not expose the local development server onto untrusted public networks.
