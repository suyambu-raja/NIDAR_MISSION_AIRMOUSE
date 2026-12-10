# Third-Party Notices & Dependency Licenses (NIDAR AirMouse GCS)

This deployment package references and interoperates with the following open-source libraries, system drivers, and optional AI model toolchains.

## 1. Python Web GCS Runtime Dependencies (`requirements-windows-gcs.lock.txt`)
- **aiohttp** (`3.14.5`) — Apache-2.0 AND MIT (`aio-libs/aiohttp`)
- **aiohappyeyeballs** (`2.7.1`) — PSF-2.0
- **aiosignal** (`1.4.0`) — Apache-2.0
- **attrs** (`26.1.0`) — MIT
- **fastcrc** (`0.5.0`) — MIT
- **frozenlist** (`1.8.0`) — Apache-2.0
- **idna** (`3.21`) — BSD-3-Clause
- **lxml** (`6.2.1`) — BSD-3-Clause (`libxml2`/`libxslt` MIT)
- **multidict** (`7.2.1`) — Apache-2.0
- **numpy** (`2.5.5`) — BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0
- **opencv-python-headless** (`5.1.0.95`) — Apache-2.0 (`opencv/opencv-python`)
- **propcache** (`0.5.4`) — Apache-2.0
- **psutil** (`7.2.2`) — BSD-3-Clause
- **pymavlink** (`2.4.50`) — LGPL-3.0 (`ArduPilot/pymavlink`)
- **pyserial** (`3.5`) — BSD
- **PyYAML** (`6.0.4`) — MIT
- **yarl** (`1.25.1`) — Apache-2.0

## 2. Development & Automated Testing Dependencies (Not Required in Production Runtime)
- **pytest** (`9.2.0`) — MIT
- **pytest-asyncio** (`1.5.0`) — Apache-2.0
- **colorama**, **iniconfig**, **pluggy**, **Pygments**, **packaging** — BSD / MIT / Apache-2.0

## 3. Target Hardware, ROS 2 & Optional AI Stack (Staged Separately on Linux)
- **ROS 2 Humble Hawksbill (`rclpy`, `cv_bridge`, `mavros`)** — Apache-2.0 / GPL / BSD-3-Clause (via Ubuntu `apt`).
- **HailoRT / `hailo_platform` (`hailo-all`)** — Proprietary Hailo Technologies runtime license / Raspberry Pi OS `apt` repository.
- **Ultralytics YOLOv8 (`yolov8n`) [if custom-compiled externally]** — AGPL-3.0 or Ultralytics Enterprise license.
- **Adafruit Blinka & `adafruit-circuitpython-mlx90640`** — MIT (`adafruit/`).
- **smbus2** (`>=0.4.3`) — MIT.
- **Optional Legacy Desktop GUI (`PySide6`)** — LGPL-3.0 / GPL (Qt Company; **excluded** from active Web GCS bundles).
