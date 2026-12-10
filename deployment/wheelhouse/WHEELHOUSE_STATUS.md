# Wheelhouse & Offline Installation Readiness Status (Task 34)

This workspace **never fabricates binary `.whl` files or `.hef` model weights**.

## 1. Local Pip Cache & Sandbox Audit
- Audited `pip cache dir` and `%LOCALAPPDATA%\pip\Cache`:
  - Only unrelated cached packages (`pyautogui`, `pyiceberg`, `numpy-1.26.4-cp314-cp314-win_amd64.whl`) exist locally.
  - Zero Python `3.13` (`cp313-win_amd64` or `py3-none-any`) wheels exist locally for the GCS runtime closure.
- Audited `pip download pyserial==3.5`:
  - Outbound PyPI network access is unavailable/disabled in the Antigravity sandbox (`Could not find a version ... No matching distribution found`).

## 2. Exact Missing Windows Offline Wheels (`Python 3.13.8`, `win_amd64`)
To enable clean `--no-index --find-links` offline installation from `deployment/requirements/requirements-windows-gcs.lock.txt`, stage all **17** runtime packages on an internet-connected Windows staging machine (`cp313-win_amd64`):

| Package | Locked Version | Wheel Type | Compatibility Note |
| --- | --- | --- | --- |
| `aiohttp` | `3.14.5` | Compiled Cython (`cp313-win_amd64`) | Required |
| `numpy` | `2.5.5` | Compiled C/SIMD (`cp313-win_amd64`) | Required (Py3.13+) |
| `opencv-python-headless` | `5.1.0.95` | Compiled C++ (`cp313-win_amd64`) | Headless only (no `opencv-python`) |
| `psutil` | `7.2.2` | Compiled C (`cp313-win_amd64`) | Required |
| `pymavlink` | `2.4.50` | Pure / Generated dialects | Required |
| `pyserial` | `3.5` | Pure Python (`py3-none-any`) | Required |
| `PyYAML` | `6.0.4` | Compiled LibYAML / Pure | Required |
| `aiohappyeyeballs` | `2.7.1` | Pure Python | Transitive (`aiohttp`) |
| `aiosignal` | `1.4.0` | Pure Python | Transitive (`aiohttp`) |
| `attrs` | `26.1.0` | Pure Python | Transitive (`aiohttp`) |
| `fastcrc` | `0.5.0` | Compiled Rust/C (`cp313-win_amd64`) | Transitive (`pymavlink`) |
| `frozenlist` | `1.8.0` | Compiled C (`cp313-win_amd64`) | Transitive (`aiohttp`) |
| `idna` | `3.21` | Pure Python | Transitive (`yarl`) |
| `lxml` | `6.2.1` | Compiled C (`cp313-win_amd64`) | Transitive (`pymavlink`) |
| `multidict` | `7.2.1` | Compiled C (`cp313-win_amd64`) | Transitive (`aiohttp`) |
| `propcache` | `0.5.4` | Compiled C (`cp313-win_amd64`) | Transitive (`aiohttp`/`yarl`) |
| `yarl` | `1.25.1` | Compiled C (`cp313-win_amd64`) | Transitive (`aiohttp`) |

Optional dev/test wheels (`requirements-windows-dev.txt`): `pytest==9.2.0`, `pytest-asyncio==1.5.0`, `colorama==0.4.6`, `iniconfig==2.3.1`, `packaging==26.4`, `pluggy==1.7.0`, `Pygments==2.21.0`.

## 3. Clean Offline Installation Verification Status
- **Status:** **`BLOCKED`** for full offline installation on this host (no `.whl` binaries present in `deployment/wheelhouse/windows`).
- **Distinction:** **Offline Runtime Operation is VERIFIED** inside the existing `.venv` (zero external CDN scripts/fonts/APIs; `127.0.0.1` HTTP/WebSocket verified). **Complete Offline Installation Verification** awaits populating `deployment/wheelhouse/windows` on a connected staging host:
  ```powershell
  pip download -r deployment\requirements\requirements-windows-gcs.lock.txt -d deployment\wheelhouse\windows
  .\deployment\windows\install_windows_offline.ps1 -TargetVenv .venv_gcs_windows
  ```

## 4. Raspberry Pi 5 ARM64 Staging Commands (Pending Connected Target/ARM64 Host)
```bash
pip3 download -r deployment/requirements/requirements-rpi5-arm64.txt -d deployment/wheelhouse/arm64
```
System packages via `apt` (not PyPI wheels): `ros-humble-ros-base`, `ros-humble-mavros`, `ros-humble-cv-bridge`, `python3-smbus`, `i2c-tools`, `hailo-all` (HailoRT + `/dev/hailo0`).
