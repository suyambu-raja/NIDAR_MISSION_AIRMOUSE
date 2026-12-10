# Task 28 — ArduPilot SITL Environment Audit & MAVLink Connectivity Report

> **Verification Status:** Neither an `Ubuntu` WSL distribution nor `sim_vehicle.py`, `arducopter`, or `mavproxy.py` is currently installed on this Windows host (`wsl -l -v` shows only `docker-desktop` in `Stopped` state). Therefore, **live ArduPilot SITL telemetry reception was NOT fabricated or claimed**; all `pymavlink` binary parsing and loopback UDP tests in Task 28 ran against **recorded/constructed MAVLink v2 test packets** (`test_task28_sitl_connectivity.py`), while live ArduPilot SITL validation remains **pending WSL Ubuntu + ArduPilot installation**.

---

## 1. Existing SITL & WSL Environment Audit

| Component | Status | Observed Details |
|---|---|---|
| Windows Host Python `.venv` | **Installed** | `Python 3.13.8`, `pymavlink==2.4.50` (`mavutil`, `dialects.v20.ardupilotmega`) |
| `sim_vehicle.py` (Windows) | **Missing** | Not present on `PATH` or inside repo |
| `arducopter` binary (Windows) | **Missing** | Not present on `PATH` or inside repo |
| `MAVProxy` (`mavproxy.py`) | **Missing** | Not installed in Windows or `.venv` |
| WSL 2 | **Installed (`wsl.exe`)** | `C:\Windows\system32\wsl.exe` |
| WSL Distributions (`wsl -l -v`) | **Only `docker-desktop`** | `* docker-desktop` (`Stopped`, WSL 2). No Ubuntu/Linux shell distro installed (`execvpe(bash) failed`) |
| Existing Config Endpoint | **Configured** | `NIDAR-AIR-Mouse-GCS/config/config.json`: `"mavlink_connection": "udp:127.0.0.1:14550"` |

---

## 2. Existing GCS MAVLink Integration Audit

- **Legacy PySide6 Coupling (`NIDAR-AIR-Mouse-GCS/communication/mavlink_provider.py`):**
  - `MavlinkProvider(QObject)` and `_MavlinkWorker(QThread)` directly import `PySide6.QtCore` (`QObject`, `Signal`, `QThread`), so they cannot run inside the headless web GCS `.venv` without optional `PySide6`.
  - `_MavlinkWorker._process_mavlink_msg()` parses `HEARTBEAT`, `ATTITUDE`, `LOCAL_POSITION_NED` (NED→ENU `x=msg.y, y=msg.x, z=-msg.z`), `BATTERY_STATUS`, and `SYS_STATUS`, and contains outbound `send_arm_command` / `send_flight_mode` / `_request_data_streams`.
- **Active Web GCS (`NIDAR-AIR-Mouse-GCS/backend/server.py`):**
  - `GCSServer` does **not** currently ingest external UDP `14550` MAVLink telemetry via `MavlinkProvider`; `SIMULATION` runs `SimulatedTelemetryProvider` + `SimulatedAirsideRFNode` over `VirtualSerialTransport`.
  - **Gap for Task 29:** Extract/reuse headless read-only MAVLink ingestion (`verify_sitl_connection.py` / decoupled worker) into `GCSServer` under an explicit `SIMULATION_SITL` sub-source without PySide6 and without bypassing `SIMULATION`/`HARDWARE` isolation.
- **Skipped Test (`NIDAR-AIR-Mouse-GCS/tests/test_task09_e2e_simulation.py`):**
  - Line 123 explicitly skips `test_ardupilot_sitl_live_mission_validation()` because ArduPilot SITL (`sim_vehicle.py` / `arducopter`) is unavailable locally. Skip marker is retained cleanly.

---

## 3. Official Installation & WSL 2 Networking Architecture (For Physical/WSL Setup)

To install ArduPilot SITL cleanly in WSL 2 without modifying the existing Windows `.venv`:
```powershell
# 1. Install Ubuntu 22.04 in WSL 2 (run once in Administrator PowerShell)
wsl --install -d Ubuntu-22.04
```
```bash
# 2. Inside WSL Ubuntu 22.04 (follow official ArduPilot prereqs):
git clone --recurse-submodules https://github.com/ArduPilot/ardupilot.git ~/ardupilot
cd ~/ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y
. ~/.profile
pip3 install --user pymavlink MAVProxy
```

### WSL 2 NAT vs. Mirrored Networking Endpoint Guidance
- **WSL 2 Mirrored Networking (`networkingMode=mirrored` in `%UserProfile%\.wslconfig`):**
  WSL and Windows share `127.0.0.1`, so standard SITL MAVProxy output works directly on `udp:127.0.0.1:14550`:
  ```bash
  sim_vehicle.py -v ArduCopter --out=udp:127.0.0.1:14550 --no-mavproxy
  # Verify from Windows (read-only):
  python scripts/verify_sitl_connection.py --connect udp:127.0.0.1:14550
  ```
- **WSL 2 Default NAT Networking:**
  `127.0.0.1` inside WSL is isolated from Windows `127.0.0.1`. Target the Windows host NAT gateway IP (`ip route show default | awk '{print $3}'`):
  ```bash
  HOST_IP=$(ip route show default | awk '{print $3}')
  sim_vehicle.py -v ArduCopter --out="udp:${HOST_IP}:14550"
  # Listen on Windows via udpin:0.0.0.0:14550 (local host firewall permitting):
  python scripts/verify_sitl_connection.py --connect udpin:0.0.0.0:14550
  ```

---

## 4. MAVLink Telemetry Message Inventory & Schema Compatibility

Read-only extraction implemented in [verify_sitl_connection.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/scripts/verify_sitl_connection.py):

| Message | Expected Live SITL Status | Fields Mapped | Units | Frame | Schema Compatibility |
|---|---|---|---|---|---|
| `HEARTBEAT` | Expected (`1 Hz`) | `sysid`, `compid`, `type`, `autopilot`, `base_mode`, `custom_mode` | enum / bitmask | Vehicle | `TelemetryPayload.armed`, `flight_mode` |
| `ATTITUDE` | Expected (`~10 Hz`) | `roll`, `pitch`, `yaw` | `rad -> deg` | Body FRD | `TelemetryPayload.roll/pitch/yaw/heading` |
| `LOCAL_POSITION_NED` | Expected (`~10 Hz`) | `x`, `y`, `z`, `vx`, `vy` | `m`, `m/s` | `LOCAL_NED -> GCS ENU` | `x=y_ned, y=x_ned, z=-z_ned, alt=-z_ned` |
| `GLOBAL_POSITION_INT` | Expected (`~10 Hz`) | `lat`, `lon`, `relative_alt` | `1e-7 deg`, `mm -> m` | WGS84 | Metadata only (GPS SITL != indoor!) |
| `SYS_STATUS` | Expected (`~1–2 Hz`) | `voltage_battery`, `current_battery`, `battery_remaining`, `onboard_control_sensors_health` | `mV -> V`, `cA -> A`, `%` | System | `TelemetryPayload.battery_v/a/pct` |
| `BATTERY_STATUS` | Expected (`~1–2 Hz`) | `voltages[0]`, `current_battery`, `battery_remaining` | `mV -> V`, `cA -> A`, `%` | System | `TelemetryPayload.battery_v/a/pct` |
| `VFR_HUD` | Expected (`~4 Hz`) | `groundspeed`, `heading`, `alt` | `m/s`, `deg`, `m` | Vehicle | `TelemetryPayload.velocity`, `heading` |
| `GPS_RAW_INT` | Expected (`~1–5 Hz`) | `fix_type`, `satellites_visible` | enum / count | WGS84 | Explicitly flagged non-indoor |
| `EKF_STATUS_REPORT` | Expected (`~1–2 Hz`) | `flags` | bitmask | Estimator | Readiness / health status only |
| `STATUSTEXT` | Asynchronous | `severity`, `text` | UTF-8 text | Event | Event log compatible (`GCSServer`) |

*(Live ArduPilot SITL update rates above are expected defaults only and remain **unobserved locally** until WSL Ubuntu + ArduPilot SITL is installed.)*

---

## 5. Isolation & Coordinate-Frame Boundaries

- **4-Way Isolation Contract:**
  1. **Internal Synthetic Simulation (`SIMULATION`):** Local kinematics + `VirtualRFChannel`.
  2. **External ArduPilot SITL (`ARDUPILOT_SITL`, `is_simulation=True`):** Read-only telemetry tagged simulated; **must never** update `HardwareHealthRegistry` physical Pixhawk timestamps, set `physical_ready=True`, or mark Pixhawk calibrated.
  3. **Physical Hardware (`HARDWARE`):** Physical serial/MAVROS streams only; physical commands disabled by default (`allow_physical_commands=False`).
  4. **Historical Replay (`HISTORICAL_REPLAY`):** Read-only SQLite playback.
- **Coordinate Consistency:**
  - MAVLink `LOCAL_POSITION_NED` uses North-East-Down; GCS `frame="map"` uses East-North-Up meters (`x=East, y=North, z=Up`).
  - GPS (`WGS84`) coordinates from `GLOBAL_POSITION_INT` / `GPS_RAW_INT` apply only to outdoor/SITL testing and **never** validate GPS-denied indoor localization.
  - Existing `2.5m` GCS sectors (`20m × 20m`) vs `1.0m` ROS 2 `corridor_classifier` discrepancy remains unchanged.

---

## 6. Requirements for Task 29

1. Install Ubuntu 22.04 WSL 2 + ArduPilot SITL (`arducopter`, `sim_vehicle.py`, `MAVProxy`) or run an authorized ArduPilot SITL Docker image on `14550`.
2. Add headless MAVLink read-only ingestion into `GCSServer` (`SIMULATION` profile only) decoupled from legacy PySide6 `MavlinkProvider`.
3. Capture live `verify_sitl_connection.py` heartbeat + observed message rates from a real running `ArduCopter` SITL instance.
