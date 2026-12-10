# Task 29 — External ArduPilot SITL Telemetry Integration with NIDAR AirMouse GCS

**Document Version:** 1.0  
**Project:** NIDAR 2026–27 Problem Statement 2 (AirMouse) — Team HANTRAMANAV  
**Operating Scope:** Read-Only External ArduPilot SITL Telemetry Adapter (`SIMULATION` profile only)

## 1. Existing MAVLink Architecture & Environment Audit

- **Legacy Desktop Provider ([communication/mavlink_provider.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/NIDAR-AIR-Mouse-GCS/communication/mavlink_provider.py)):** Coupled to `PySide6.QtCore` (`QObject`, `Signal`, `QThread`), parses 5 MAVLink message types, requests data streams, and issues outbound arm/flight-mode commands. Preserved intact for legacy desktop compatibility.
- **Task 28 CLI Probe ([scripts/verify_sitl_connection.py](file:///c:/Users/jragh/NIDAR_MISSION_AIRMOUSE/scripts/verify_sitl_connection.py)):** PySide6-independent read-only probe using `pymavlink`, supporting endpoint validation and 10 target message types.
- **WSL / Local SITL Status:** On this Windows development host, `wsl -l -v` returned `Wsl/E_ACCESSDENIED` inside the sandbox, `sim_vehicle.py` / `arducopter` are not present on `PATH`, and no MAVLink UDP/TCP ports (`14550`, `5760`, `14540`) were listening. Actual ArduPilot SITL runtime integration remains **PENDING**, and all live verification was executed using constructed `pymavlink` v2 frames over localhost UDP loopback.

## 2. Headless Telemetry Adapter Architecture

- **File:** `communication/sitl_telemetry_provider.py` (`HeadlessSITLTelemetryProvider`, `SITLFrameTransform`, `validate_sitl_udp_endpoint`)
- **Design Guarantees:**
  - **Zero PySide6 Dependencies:** Safe for `asyncio`/`aiohttp` servers and headless verification.
  - **Strictly Passive / Read-Only (`outbound_tx_count == 0`):** Never transmits `ARM`, `DISARM`, `TAKEOFF`, `LAND`, `RTL`, `SET_MODE`, `SET_POSITION_TARGET`, parameter writes, calibration, motor test, mission items, or data-stream requests.
  - **Endpoint Safety:** Rejects physical serial ports (`COMx`, `/dev/tty*`, `serial:*`) and accepts simulated UDP/TCP URIs (`udpin:127.0.0.1:14550` default).
  - **Non-Blocking Loop:** Dedicated daemon UDP reader thread + lock-protected bounded `deque(maxlen=256)` + `asyncio` 10 Hz GCS polling.
  - **Communication Loss & Recovery:** Tracks monotonic heartbeat age (`heartbeat_timeout_s = 2.5s`) and packet freshness (`stale_timeout_s = 2.5s`), transitioning cleanly between `DISCONNECTED`, `CONNECTING`, `CONNECTED`, `STALE`, and `ERROR` with automatic bounded reconnection.

## 3. Supported MAVLink Messages, Field Mapping & Units

| MAVLink Message | Parsed Fields & Unit Conversions | GCS Normalized Fields / Safeguards |
| :--- | :--- | :--- |
| `HEARTBEAT` | `base_mode` (`MAV_MODE_FLAG_SAFETY_ARMED`), `custom_mode`, `type`, `autopilot`, `system_status`, `srcSystem`, `srcComponent` | `armed`, `flight_mode`, `mav_sysid`, `mav_compid`, `system_status`. Never infers physical motors or takeoff. |
| `ATTITUDE` | `roll`, `pitch`, `yaw` (`rad -> deg`, yaw normalized `[0, 360)`) | `roll`, `pitch`, `yaw`. Rejects `NaN`/`Inf` values and duplicate `time_boot_ms`. |
| `LOCAL_POSITION_NED` | `x` (North), `y` (East), `z` (Down) in `m`; `vx`, `vy`, `vz` in `m/s` | Preserves `raw_mavlink_ned`; applies explicit `SITLFrameTransform` (`NED -> ENU -> map`) only if verified, else `UNVERIFIED`. |
| `GLOBAL_POSITION_INT` | `lat`/`lon` (`1e-7 deg`), `relative_alt` (`mm -> m`), `hdg` (`cdeg -> deg`, sentinel `65535 -> None`) | Kept strictly in `gnss_reference` (`WGS84_GNSS_SITL_ONLY`); never mapped to indoor GCS X/Y. |
| `SYS_STATUS` | `voltage_battery` (`mV -> V`, `65535 -> None`), `current_battery` (`cA -> A`, `-1 -> None`), `battery_remaining` (`%`, `-1 -> None`), `onboard_control_sensors_health` | `battery_v`, `battery_a`, `battery_pct`, baseline `estimator_status`. Unavailable fields stay `None`. |
| `BATTERY_STATUS` | `voltages[]` (`mV -> V`, `65535 -> None`), `current_battery` (`-1 -> None`), `battery_remaining` (`-1 -> None`) | Updates battery state without inventing defaults when fields are absent. |
| `VFR_HUD` | `groundspeed` (`m/s`), `heading` (`deg`), `alt` (`m`), `climb` (`m/s`) | `velocity`, `heading`, `vertical_speed` (`altitude` fallback if `LOCAL_POSITION_NED` absent). |
| `GPS_RAW_INT` | `fix_type`, `satellites_visible` (`255 -> None`), `eph` (`cm -> HDOP`, `65535 -> None`) | Sets `gnss_sitl_present`; explicitly notes GNSS SITL does not verify GPS-denied indoor navigation. |
| `EKF_STATUS_REPORT` | `flags`, `velocity_variance`, `pos_horiz_variance` | Sets `estimator_status` (`HEALTHY` vs `DEGRADED`). |
| `STATUSTEXT` | `severity`, NUL-stripped UTF-8 `text` | Bounded queue (`maxlen=32`) streamed to GCS Event Log & SITL UI panel. |

## 4. Coordinate Frame & Telemetry Source Isolation

- **Frame Transformation:** Local NED `(N, E, D)` maps to local ENU `(east=E, north=N, up=-D)` and applies configured `(origin_offset_x_m, origin_offset_y_m, yaw_offset_deg)` when `sitl_frame_transform_verified=true`. Out-of-bounds poses remain `OUT_OF_BOUNDS` (no clamping). When `verified=false`, `(x, y)` remain `None` and `grid_cell="UNVERIFIED"`.
- **Source Separation:**
  - `INTERNAL_SIMULATION` (synthetic simulation physics + SLAM + targets)
  - `EXTERNAL_SITL` (allowed only in `SIMULATION` profile; stops synthetic `sim_telemetry`/`sim_map`/`sim_video`, clears prior-source telemetry on switch, never falls back silently to synthetic flight data, never generates synthetic occupancy cells or survivors from vehicle pose, and keeps physical hardware/Pixhawk readiness `UNVERIFIED` / `physical_flight_ready=false`).
  - `PHYSICAL_HARDWARE` (strictly locked to `HARDWARE` profile; `EXTERNAL_SITL` rejected with `HTTP 403`).
- **Competition Protection:** Switching telemetry sources is locked (`HTTP 409 / COMPETITION_LOCK`) during active `COMPETITION` missions and cannot mutate frozen competition evidence.

## 5. Database & Historical Replay Integration

- SQLite `schema_migrations` updated backward-compatibly to **Schema Version 5** (`telemetry` additive columns: `telemetry_source`, `mav_sysid`, `mav_compid`, `original_timestamp`, `receive_timestamp`, `coord_frame`, `localization_verified`, `estimator_status`).
- `MissionReplayService` and `LogExporter` (CSV/JSON) surface `telemetry_source`, `coord_frame`, `mav_sysid`, and `mav_compid` read-only while preserving historical v1–v4 missions.

## 6. Startup, Configuration & Remaining Integration Requirements

- Configure in `config/config.json` or live in the **SIMULATION** UI card (`POST /api/telemetry/source`):
  - `simulation.telemetry_source`: `"INTERNAL_SIMULATION"` or `"EXTERNAL_SITL"`
  - `communication.sitl_endpoint`: `"udpin:127.0.0.1:14550"`
- **Local Startup (Simulation Profile):** `.venv\Scripts\python.exe NIDAR-AIR-Mouse-GCS\main.py` -> open `http://127.0.0.1:8080`.
- **Remaining Requirements for Task 30+ (Gazebo & ROS 2):**
  - Launch external WSL 2 / Ubuntu ArduCopter SITL forwarding MAVProxy UDP output to Windows host port `14550` (`udpin:0.0.0.0:14550` or `udpin:127.0.0.1:14550`).
  - Connect separate ROS 2 SLAM / Gazebo navigation & thermal-RGB perception pipeline via `ROS2BridgeNode` (Task 29 SITL telemetry intentionally does not fabricate SLAM occupancy maps or survivor detections).

## 7. Automated Verification Results

- `scripts/check_gcs_integration.py`: **24/24 PASSED**
- `tests/test_task29_sitl_telemetry_integration.py`: **4/4 PASSED**
- Complete non-PySide6 suite (`pytest NIDAR-AIR-Mouse-GCS/tests --ignore=...` excluding 3 legacy PySide6 files): **158 passed, 0 failed, 1 skipped** (`test_task09_e2e_simulation.py` ArduPilot SITL runtime check), duration `77.71s`.
- Legacy PySide6 collection check (`test_safety_manager.py`, `test_simulation_integration.py`, `test_state_machine.py`): **3 collection errors** (`ModuleNotFoundError: No module named 'PySide6'`).

